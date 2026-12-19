#!/usr/bin/env python3
"""Візуальне утримання платформи на дорозі та їзда до вибраної точки (друга Raspberry Pi).

  python3 main.py                       # з config.yaml (+ config.local.yaml з веб-сторінки)
  python3 main.py --source video.mp4    # офлайн-тест (також /dev/video0, csi, rtsp://...)
Налаштування: http://<ip-pi2>:8080       RTSP-стрім: rtsp://<ip-pi2>:8554/road
"""
import argparse
import collections
import logging
import math
import os
import queue
import sys
import threading
import time

import cv2
import numpy as np

from road_follow.capture import LatestFrameCapture
from road_follow.controller import Command, RoadController
from road_follow.detector import RoadDetector, draw_overlay
from road_follow.obstacles import AvoidPlanner, Decision, apply_decision, draw_obstacles
from road_follow.settings import Settings, set_path
from road_follow.settings_schema import SECTIONS, FIELDS
from road_follow.target import PointTracker
from road_follow.thermal import colorize
from road_follow.web import WebServer

log = logging.getLogger("main")


def cpu_temp():
    try:
        with open("/sys/class/thermal/thermal_zone0/temp") as f:
            return round(int(f.read()) / 1000, 1)
    except (OSError, ValueError):
        return None


def source_overrides(src):
    """--source: rtsp://..., файл, /dev/videoN, число (USB) або csi / csi:N."""
    if src.startswith(("rtsp://", "rtsps://", "http://", "https://")):
        return {"capture.source": "rtsp", "capture.url": src}
    if src.startswith("csi"):
        return {"capture.source": "csi", "capture.csi_camera": int(src.partition(":")[2] or 0)}
    if src.startswith("/dev/") or src.isdigit():
        return {"capture.source": "usb", "capture.usb_device": src}
    return {"capture.source": "file", "capture.file": src}


class App:
    def __init__(self, args):
        cli = source_overrides(args.source) if args.source else {}
        self.settings = Settings(args.config, cli)
        self.cfg = cfg = self.settings.cfg
        self.pending = queue.Queue()
        self.want_restart = False
        self.res = self.cmd = None
        self.frame = None            # останній кадр для обробки (у тепловізора — сірий)
        self.fps = 0.0
        self.drive = False
        self.rec_dir = None
        self.task = "road"           # road — тримати дорогу; target — їхати до точки
        self.last_msg = ""

        self.rtsp = None
        if cfg["stream"]["enabled"]:
            from road_follow.rtsp_out import RtspOut
            self.rtsp = RtspOut(cfg["stream"])
        self.cap = self._new_capture()
        self.det = RoadDetector(cfg["detector"])
        self.ctl = RoadController(cfg["control"])
        self.ctl_t = RoadController(cfg["control"])     # окремий регулятор для їзди до точки
        self.tracker = PointTracker(cfg["target"], cfg["detector"])
        self.avoid = AvoidPlanner()
        self.obs_last = "CLEAR"
        self.obs_net = None
        if cfg["obstacles"]["enabled"]:
            from road_follow.obstacles import ObstacleNet
            self.obs_net = ObstacleNet(cfg["obstacles"])
        self.mav = self.sw = None
        if cfg["mavlink"]["enabled"]:
            from road_follow.mavlink_link import MavLink
            from road_follow.autopilot_switch import AutopilotSwitch
            self.mav = MavLink(cfg["mavlink"])
            if cfg["mavlink"]["control_enabled"]:
                self.sw = AutopilotSwitch(cfg["switch"], self.mav)
        self.vesc = None
        if cfg["vesc_bridge"]["enabled"]:
            if self.mav is None:
                log.warning("vesc_bridge: потрібен mavlink.enabled — міст не запущено")
            else:
                from road_follow.vesc_bridge import VescBridge
                m = self.mav
                self.vesc = VescBridge(cfg["vesc_bridge"], m.conn, m.tlock,
                                       target=lambda: (m.target_sys, m.target_comp)).start()
                m.can_handler = self.vesc.handle_mavlink
        self.web = WebServer(self, cfg["debug"]["web_port"])

    def _new_capture(self):
        return LatestFrameCapture(self.cfg["capture"], self.cfg["thermal"], on_frame=self._on_raw_frame).start()

    def display(self, frame):
        """Кадр для показу/стріму: у тепловізора — з палітрою."""
        if self.cfg["thermal"]["enabled"]:
            return colorize(frame, self.cfg["thermal"]["palette"])
        return frame

    def _on_raw_frame(self, frame):
        """Викликається з потоку камери: «чистий» RTSP-стрім іде з повною частотою кадрів."""
        if self.rtsp is not None and self.rtsp.active and self.cfg["stream"]["content"] == "raw":
            self.rtsp.push(self.display(frame))

    # ================= API для веб-сторінки (викликається з потоків веб-сервера) =================
    @property
    def driving(self):
        return self.sw is not None and self.sw.state in ("ACTIVE", "ENGAGING", "RELEASING")

    def _call(self, fn, timeout=1.5):
        """Виконати fn у головному потоці і дочекатися результату."""
        box, ev = {}, threading.Event()

        def run():
            try:
                box["r"] = fn()
            except Exception as e:      # не валимо головний цикл
                box["r"] = {"ok": False, "msg": f"помилка: {e}"}
            ev.set()
        self.pending.put(("__call__", run))
        if not ev.wait(timeout):
            return {"ok": False, "msg": "немає відповіді від головного циклу"}
        return box["r"]

    def schema(self):
        return {"sections": SECTIONS, "values": self.settings.describe(),
                "local_file": os.path.basename(self.settings.local_path)}

    def submit(self, changes):
        ok, errors = self.settings.validate(changes)
        restart, accepted = [], []
        for path, v in ok.items():
            f = FIELDS[path]
            if f["lock"] and self.driving:
                errors[path] = "не можна, поки Pi керує ровером — опустіть перемикач або натисніть СТОП"
                continue
            if path in self.settings.cli:
                errors[path] = "задано з командного рядка (--source)"
                continue
            self.pending.put((path, v))
            accepted.append(path)
            if f["apply"] == "restart":
                restart.append(path)
        return {"accepted": accepted, "errors": errors, "restart": restart}

    def action(self, name):
        s = self.settings
        if name == "save":
            s.save()
            return {"ok": True, "msg": f"збережено в {os.path.basename(s.local_path)}"}
        if name in ("revert", "defaults"):
            vals = s.target_values("saved" if name == "revert" else "defaults")
            r = self.submit(vals)
            if name == "defaults" and not r["errors"]:
                r["msg"] = "стандартні значення застосовано; натисніть «Зберегти», щоб записати"
            return {"ok": not r["errors"], **r}
        if name == "restart":
            if self.driving:
                return {"ok": False, "msg": "не можна, поки Pi керує ровером"}
            self.want_restart = True
            return {"ok": True, "msg": "перезапуск…"}
        if name == "reset_model":
            self.pending.put(("__reset_model__", None))
            return {"ok": True, "msg": "модель дороги скинуто — візьметься новий зразок"}
        return {"ok": False, "msg": f"невідома дія {name}"}

    def set_target(self, data):
        """Клік по відео: {"x": 0..1, "y": 0..1} — нова ціль; {"clear": true} — скасувати."""
        def do():
            if data.get("clear"):
                self.tracker.clear()
                self.task = "road"
                if self.sw and self.sw.active:
                    self.ctl.reset()
                return {"ok": True, "msg": "ціль скасовано — завдання: дорога"}
            if self.frame is None:
                return {"ok": False, "msg": "немає кадру з камери"}
            try:
                x, y = float(data["x"]), float(data["y"])
            except (KeyError, TypeError, ValueError):
                return {"ok": False, "msg": "потрібні x, y"}
            if not self.tracker.set(self.frame, x, y):
                return {"ok": False, "msg": self.tracker.reason}
            self.task = "target"
            self.ctl_t.reset()
            log.info("нова ціль: x=%.2f y=%.2f", x, y)
            if self.mav and self.mav.link_ok:
                self.mav.statustext("RF new target")
            return {"ok": True, "msg": "ціль захоплено" + (" — Pi їде до неї" if self.sw and self.sw.active else "")}
        return self._call(do)

    def drive_cmd(self, data):
        cmd = data.get("cmd")

        def do():
            if self.sw is None:
                return {"ok": False, "msg": "керування вимкнено (MAVLink → Дозволити керування)"}
            if cmd == "stop":
                ok, msg = self.sw.web_stop()
            elif cmd == "start":
                ok, msg = self.sw.web_start()
            else:
                return {"ok": False, "msg": "cmd: start | stop"}
            return {"ok": ok, "msg": msg}
        return self._call(do)

    def snapshot_jpeg(self):
        f = self.frame
        if f is None:
            return None
        ok, jpg = cv2.imencode(".jpg", self.display(f), [cv2.IMWRITE_JPEG_QUALITY, 95])
        return jpg.tobytes() if ok else None

    def status(self):
        res, cmd, mav, sw = self.res, self.cmd, self.mav, self.sw
        sc = self.cfg["stream"]
        st = {
            "fps": round(self.fps, 1), "cpu_temp": cpu_temp(),
            "load": round(os.getloadavg()[0], 2) if hasattr(os, "getloadavg") else None,
            "camera": self.frame is not None and time.monotonic() - self.cap.read()[1] < 2,
            "camera_source": self.cap.source_name, "camera_error": self.cap.error,
            "thermal": bool(self.cfg["thermal"]["enabled"]),
            "task": self.task, "target": self.tracker.info(),
            "road_ok": bool(res and res.ok), "confidence": round(res.confidence, 3) if res else None,
            "angle_deg": round(math.degrees(res.angle_rad), 1) if res else None,
            "offset": round(res.offset, 3) if res else None,
            "cmd_state": cmd.state if cmd else None,
            "yaw_rate": round(cmd.yaw_rate, 3) if cmd else None,
            "thrust": round(cmd.thrust, 3) if cmd else None,
            "drive": self.drive, "recording": bool(self.rec_dir),
            "mavlink": mav is not None, "link_ok": bool(mav and mav.link_ok),
            "mode": mav.mode if mav else None, "armed": mav.armed if mav else None,
            "rc": [mav.rc_pwm(i) for i in range(1, 19)] if mav else None,
            "switch_channel": self.cfg["switch"]["channel"],
            "switch_state": sw.state if sw else None, "switch_reason": sw.reason if sw else None,
            "engaged_by": sw.engaged_by if sw else None,
            "web_engage": bool(self.cfg["switch"]["allow_web_engage"]),
            "control_enabled": sw is not None, "locked": self.driving,
            "stream": {"enabled": self.rtsp is not None,
                       "port": sc["port"], "path": sc["path"],
                       "clients": self.rtsp.clients if self.rtsp else 0,
                       "active": bool(self.rtsp and self.rtsp.active),
                       "error": self.rtsp.error if self.rtsp else None},
            "obstacles": self._obs_status(),
            "vesc": self.vesc.status() if self.vesc else None,
            "unsaved": self.settings.unsaved(),
            "restart_needed": sorted(self.settings.restart_needed),
        }
        return st

    def _obs_status(self):
        n = self.obs_net
        if n is None:
            return {"enabled": False}
        d, lt = self.avoid.decision, n.latest
        oc = self.cfg["obstacles"]
        # реакція: очікування запуску моделі + сама модель + підтвердження + цикл керування
        period = max(1.0 / max(0.1, oc["rate_hz"]), lt.infer_ms / 1000)
        react = period + lt.infer_ms / 1000 + (oc["confirm_n"] - 1) * period + 1.0 / self.cfg["mavlink"]["rate_hz"]

        def item(o):
            dist = f" {o.dist:.1f} м" if o.dist is not None and o.dist < 100 else ""
            return f"{o.name}{dist}"
        return {"enabled": True, "error": n.error, "state": d.state, "reason": d.reason,
                "infer_ms": round(lt.infer_ms), "age_s": round(time.monotonic() - lt.t, 1) if lt.t else None,
                "count": len(self.avoid.items), "react_s": round(react, 2),
                "stop_dist_m": oc["stop_dist_m"], "warn_dist_m": oc["warn_dist_m"],
                "items": [item(o) for o in sorted(self.avoid.items, key=lambda o: o.dist or 1e9)[:6]]}

    # ================= застосування змін (у головному потоці) =================
    def _apply_pending(self):
        recapture = False
        while True:
            try:
                path, v = self.pending.get_nowait()
            except queue.Empty:
                break
            if path == "__call__":
                v()
                continue
            if path == "__reset_model__":
                self.det.reset()
                continue
            old = self.settings.value(path)
            if old == v:
                continue
            set_path(self.cfg, path, v)
            f = FIELDS[path]
            log.info("налаштування %s: %r -> %r", path, "***" if f.get("secret") else old,
                     "***" if f.get("secret") else v)
            if f["apply"] == "capture":
                recapture = True
            elif f["apply"] == "restart":
                self.settings.restart_needed.add(path)
            if path == "detector.proc_width":
                self.det.reset()
            if path in ("debug.record_every_n", "debug.record_dir"):
                self.rec_dir = None
        if recapture:
            log.info("перепідключення камери")
            self.cap.stop()
            self.cap = self._new_capture()
            self.det.reset()
            if self.tracker.state != "NONE":
                self.tracker.clear()
                self.task = "road"
                if self.sw:
                    self.sw.finish("camera changed")

    # ================= головний цикл =================
    def _target_step(self):
        """Їзда до точки: трекер -> регулятор (свої швидкість/пороги поверх control.*)."""
        t = self.cfg["target"]
        tres = self.tracker.update(self.frame)
        self.ctl_t.c = collections.ChainMap(
            {"cruise_thrust": t["cruise_thrust"] * (1 - t["slow_near"] * self.tracker.progress()),
             "min_confidence": t["min_confidence"], "lost_timeout_s": t["lost_timeout_s"], "k_offset": 0.0},
            self.cfg["control"])
        if self.tracker.finished:
            if self.sw:
                self.sw.finish(f"target: {self.tracker.state}")
            driving = self.sw is not None and self.sw.state in ("ACTIVE", "ENGAGING", "BLOCKED")
            if self.mav and self.mav.link_ok and self.last_msg != self.tracker.state and driving \
                    and self.sw.reason.startswith("target"):
                self.mav.statustext(f"RF target {self.tracker.state}")
            self.last_msg = self.tracker.state
        return tres

    def _obstacle_step(self, cmd, now):
        """Перешкоди: об'їзд (додатковий поворот + менше газу) або стоп (нуль, стан OBSTACLE)."""
        oc = self.cfg["obstacles"]
        if self.obs_net is None:
            self.avoid.decision = Decision("OFF")
            return cmd
        of = self.obs_net.latest if self.obs_net.ok else None
        ign = None
        if self.task == "target" and self.tracker.state != "NONE" and self.tracker.W:
            ign = (self.tracker.x / self.tracker.W, self.tracker.y / self.tracker.H)
        dc = self.cfg["detector"]
        d = self.avoid.update(of, now, oc, self.res, ign, dc["hfov_deg"])
        cmd = apply_decision(cmd, d, oc, self.cfg["control"]["max_yaw_rate"])
        if d.state != self.obs_last and self.sw is not None and self.sw.state == "ACTIVE" \
                and d.state in ("AVOID", "BLOCK", "NO_DATA") and self.mav and self.mav.link_ok:
            side = {-1: "left", 1: "right"}.get(d.side, "")
            self.mav.statustext({"AVOID": f"RF obstacle: avoid {side}", "BLOCK": "RF obstacle: stop",
                                 "NO_DATA": "RF obstacle model: no data"}[d.state])
        self.obs_last = d.state if (self.sw is not None and self.sw.state == "ACTIVE") else "CLEAR"
        stopped = d.thrust_k <= 0.0
        if stopped and self.sw is not None and self.sw.state == "ACTIVE":
            if oc["on_block"] == "hold" or now - d.since > oc["block_timeout_s"]:
                log.warning("перешкода: %s -> HOLD", d.reason)
                self.sw.finish("obstacle -> HOLD")
                if self.mav and self.mav.link_ok:
                    self.mav.statustext("RF obstacle -> HOLD")
        return cmd

    def run(self):
        cfg = self.cfg
        last_seq, last_web, n_frames, ts = 0, 0.0, 0, 0.0
        fps_t, fps_n = time.monotonic(), 0
        tres = None
        log.info("старт; сторінка налаштувань: http://<ip>:%d", cfg["debug"]["web_port"])
        try:
            while not self.want_restart:
                t0 = time.monotonic()
                self._apply_pending()
                frame, ts, seq = self.cap.read()
                fresh = frame is not None and (t0 - ts) < cfg["capture"]["max_frame_age_s"]

                new_frame = fresh and seq != last_seq
                if new_frame:
                    last_seq = seq
                    self.frame = frame
                    self.res = self.det.process(frame)
                    if self.obs_net is not None and self.obs_net.ok:
                        self.obs_net.submit(frame, ts)
                    if self.task == "target":
                        tres = self._target_step()
                    n_frames += 1
                    fps_n += 1
                    self._record(frame, n_frames)
                elif not fresh:
                    self.res = None
                    tres = None

                if self.task == "target":
                    if self.tracker.finished or self.tracker.state == "NONE":
                        cmd = self.ctl_t.update(None)
                        cmd.state, cmd.yaw_rate, cmd.thrust = "STOP", 0.0, 0.0
                    else:
                        cmd = self.ctl_t.update(tres if fresh else None)
                else:
                    cmd = self.ctl.update(self.res)
                cmd = self._obstacle_step(cmd, t0)
                self.cmd = cmd

                # ---- MAVLink ----
                self.drive = False
                if self.mav:
                    try:
                        if self.sw:
                            if not self.sw.active:
                                self.ctl.reset()
                                self.ctl_t.reset()
                            self.sw.update(cmd.state, self.task)
                            self.drive = self.sw.drive(cmd, cfg["control"]["max_yaw_rate"])
                        if cfg["mavlink"]["send_telemetry"] and self.mav.link_ok and self.res is not None:
                            self.mav.send_telemetry(self.res.confidence, self.res.angle_rad, self.res.offset)
                    except Exception:
                        log.exception("помилка MAVLink (продовжуємо)")

                # ---- RTSP з розміткою ----
                if (new_frame and self.rtsp is not None and self.rtsp.active
                        and cfg["stream"]["content"] == "overlay"):
                    try:
                        self.rtsp.push(self._overlay(self.rtsp.w))
                    except Exception:
                        log.exception("RTSP")

                # ---- відео у браузер ----
                if t0 - fps_t >= 1.0:
                    self.fps, fps_n, fps_t = fps_n / (t0 - fps_t), 0, t0
                if t0 - last_web > 1.0 / cfg["debug"]["web_fps"]:
                    last_web = t0
                    if self.frame is not None and t0 - ts < 2.0:
                        self._publish()
                    else:
                        self._publish_placeholder()

                period = 1.0 / cfg["mavlink"]["rate_hz"]
                time.sleep(max(0.0, period - (time.monotonic() - t0)))
        except KeyboardInterrupt:
            pass
        finally:
            if self.obs_net is not None:
                self.obs_net.stop()
            if self.sw and self.sw.active:
                self.sw._release_outputs()
                self.mav.set_mode(cfg["switch"]["release_mode"])
            self.cap.stop()
        if self.want_restart:
            log.info("перезапуск програми")
            os.execv(sys.executable, [sys.executable] + sys.argv)

    def _record(self, frame, n):
        n_every = self.cfg["debug"]["record_every_n"]
        if not n_every:
            self.rec_dir = None
            return
        if self.rec_dir is None:
            self.rec_dir = os.path.join(self.cfg["debug"]["record_dir"], time.strftime("%Y%m%d_%H%M%S"))
            os.makedirs(self.rec_dir, exist_ok=True)
            log.info("запис кадрів у %s", self.rec_dir)
        if n % n_every == 0:
            cv2.imwrite(os.path.join(self.rec_dir, f"{n:07d}.jpg"), self.display(frame))

    def _overlay(self, out_width=None):
        tr = self.tracker if self.tracker.state != "NONE" else None
        img = draw_overlay(self.display(self.frame), self.res, text=False, out_width=out_width, tracker=tr)
        return self._draw_obs(img)

    def _draw_obs(self, img):
        if self.obs_net is not None:
            draw_obstacles(img, self.avoid, self.cfg["obstacles"])
        return img

    def _publish_placeholder(self):
        """Заглушка замість замороженого кадру, коли камери немає."""
        img = np.full((240, 320, 3), 30, np.uint8)
        cv2.putText(img, "NO CAMERA", (70, 100), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (80, 80, 255), 2, cv2.LINE_AA)
        # OpenCV не малює кирилицю — причину показує сторінка (поле «Камера: ...»)
        cv2.putText(img, f"source: {self.cfg['capture']['source']}", (70, 140),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1, cv2.LINE_AA)
        ok, jpg = cv2.imencode(".jpg", img)
        if ok:
            self.web.publish(jpg.tobytes())

    def _publish(self):
        cfg, res = self.cfg, self.res
        view = cfg["debug"]["view"]
        frame = self.display(self.frame)
        pw = cfg["detector"]["proc_width"]
        if view == "mask" and res is not None and res.mask is not None:
            vis = np.zeros((int(frame.shape[0] * res.scale), res.mask.shape[1], 3), np.uint8)
            vis[res.horizon_y:][res.mask > 0] = (255, 255, 255)
        elif view == "raw" or res is None:
            vis = cv2.resize(frame, (pw, int(frame.shape[0] * pw / frame.shape[1])))
            if self.tracker.state != "NONE":
                self.tracker.draw(vis, pw / max(1, self.tracker.W))
            self._draw_obs(vis)
        else:
            vis = self._overlay()
        ok, jpg = cv2.imencode(".jpg", vis, [cv2.IMWRITE_JPEG_QUALITY, int(cfg["debug"]["jpeg_quality"])])
        if ok:
            self.web.publish(jpg.tobytes())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "config.yaml"))
    ap.add_argument("--source", help="перевизначити джерело: rtsp://..., /dev/video0, csi, файл")
    args = ap.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(name)s: %(message)s")
    App(args).run()


if __name__ == "__main__":
    main()
