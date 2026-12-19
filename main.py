#!/usr/bin/env python3
"""Візуальне утримання платформи на дорозі (друга Raspberry Pi).

  python3 main.py                       # з config.yaml
  python3 main.py --source video.mp4    # офлайн-тест на записаному відео
"""
import argparse
import logging
import math
import os
import time

import cv2
import yaml

from road_follow.capture import LatestFrameCapture
from road_follow.detector import RoadDetector, draw_overlay
from road_follow.controller import RoadController, Command
from road_follow.web import DebugServer

log = logging.getLogger("main")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default=os.path.join(os.path.dirname(__file__), "config.yaml"))
    ap.add_argument("--source", help="перевизначити RTSP url / шлях до відео")
    args = ap.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(name)s: %(message)s")

    cfg = yaml.safe_load(open(args.config))
    if args.source:
        cfg["capture"]["url"] = args.source

    cap = LatestFrameCapture(cfg["capture"]).start()
    det = RoadDetector(cfg["detector"])
    ctl = RoadController(cfg["control"])
    web = DebugServer(cfg["debug"]["web_port"])

    mcfg = cfg["mavlink"]
    mav = sw = None
    if mcfg["enabled"]:
        from road_follow.mavlink_link import MavLink
        from road_follow.autopilot_switch import AutopilotSwitch
        mav = MavLink(mcfg)
        if mcfg["control_enabled"]:
            sw = AutopilotSwitch(cfg["switch"], mav)

    rec_n = cfg["debug"]["record_every_n"]
    rec_dir = None
    if rec_n:
        rec_dir = os.path.join(cfg["debug"]["record_dir"], time.strftime("%Y%m%d_%H%M%S"))
        os.makedirs(rec_dir, exist_ok=True)

    period = 1.0 / mcfg["rate_hz"]
    web_period = 1.0 / cfg["debug"]["web_fps"]
    max_age = cfg["capture"]["max_frame_age_s"]
    last_seq, last_web, n_frames = 0, 0.0, 0
    fps_t, fps_n, fps = time.monotonic(), 0, 0.0
    res = None

    log.info("старт; веб-відладка на порту %d", cfg["debug"]["web_port"])
    try:
        while True:
            t0 = time.monotonic()
            frame, ts, seq = cap.read()
            fresh = frame is not None and (t0 - ts) < max_age

            if fresh and seq != last_seq:
                last_seq = seq
                res = det.process(frame)
                n_frames += 1
                fps_n += 1
                if rec_dir and n_frames % rec_n == 0:
                    cv2.imwrite(os.path.join(rec_dir, f"{n_frames:07d}.jpg"), frame)
            elif not fresh:
                res = None

            cmd = ctl.update(res) if res is not None else ctl.update(None)

            # ---- MAVLink ----
            drive = False
            if mav:
                try:
                    if sw:
                        if not sw.active:
                            ctl.reset()     # стартуємо з чистого стану при кожному ввімкненні
                        sw.update(cmd.state)
                        drive = sw.drive(cmd, cfg["control"]["max_yaw_rate"])
                    if mcfg["send_telemetry"] and mav.link_ok and res is not None:
                        mav.send_telemetry(res.confidence, res.angle_rad, res.offset)
                except Exception:
                    log.exception("помилка MAVLink (продовжуємо)")

            # ---- відладка ----
            if t0 - fps_t >= 1.0:
                fps, fps_n, fps_t = fps_n / (t0 - fps_t), 0, t0
            if frame is not None and t0 - last_web > web_period:
                last_web = t0
                link = f"{mav.mode} armed={int(mav.armed)}" if mav and mav.link_ok else ("no link" if mav else "mav off")
                if sw:
                    link += f" | {sw.state} ch{cfg['switch']['channel']}={mav.rc_pwm(cfg['switch']['channel'])}"
                lines = [f"{cmd.state} yaw {cmd.yaw_rate:+.2f} thr {cmd.thrust:.2f} {'DRIVE' if drive else 'dry'}",
                         f"{link}  {fps:.1f} fps"]
                vis = draw_overlay(frame, res, lines) if res is not None else frame
                ok, jpg = cv2.imencode(".jpg", vis, [cv2.IMWRITE_JPEG_QUALITY, 70])
                status = {
                    "state": cmd.state, "drive": drive, "fps": round(fps, 1),
                    "confidence": round(res.confidence, 3) if res else None,
                    "angle_deg": round(math.degrees(res.angle_rad), 2) if res else None,
                    "offset": round(res.offset, 3) if res else None,
                    "yaw_rate": round(cmd.yaw_rate, 3), "thrust": round(cmd.thrust, 3),
                    "mode": mav.mode if mav else None, "armed": mav.armed if mav else None,
                    "switch_state": sw.state if sw else None, "switch_reason": sw.reason if sw else None,
                }
                if ok:
                    web.publish(jpg.tobytes(), status)

            time.sleep(max(0.0, period - (time.monotonic() - t0)))
    except KeyboardInterrupt:
        pass
    finally:
        if sw and sw.active:
            sw._release_outputs()
            mav.set_mode(cfg["switch"]["release_mode"])
        cap.stop()


if __name__ == "__main__":
    main()
