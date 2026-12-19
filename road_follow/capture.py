"""Захоплення відео у фоновому потоці: завжди віддаємо тільки найсвіжіший кадр
(старі кадри викидаються, щоб не накопичувалась затримка).

Джерела (capture.source):
  rtsp — IP-камера (FFmpeg або апаратний GStreamer)
  usb  — USB-камера (V4L2), напр. /dev/video0 або /dev/v4l/by-id/...
  csi  — камера Raspberry Pi на шлейфі (Picamera2 / libcamera)
  file — відеофайл (для офлайн-тестів, крутиться по колу)
"""
import glob
import os
import threading
import time
import logging

import cv2

from .thermal import ThermalProcessor, needs_raw

log = logging.getLogger("capture")

# службові відеопристрої Pi, які не є камерами
_PI_INTERNAL = ("bcm2835-codec", "bcm2835-isp", "rpi-hevc-dec", "pispbe", "unicam", "rp1-cfe")


# ---------------- джерела ----------------
class OpenCVSource:
    def __init__(self, c, tcfg=None):
        src = c["source"]
        raw = needs_raw(tcfg or {})
        self.loop_file = src == "file"
        self.period = 0.0
        if src == "file":
            self.cap = cv2.VideoCapture(c["file"])
            self.period = 1.0 / (self.cap.get(cv2.CAP_PROP_FPS) or 15)
            self.name = c["file"]
        elif src == "usb":
            dev = str(c["usb_device"])
            dev = int(dev) if dev.isdigit() else dev
            self.cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
            if raw:   # тепловізор: сирі 16-бітні дані без перетворення в RGB
                fourcc = "Y16 " if tcfg["format"] == "y16" else "YUYV"
                self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fourcc))
                self.cap.set(cv2.CAP_PROP_CONVERT_RGB, 0)
            elif c.get("usb_fourcc", "auto") != "auto":
                self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*c["usb_fourcc"]))
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, int(c["width"]))
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, int(c["height"]))
            self.cap.set(cv2.CAP_PROP_FPS, float(c["fps"]))
            self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            self.name = f"USB {c['usb_device']}"
        else:  # rtsp
            url = c["url"]
            if c.get("backend") == "gstreamer":
                self.cap = cv2.VideoCapture(c["gst_pipeline"].format(url=url), cv2.CAP_GSTREAMER)
            else:
                os.environ["OPENCV_FFMPEG_CAPTURE_OPTIONS"] = \
                    "rtsp_transport;tcp|fflags;nobuffer|flags;low_delay|max_delay;0"
                self.cap = cv2.VideoCapture(url, cv2.CAP_FFMPEG)
                self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            self.name = "RTSP " + url.split("@")[-1]   # без логіна/пароля в логах
        if not self.cap.isOpened():
            raise IOError(f"не вдалося відкрити {self.name}")
        self.w = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        self.h = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        if src == "usb":
            log.info("%s: %dx%d @ %.0f fps%s", self.name, self.w, self.h, self.cap.get(cv2.CAP_PROP_FPS),
                     " (сирі дані тепловізора)" if raw else "")

    def read(self):
        ok, frame = self.cap.read()
        if not ok and self.loop_file:
            self.cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
            ok, frame = self.cap.read()
        if self.period:
            time.sleep(self.period)
        return frame if ok else None

    def close(self):
        self.cap.release()


class PiCameraSource:
    """CSI-камера через Picamera2 (apt: python3-picamera2)."""

    def __init__(self, c):
        try:
            from picamera2 import Picamera2
        except ImportError as e:
            raise IOError("немає picamera2: sudo apt install python3-picamera2") from e
        num = int(c.get("csi_camera", 0))
        self.cam = Picamera2(num)
        # RGB888 у Picamera2 = байти у порядку B,G,R — саме те, що потрібно OpenCV
        cfg = self.cam.create_video_configuration(
            main={"size": (int(c["width"]), int(c["height"])), "format": "RGB888"},
            controls={"FrameRate": float(c["fps"])}, buffer_count=3)
        self.cam.configure(cfg)
        self.cam.start()
        self.name = f"CSI #{num}"
        self.w, self.h = cfg["main"]["size"]
        log.info("%s: %s", self.name, cfg["main"]["size"])

    def read(self):
        return self.cam.capture_array("main")

    def close(self):
        try:
            self.cam.stop()
        finally:
            self.cam.close()


def open_source(c, tcfg=None):
    if c["source"] == "csi":
        return PiCameraSource(c)
    return OpenCVSource(c, tcfg)


def transform(frame, c):
    """Поворот / дзеркало / обмін R-B — для всіх джерел."""
    if c.get("swap_rb") and frame.ndim == 3 and frame.shape[2] == 3:
        frame = frame[..., ::-1]
    rot = int(c.get("rotate", 0))
    if rot == 90:
        frame = cv2.rotate(frame, cv2.ROTATE_90_CLOCKWISE)
    elif rot == 180:
        frame = cv2.rotate(frame, cv2.ROTATE_180)
    elif rot == 270:
        frame = cv2.rotate(frame, cv2.ROTATE_90_COUNTERCLOCKWISE)
    flip = c.get("flip", "none")
    if flip == "horizontal":
        frame = cv2.flip(frame, 1)
    elif flip == "vertical":
        frame = cv2.flip(frame, 0)
    return frame


# ---------------- потік захоплення ----------------
class LatestFrameCapture:
    """thermal_cfg — секція thermal (якщо enabled, кадр проходить через ThermalProcessor).
    on_frame(frame) — необов'язковий виклик для кожного нового кадру (RTSP-стрім)."""

    def __init__(self, cfg: dict, thermal_cfg: dict = None, on_frame=None):
        self.c = cfg
        self.tc = thermal_cfg or {"enabled": False}
        self.on_frame = on_frame
        self.thermal = ThermalProcessor(self.tc)
        self._lock = threading.Lock()
        self._frame = None
        self._ts = 0.0
        self._seq = 0
        self.error = None
        self.source_name = None
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True, name="capture")

    def start(self):
        self._thread.start()
        return self

    def stop(self):
        self._stop.set()
        self._thread.join(timeout=3)

    def _run(self):
        while not self._stop.is_set():
            try:
                src = open_source(self.c, self.tc)
            except Exception as e:
                self.error = str(e)
                log.warning("%s — повтор через 2 с", e)
                self._stop.wait(2)
                continue
            self.error, self.source_name = None, src.name
            log.info("відкрито: %s", src.name)
            fails = 0
            try:
                while not self._stop.is_set():
                    frame = src.read()
                    if frame is None:
                        fails += 1
                        if fails > 20:
                            self.error = "кадри не надходять"
                            log.warning("%s: кадри не надходять, перепідключення", src.name)
                            break
                        time.sleep(0.05)
                        continue
                    fails = 0
                    if self.tc.get("enabled"):
                        frame = self.thermal.process(frame, src.w, src.h)
                    frame = transform(frame, self.c)
                    with self._lock:
                        self._frame = frame
                        self._ts = time.monotonic()
                        self._seq += 1
                    if self.on_frame:
                        try:
                            self.on_frame(frame)
                        except Exception as e:
                            log.debug("on_frame: %s", e)
            except Exception as e:
                self.error = str(e)
                log.warning("помилка захоплення: %s", e)
            finally:
                try:
                    src.close()
                except Exception:
                    pass
            self._stop.wait(1)

    def read(self):
        """-> (frame, timestamp, seq) або (None, 0, 0)"""
        with self._lock:
            return self._frame, self._ts, self._seq


# ---------------- пошук камер ----------------
def discover_cameras():
    """Список підключених USB і CSI камер для веб-сторінки."""
    usb = []
    by_id = {}
    for link in glob.glob("/dev/v4l/by-id/*"):
        by_id[os.path.realpath(link)] = link
    for dev in sorted(glob.glob("/dev/video*"), key=lambda p: int(p[10:]) if p[10:].isdigit() else 999):
        n = os.path.basename(dev)
        try:
            name = open(f"/sys/class/video4linux/{n}/name").read().strip()
        except OSError:
            name = "?"
        try:   # index 0 — основний вузол; 1 — метадані тієї ж камери
            if open(f"/sys/class/video4linux/{n}/index").read().strip() != "0":
                continue
        except OSError:
            pass
        if any(k in name for k in _PI_INTERNAL):
            continue
        usb.append({"device": by_id.get(dev, dev), "node": dev, "name": name})
    csi, csi_note = [], None
    try:
        from picamera2 import Picamera2
        for i in Picamera2.global_camera_info():
            if "/usb" not in i.get("Id", ""):
                csi.append({"num": i["Num"], "model": i["Model"]})
    except ImportError:
        csi_note = "picamera2 не встановлено (sudo apt install python3-picamera2)"
    except Exception as e:
        csi_note = f"помилка libcamera: {e}"
    return {"usb": usb, "csi": csi, "csi_note": csi_note}
