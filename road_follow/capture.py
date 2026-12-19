"""Захоплення RTSP у фоновому потоці: завжди віддаємо тільки найсвіжіший кадр
(старі кадри викидаються, щоб не накопичувалась затримка)."""
import os
import threading
import time
import logging

import cv2

log = logging.getLogger("capture")


class LatestFrameCapture:
    def __init__(self, cfg: dict):
        self.url = cfg["url"]
        self.backend = cfg.get("backend", "ffmpeg")
        self.gst_pipeline = cfg.get("gst_pipeline", "")
        self.is_file = os.path.isfile(self.url)
        self._lock = threading.Lock()
        self._frame = None
        self._ts = 0.0
        self._seq = 0
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True, name="capture")

    def start(self):
        self._thread.start()
        return self

    def stop(self):
        self._stop.set()
        self._thread.join(timeout=2)

    def _open(self):
        if self.is_file:
            return cv2.VideoCapture(self.url)
        if self.backend == "gstreamer":
            pipe = self.gst_pipeline.format(url=self.url)
            return cv2.VideoCapture(pipe, cv2.CAP_GSTREAMER)
        # TCP + мінімальна буферизація для FFmpeg
        os.environ.setdefault(
            "OPENCV_FFMPEG_CAPTURE_OPTIONS",
            "rtsp_transport;tcp|fflags;nobuffer|flags;low_delay|max_delay;0",
        )
        cap = cv2.VideoCapture(self.url, cv2.CAP_FFMPEG)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        return cap

    def _run(self):
        while not self._stop.is_set():
            cap = self._open()
            if not cap.isOpened():
                log.warning("не вдалося відкрити %s, повтор через 2 с", self.url)
                time.sleep(2)
                continue
            log.info("потік відкрито: %s", self.url)
            period = 0.0
            if self.is_file:
                fps = cap.get(cv2.CAP_PROP_FPS) or 15
                period = 1.0 / fps
            while not self._stop.is_set():
                ok, frame = cap.read()
                if not ok:
                    if self.is_file:   # зациклюємо відео для офлайн-тестів
                        cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                        continue
                    log.warning("втрачено потік, перепідключення")
                    break
                with self._lock:
                    self._frame = frame
                    self._ts = time.monotonic()
                    self._seq += 1
                if period:
                    time.sleep(period)
            cap.release()
            time.sleep(1)

    def read(self):
        """-> (frame, timestamp, seq) або (None, 0, 0)"""
        with self._lock:
            return self._frame, self._ts, self._seq
