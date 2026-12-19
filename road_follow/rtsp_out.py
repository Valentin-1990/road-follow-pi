"""RTSP-сервер у локальну мережу: rtsp://<ip-pi2>:<port>/<path>

Працює на GStreamer RTSP server (apt: python3-gi gir1.2-gst-rtsp-server-1.0 gstreamer1.0-rtsp).
Кодування починається тільки коли хтось під'єднався — без глядачів процесор не навантажується.

encoder:
  x264         — програмний (gstreamer1.0-plugins-ugly), працює всюди
  v4l2h264enc  — апаратний кодер Raspberry Pi 4 (менше навантаження на CPU)
  openh264     — програмний, альтернатива
"""
import logging
import threading
import time

import cv2

log = logging.getLogger("rtsp")

try:
    import gi
    gi.require_version("Gst", "1.0")
    gi.require_version("GstRtspServer", "1.0")
    from gi.repository import Gst, GstRtspServer, GLib
    HAVE_GST = True
except (ImportError, ValueError):
    HAVE_GST = False


def _encoder(name, kbps, fps):
    gop = max(1, int(fps * 2))
    if name == "v4l2h264enc":
        return (f'v4l2h264enc extra-controls="controls,video_bitrate={kbps * 1000},h264_i_frame_period={gop},'
                f'repeat_sequence_header=1" ! video/x-h264,level=(string)4,profile=(string)baseline ! h264parse')
    if name == "openh264":
        return f"openh264enc bitrate={kbps * 1000} gop-size={gop} complexity=low ! h264parse"
    return (f"x264enc tune=zerolatency speed-preset=ultrafast bitrate={kbps} key-int-max={gop} "
            f"byte-stream=true ! video/x-h264,profile=baseline ! h264parse")


class RtspOut:
    def __init__(self, cfg):
        self.c = cfg
        self.error = None
        self.clients = 0
        self._src = None
        self._lock = threading.Lock()
        self._last_push = 0.0
        self.w, self.h, self.fps = int(cfg["width"]), int(cfg["height"]), int(cfg["fps"])
        if not HAVE_GST:
            self.error = "немає GStreamer RTSP: sudo apt install python3-gi gir1.2-gst-rtsp-server-1.0 gstreamer1.0-rtsp"
            log.warning(self.error)
            return
        Gst.init(None)
        enc = cfg["encoder"]
        need = {"x264": "x264enc", "v4l2h264enc": "v4l2h264enc", "openh264": "openh264enc"}[enc]
        if not Gst.ElementFactory.find(need):
            self.error = f"кодер {need} недоступний (див. INSTALL.md, RTSP-стрім)"
            log.warning(self.error)
            return
        launch = (f"( appsrc name=src is-live=true block=false format=time do-timestamp=true "
                  f"caps=video/x-raw,format=BGR,width={self.w},height={self.h},framerate={self.fps}/1 "
                  f"! queue max-size-buffers=2 leaky=downstream ! videoconvert ! video/x-raw,format=I420 "
                  f"! {_encoder(enc, int(cfg['bitrate_kbps']), self.fps)} "
                  f"! rtph264pay name=pay0 pt=96 config-interval=1 )")
        self.server = GstRtspServer.RTSPServer()
        self.server.set_service(str(int(cfg["port"])))
        factory = GstRtspServer.RTSPMediaFactory()
        factory.set_launch(launch)
        factory.set_shared(True)
        factory.connect("media-configure", self._on_configure)
        if cfg.get("user") and cfg.get("password"):
            self._setup_auth(factory, cfg["user"], cfg["password"])
        self.server.get_mount_points().add_factory("/" + cfg["path"].strip("/"), factory)
        self.server.connect("client-connected", self._on_client)
        if self.server.attach(None) == 0:
            self.error = f"не вдалося відкрити порт {cfg['port']}"
            log.warning(self.error)
            return
        self.loop = GLib.MainLoop()
        threading.Thread(target=self.loop.run, daemon=True, name="rtsp").start()
        log.info("RTSP-стрім: rtsp://<ip>:%s/%s (%dx%d, %d fps, %s)", cfg["port"], cfg["path"],
                 self.w, self.h, self.fps, enc)

    def _setup_auth(self, factory, user, password):
        auth = GstRtspServer.RTSPAuth()
        token = GstRtspServer.RTSPToken()
        token.set_string("media.factory.role", "viewer")
        auth.add_basic(GstRtspServer.RTSPAuth.make_basic(user, password), token)
        self.server.set_auth(auth)
        perms = GstRtspServer.RTSPPermissions()
        perms.add_role_from_structure(Gst.Structure.new_from_string(
            "viewer, media.factory.access=(boolean)true, media.factory.construct=(boolean)true"))
        factory.set_permissions(perms)

    def _on_client(self, server, client):
        self.clients += 1
        client.connect("closed", self._on_client_closed)

    def _on_client_closed(self, client):
        self.clients = max(0, self.clients - 1)

    def _on_configure(self, factory, media):
        src = media.get_element().get_child_by_name("src")
        with self._lock:
            self._src = src
        media.connect("unprepared", self._on_unprepared)
        log.info("RTSP: глядач під'єднався")

    def _on_unprepared(self, media):
        with self._lock:
            self._src = None
        log.info("RTSP: глядачів немає, кодування зупинено")

    @property
    def active(self):
        return self._src is not None

    def push(self, frame):
        """Надіслати кадр (BGR). Розмір підганяється; частота обмежується fps."""
        with self._lock:
            src = self._src
        if src is None:
            return
        now = time.monotonic()
        if now - self._last_push < 0.95 / self.fps:
            return
        self._last_push = now
        if frame.shape[1] != self.w or frame.shape[0] != self.h:
            frame = cv2.resize(frame, (self.w, self.h), interpolation=cv2.INTER_AREA)
        if not frame.flags["C_CONTIGUOUS"]:
            frame = frame.copy()
        buf = Gst.Buffer.new_wrapped(frame.tobytes())
        src.emit("push-buffer", buf)
