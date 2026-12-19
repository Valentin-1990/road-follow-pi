"""Веб-сервер Pi #2: живе відео, статус і всі налаштування.

  GET  /                 сторінка
  GET  /stream           MJPEG відео
  GET  /snapshot.jpg     поточний кадр камери без розмітки (для офлайн-налаштування)
  GET  /api/status       стан (JSON)
  GET  /api/schema       опис і значення всіх налаштувань
  GET  /api/cameras      знайдені USB і CSI камери
  POST /api/set          {"path": value, ...}  — застосувати одразу
  POST /api/action       {"name": "save|revert|defaults|restart|reset_model"}
  POST /api/target       {"x": 0..1, "y": 0..1} — їхати до точки; {"clear": true} — скасувати
  POST /api/drive        {"cmd": "start"} / {"cmd": "stop"}
  GET  /api/config.yaml  повна поточна конфігурація
"""
import base64
import json
import os
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import yaml

STATIC = os.path.join(os.path.dirname(__file__), "static")


class WebServer:
    def __init__(self, app, port):
        self.app = app
        self.jpeg = None
        self.cond = threading.Condition()
        srv = self

        class H(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"

            def log_message(self, *a):
                pass

            def _auth_ok(self):
                pw = app.settings.cfg["debug"].get("web_password") or ""
                if not pw:
                    return True
                h = self.headers.get("Authorization", "")
                if h.startswith("Basic "):
                    try:
                        _, _, given = base64.b64decode(h[6:]).decode().partition(":")
                        if given == pw:
                            return True
                    except Exception:
                        pass
                self.send_response(401)
                self.send_header("WWW-Authenticate", 'Basic realm="road-follow"')
                self.send_header("Content-Length", "0")
                self.end_headers()
                return False

            def _send(self, code, body, ctype="application/json", extra=()):
                if isinstance(body, (dict, list)):
                    body = json.dumps(body, ensure_ascii=False).encode()
                elif isinstance(body, str):
                    body = body.encode()
                self.send_response(code)
                self.send_header("Content-Type", ctype)
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                for k, v in extra:
                    self.send_header(k, v)
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self):
                if not self._auth_ok():
                    return
                path = self.path.split("?")[0]
                if path == "/stream":
                    return self._stream()
                if path == "/api/status":
                    return self._send(200, app.status())
                if path == "/api/cameras":
                    from .capture import discover_cameras
                    return self._send(200, discover_cameras())
                if path == "/api/schema":
                    return self._send(200, app.schema())
                if path == "/api/config.yaml":
                    txt = yaml.safe_dump(app.settings.cfg, allow_unicode=True, sort_keys=False)
                    return self._send(200, txt, "text/yaml; charset=utf-8",
                                      [("Content-Disposition", 'attachment; filename="config.effective.yaml"')])
                if path == "/snapshot.jpg":
                    data = app.snapshot_jpeg()
                    if data is None:
                        return self._send(503, {"error": "немає кадру"})
                    return self._send(200, data, "image/jpeg",
                                      [("Content-Disposition", 'attachment; filename="snapshot.jpg"')])
                if path in ("/", "/index.html"):
                    with open(os.path.join(STATIC, "index.html"), "rb") as f:
                        return self._send(200, f.read(), "text/html; charset=utf-8")
                self._send(404, {"error": "not found"})

            def do_POST(self):
                if not self._auth_ok():
                    return
                try:
                    n = int(self.headers.get("Content-Length", 0))
                    if n > 64 * 1024:
                        return self._send(413, {"error": "завеликий запит"})
                    data = json.loads(self.rfile.read(n) or b"{}")
                    if not isinstance(data, dict):
                        raise ValueError
                except ValueError:
                    return self._send(400, {"error": "некоректний JSON"})
                path = self.path.split("?")[0]
                if path == "/api/set":
                    return self._send(200, app.submit(data))
                if path == "/api/action":
                    return self._send(200, app.action(str(data.get("name", ""))))
                if path == "/api/target":
                    return self._send(200, app.set_target(data))
                if path == "/api/drive":
                    return self._send(200, app.drive_cmd(data))
                self._send(404, {"error": "not found"})

            def _stream(self):
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=f")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Connection", "close")
                self.end_headers()
                self.close_connection = True
                try:
                    while True:
                        with srv.cond:
                            srv.cond.wait(timeout=2)
                            data = srv.jpeg
                        if data is None:
                            continue
                        self.wfile.write(b"--f\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(data))
                        self.wfile.write(data + b"\r\n")
                except (BrokenPipeError, ConnectionResetError, OSError):
                    return

        self.httpd = ThreadingHTTPServer(("0.0.0.0", port), H)
        self.httpd.daemon_threads = True
        threading.Thread(target=self.httpd.serve_forever, daemon=True, name="web").start()

    def publish(self, jpeg_bytes):
        with self.cond:
            self.jpeg = jpeg_bytes
            self.cond.notify_all()
