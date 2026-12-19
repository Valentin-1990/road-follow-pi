"""Мінімальний MJPEG-сервер: відкрийте http://<pi2>:8080 у браузері."""
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

PAGE = b"""<html><head><title>road follow</title></head>
<body style="background:#111;color:#ddd;font-family:monospace">
<img src="/stream" style="width:100%;max-width:960px;image-rendering:pixelated"><pre id=s></pre>
<script>setInterval(()=>fetch('/status').then(r=>r.json()).then(j=>s.textContent=JSON.stringify(j,null,1)),500)</script>
</body></html>"""


class DebugServer:
    def __init__(self, port):
        self.jpeg = None
        self.status = {}
        self.cond = threading.Condition()
        srv = self

        class H(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def do_GET(self):
                if self.path == "/stream":
                    self.send_response(200)
                    self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=f")
                    self.end_headers()
                    try:
                        while True:
                            with srv.cond:
                                srv.cond.wait(timeout=2)
                                data = srv.jpeg
                            if data is None:
                                continue
                            self.wfile.write(b"--f\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(data))
                            self.wfile.write(data + b"\r\n")
                    except (BrokenPipeError, ConnectionResetError):
                        return
                elif self.path == "/status":
                    body = json.dumps(srv.status).encode()
                    self.send_response(200)
                    self.send_header("Content-Type", "application/json")
                    self.end_headers()
                    self.wfile.write(body)
                else:
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html")
                    self.end_headers()
                    self.wfile.write(PAGE)

        self.httpd = ThreadingHTTPServer(("0.0.0.0", port), H)
        self.httpd.daemon_threads = True
        threading.Thread(target=self.httpd.serve_forever, daemon=True, name="web").start()

    def publish(self, jpeg_bytes, status):
        with self.cond:
            self.jpeg = jpeg_bytes
            self.status = status
            self.cond.notify_all()
