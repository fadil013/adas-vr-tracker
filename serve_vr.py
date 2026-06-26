"""
Serves vr_viewer.html over HTTPS on port 8888.
HTTPS is required so the browser grants DeviceOrientation (gyro) access on iOS/Android.

Generate cert once:
  openssl req -x509 -newkey rsa:2048 -keyout key.pem -out cert.pem \
    -days 3650 -nodes -subj "/CN=tank-vr"
"""

import ssl
import socket
from http.server import HTTPServer, SimpleHTTPRequestHandler
from socketserver import ThreadingMixIn

class QuietHandler(SimpleHTTPRequestHandler):
    def log_message(self, *args):
        pass

class ThreadedHTTPS(ThreadingMixIn, HTTPServer):
    daemon_threads = True

def get_local_ip():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(("8.8.8.8", 80))
        return s.getsockname()[0]
    finally:
        s.close()

server = ThreadedHTTPS(("0.0.0.0", 8888), QuietHandler)

ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
ctx.load_cert_chain("cert.pem", "key.pem")
server.socket = ctx.wrap_socket(server.socket, server_side=True)

ip = get_local_ip()
print(f"VR viewer  →  https://{ip}:8888/vr_viewer.html")
server.serve_forever()
