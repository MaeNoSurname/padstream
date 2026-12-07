#!/usr/bin/env python3
"""padstream 3D web bridge (stdlib only): receives the Switch's UDP stream and serves
viewer3d.html at http://localhost:8000, streaming packets to it via Server-Sent Events.
Usage: python web3d.py <switch-ip> [--http-port 8000]"""
import argparse, json, os, queue, socket, threading, time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

PORT, HELLO = 9000, b"PADSTREAM-HELLO"
clients, lock = [], threading.Lock()
HTML = os.path.join(os.path.dirname(os.path.abspath(__file__)), "viewer3d.html")

class H(BaseHTTPRequestHandler):
    def log_message(self, *a): pass
    def do_GET(self):
        if self.path == "/stream":
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream"); self.send_header("Cache-Control", "no-cache")
            self.end_headers()
            q = queue.Queue(maxsize=120)
            with lock: clients.append(q)
            try:
                while True:
                    self.wfile.write(b"data: " + q.get() + b"\n\n"); self.wfile.flush()
            except (OSError, ValueError): pass
            finally:
                with lock: clients.remove(q)
        else:
            body = open(HTML, "rb").read()
            self.send_response(200); self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body))); self.end_headers(); self.wfile.write(body)

def main():
    ap = argparse.ArgumentParser(); ap.add_argument("switch_ip"); ap.add_argument("--http-port", type=int, default=8000)
    a = ap.parse_args()
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("0.0.0.0", PORT)); sock.settimeout(0.5)
    srv = ThreadingHTTPServer(("127.0.0.1", a.http_port), H)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    print(f"Open http://localhost:{a.http_port}  and click 'Live from Switch'")
    last = 0.0
    while True:
        if time.time() - last >= 1.0:
            sock.sendto(HELLO, (a.switch_ip, PORT)); last = time.time()
        try: data, _ = sock.recvfrom(4096)
        except socket.timeout: continue
        with lock:
            for q in clients:
                try: q.put_nowait(data)
                except queue.Full: pass

if __name__ == "__main__":
    main()
