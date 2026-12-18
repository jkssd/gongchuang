"""MaixCam2 HSV tuner. Run on the camera alongside the wifi1 app."""
import argparse
import hmac
import json
import os
from pathlib import Path
import secrets
import socket
from threading import Lock
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlsplit, parse_qs
from urllib.request import urlopen

CONFIG_PATH = Path("/root/wifi1-blue-hsv.json")
KEY_PATH = Path("/root/wifi1-blue-tuner.key")


def validate_config(config):
    result = {}
    labels = ("lblue", "dblue") + tuple(label for label in ("red", "yellow", "green", "black") if label in config)
    for label in labels:
        values = config[label]
        if len(values) != 6 or any(type(value) is not int for value in values):
            raise ValueError("HSV ranges require six integers per colour")
        for i, maximum in enumerate((179, 255, 255)):
            lo, hi = values[2*i:2*i+2]
            wrap_red = label == "red" and i == 0 and 0 <= hi < lo <= maximum
            if not wrap_red and not 0 <= lo <= hi <= maximum:
                raise ValueError("Invalid HSV range")
        result[label] = values
    for field, lo, hi in (("ratio", 50, 100), ("yolo_keep", 40, 100)):
        value = config[field]
        if type(value) is not int or not lo <= value <= hi:
            raise ValueError("Invalid " + field)
        result[field] = value
    return result


def announce(port):
    """Respond to local desktop discovery probes without exposing the key."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind(("0.0.0.0", port))
        name = socket.gethostname().split(".", 1)[0]
        reply = ("WIFI1-HSV " + name + " " + str(port)).encode("ascii")
        while True:
            message, source = sock.recvfrom(128)
            if message == b"WIFI1-HSV-DISCOVER":
                sock.sendto(reply, source)


def snapshot():
    with urlopen("http://127.0.0.1:8000/stream", timeout=3) as stream:
        data = bytearray()
        while len(data) < 2_000_000:
            chunk = stream.read(4096)
            if not chunk:
                break
            data.extend(chunk)
            start = data.find(b"\xff\xd8")
            end = data.find(b"\xff\xd9", start + 2) if start >= 0 else -1
            if end >= 0:
                return bytes(data[start:end + 2])
    raise ValueError("No JPEG from wifi1")


def run():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--display-host", default=socket.gethostname().split(".", 1)[0] + ".local")
    parser.add_argument("--port", type=int, default=8001)
    args = parser.parse_args()
    try:
        with KEY_PATH.open("r", encoding="ascii") as key:
            token = key.read().strip()
    except FileNotFoundError:
        token = secrets.token_urlsafe(18)
        fd = os.open(KEY_PATH, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
        with os.fdopen(fd, "w", encoding="ascii") as key:
            key.write(token + "\n")
            key.flush()
            os.fsync(key.fileno())
    if len(token) < 8 or not token.isascii():
        raise ValueError("Invalid tuner access key")
    config_lock = Lock()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_):
            pass  # The URL carries the per-session access token.

        def reply(self, code, body, content_type):
            self.send_response(code)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("Referrer-Policy", "no-referrer")
            self.end_headers()
            self.wfile.write(body)

        def route(self):
            parts = urlsplit(self.path)
            if not hmac.compare_digest(parse_qs(parts.query).get("key", [""])[0], token):
                self.send_error(403)
                return None
            return parts.path

        def do_GET(self):
            path = self.route()
            if path is None:
                return
            if path == "/":
                self.reply(200, b'{"device":"MaixCam2","interface":"wifi1 HSV desktop","api":2}', "application/json")
            elif path == "/config":
                self.reply(200, CONFIG_PATH.read_bytes() if CONFIG_PATH.exists() else b"null", "application/json")
            elif path == "/frame":
                try:
                    frame = snapshot()
                except (OSError, ValueError):
                    self.send_error(502, "wifi1 stream unavailable")
                    return
                self.reply(200, frame, "image/jpeg")
            else:
                self.send_error(404)

        def do_POST(self):
            path = self.route()
            if path is None:
                return
            if path != "/config":
                self.send_error(404)
                return
            try:
                size = int(self.headers.get("Content-Length", 0))
                if not 0 < size <= 2048:
                    raise ValueError("Invalid body size")
                config = validate_config(json.loads(self.rfile.read(size)))
                with config_lock:
                    tmp = CONFIG_PATH.with_suffix(".tmp")
                    tmp.write_text(json.dumps(config), encoding="utf-8")
                    os.replace(tmp, CONFIG_PATH)
            except (OSError, ValueError, KeyError, TypeError):
                self.send_error(400, "Invalid HSV configuration")
                return
            self.reply(200, b"{}", "application/json")

    server = ThreadingHTTPServer(("0.0.0.0", args.port), Handler)
    from threading import Thread
    Thread(target=announce, args=(args.port,), daemon=True).start()
    print("HSV desktop service is ready at {}:{}".format(args.display_host, args.port), flush=True)
    server.serve_forever()


if __name__ == "__main__":
    run()
