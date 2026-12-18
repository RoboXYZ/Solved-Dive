# SPDX-License-Identifier: GPL-3.0-only
"""Common HTTP interface for the RGB and depth consoles."""
import gzip
from html import escape
from http.server import BaseHTTPRequestHandler
from importlib.resources import files

from .. import web


class ConsoleHandler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"
    rgb = False
    task_title = ""
    speed = 1

    def serve_console(self):
        path = self.path.partition("?")[0]
        if path == "/":
            page = files(web).joinpath("index.html").read_text(encoding="utf-8")
            if self.rgb:
                title = escape(self.task_title)
                page = page.replace("<body>", f'<body data-rgb data-title="{title}" data-speed="{self.speed:g}">')
            self.send(page.encode(), "text/html; charset=utf-8")
            return True
        if not path.startswith("/assets/"):
            return False
        name = path.removeprefix("/assets/")
        mime = {".css": "text/css", ".mjs": "text/javascript"}
        for asset in files(web).iterdir():
            if asset.name == name and asset.is_file():
                kind = mime.get("." + name.rsplit(".", 1)[-1])
                if kind:
                    self.send(asset.read_bytes(), kind + "; charset=utf-8")
                    return True
        self.send_error(404)
        return True

    def log_message(self, *args):
        pass

    def send(self, data, mime="application/json", stamp=None, cache=False):
        self.send_response(200)
        self.send_header("Content-Type", mime)
        self.send_header(
            "Cache-Control", "private,max-age=86400" if cache else "no-store"
        )
        if stamp:
            self.send_header("X-Frame", str(stamp))
        if (
            mime.startswith(("text/", "application/json"))
            and len(data) > 1024
            and "gzip" in self.headers.get("Accept-Encoding", "")
        ):
            data = gzip.compress(data, compresslevel=3)
            self.send_header("Content-Encoding", "gzip")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)
