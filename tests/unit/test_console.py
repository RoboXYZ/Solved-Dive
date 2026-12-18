# SPDX-License-Identifier: GPL-3.0-only
"""Exercise the same browser resources from a source checkout or a wheel."""
from http.server import ThreadingHTTPServer
import threading
import unittest
from urllib.error import HTTPError
from urllib.request import urlopen

from solved_dive.serving.console import ConsoleHandler


class ConsoleTest(unittest.TestCase):
    def setUp(self):
        class Handler(ConsoleHandler):
            rgb = True
            speed = 2
            task_title = 'Pick "A" & B'

            def do_GET(self):
                if not self.serve_console():
                    self.send_error(404)

        server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        self.addCleanup(server.server_close)
        thread = threading.Thread(target=server.serve_forever, args=(0.02,), daemon=True)
        thread.start()
        self.addCleanup(thread.join)
        self.addCleanup(server.shutdown)
        self.url = f"http://127.0.0.1:{server.server_port}"

    def test_rgb_page_and_assets(self):
        with urlopen(self.url + "/?stats=1", timeout=3) as response:
            html = response.read().decode()
        self.assertIn('data-title="Pick &quot;A&quot; &amp; B"', html)
        self.assertIn('data-speed="2"', html)
        for name, mime in [("style.css", "text/css"), ("app.mjs", "text/javascript")]:
            path = "/assets/" + name
            self.assertIn(path, html)
            with urlopen(self.url + path, timeout=3) as response:
                self.assertEqual(response.headers.get_content_type(), mime)
                self.assertTrue(response.read())

    def test_assets_do_not_expose_python_or_other_directories(self):
        for path in ["__init__.py", "../cli.py", "missing.mjs"]:
            with self.assertRaises(HTTPError) as error:
                urlopen(self.url + "/assets/" + path, timeout=3)
            self.assertEqual(error.exception.code, 404)
            error.exception.close()
