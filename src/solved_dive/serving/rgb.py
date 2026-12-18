# SPDX-License-Identifier: GPL-3.0-only
"""RGB teleoperation adapter. No simulator scene, depth, reward or contact endpoints."""

import base64, os, time, threading, queue, json, socket
from http.server import ThreadingHTTPServer

from .console import ConsoleHandler
from ..sim.rgb import CameraArm
from ..sim.tasks import TASKS

# Simulation pacing only. The controller and physics use the original time steps.
SPEED = float(os.getenv("SKY_SIM_SPEED", "1"))
if SPEED not in (1, 2):
    raise ValueError("SKY_SIM_SPEED must be 1 or 2")
task = os.getenv("SKY_TASK", "")
if task and task not in TASKS:
    raise ValueError("Unknown SKY_TASK")

PORT = int(os.getenv("RGB_PORT", "8794"))
os.environ["SKY_STRICT"] = "1"


jobs = queue.Queue()
cancel = threading.Event()
guard = threading.Lock()
state = {}
busy = False
listeners = set()
acks = {}
last_image = 0


def broadcast(msg):
    payload = b"data:" + json.dumps(msg, separators=(",", ":")).encode() + b"\n\n"
    for channel in listeners:
        if channel.full():
            try:
                channel.get_nowait()
            except queue.Empty:
                pass
        channel.put_nowait((msg["version"], msg["busy"], payload))


def publish(frame_id, details, note, moving, images):
    global state, busy
    data = [base64.b64encode(image).decode("ascii") for image in images]
    with guard:
        state = dict(**details, note=note, version=frame_id, rgb=data)
        busy = moving
        broadcast(dict(**state, busy=busy))


def snapshot(note="", moving=False):
    return cameras.submit(a.state(), note, moving)


class Handler(ConsoleHandler):
    rgb = True
    task_title = TASKS[task][1] if task else ""
    speed = SPEED

    def events(self):
        import secrets, zlib

        token = secrets.token_hex(12)
        self.send_response(200)
        compressor = None
        if "gzip" in self.headers.get("Accept-Encoding", ""):
            compressor = zlib.compressobj(2, wbits=31)
            self.send_header("Content-Encoding", "gzip")

        def write(payload):
            if compressor:
                payload = compressor.compress(payload) + compressor.flush(
                    zlib.Z_SYNC_FLUSH
                )
            self.wfile.write(payload)

        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Connection", "close")
        self.end_headers()
        self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.close_connection = True
        ch = queue.Queue(1)
        with guard:
            listeners.add(ch)
            acks[token] = 0
            initial = dict(state, busy=busy)
        try:
            write(
                b"id:"
                + token.encode()
                + b"\ndata:"
                + json.dumps(initial).encode()
                + b"\n\n"
            )
            # TCP over SSH can buffer seconds of stale pictures. Limit unacknowledged
            # motion frames per viewer. Always deliver the stationary frame.
            pending = []
            while True:
                try:
                    version, moving, frame = ch.get(timeout=10)
                except queue.Empty:
                    write(b":ping\n\n")
                    continue
                if moving:
                    now = time.monotonic()
                    pending = [
                        (v, t) for v, t in pending if v > acks[token] and now - t < 1
                    ]
                    if len(pending) >= 4:
                        continue
                    pending.append((version, now))
                else:
                    pending.clear()
                write(frame)
        except OSError:
            pass
        finally:
            with guard:
                listeners.discard(ch)
                acks.pop(token, None)

    def do_GET(self):
        if self.serve_console():
            return
        if self.path == "/robot-model":
            self.send(a.model_json)
        elif self.path == "/events?view=rgb":
            self.events()
        else:
            self.send_error(404)

    def do_POST(self):
        global busy
        if (
            self.path not in ("/action", "/ack")
            or self.headers.get("X-Arm") != "1"
            or self.headers.get("Host")
            not in (f"localhost:{PORT}", f"127.0.0.1:{PORT}")
        ):
            return self.send_error(403)
        try:
            size = int(self.headers["Content-Length"])
            if not 0 < size <= 65536:
                raise ValueError()
            data = json.loads(self.rfile.read(size))
            if self.path == "/ack":
                token = data["stream"]
                version = int(data["version"])
                with guard:
                    if token in acks:
                        acks[token] = max(acks[token], version)
                return self.send(b"{}")
            if data.get("cmd") not in (
                "move",
                "open",
                "close",
                "rotate",
                "pivot",
                "reset",
                "stop",
            ):
                return self.send_error(400)
            with guard:
                if data["cmd"] == "stop":
                    cancel.set()
                elif self.headers.get("X-View") != "side15":
                    return self.send_error(409)
                elif busy or data["version"] != state["version"]:
                    return self.send_error(409)
                else:
                    busy = True
                    cancel.clear()
                    jobs.put(data)
            self.send(b"{}")
        except (ValueError, KeyError, TypeError):
            self.send_error(400)


def progress():
    global last_image, frames, ticks, render_time
    if cancel.is_set():
        raise ValueError("Stopped")
    now = time.monotonic()
    ticks += 1
    # Budget for visual updates on the 2x clock. No physics steps are dropped.
    # G4 baseline with three fixed RGB cameras: 75.8404 s / 1691 ticks.
    # Reserve one image and final step for the stationary frame after each command.
    due = t0 + ticks * (0.04485 / SPEED) - 0.080
    if listeners and (ticks == 1 or now - last_image >= 0.038):
        frames += int(snapshot("Moving", True))
        render_time += time.monotonic() - now
        last_image = now
    if cancel.wait(max(0, due - time.monotonic())):
        raise ValueError("Stopped")


if __name__ == "__main__":
    from ..sim.camera import CameraStream

    a = CameraArm(task, int(os.getenv("SKY_SEED", "41")))
    cameras = CameraStream(a.env.sim, publish)
    snapshot()
    http = ThreadingHTTPServer(("127.0.0.1", PORT), Handler)
    threading.Thread(target=http.serve_forever, daemon=True).start()
    print("RGB ready", os.getpid())
    try:
        while True:
            data = jobs.get()
            t0 = time.monotonic()
            s0 = a.steps
            frames = ticks = 0
            render_time = 0.0
            try:
                a.action(data["cmd"], data.get("path"), progress)
                note = "OK"
            except (ValueError, TypeError) as e:
                note = str(e)
            snapshot(note)
            print(
                data["cmd"],
                a.steps - s0,
                round(time.monotonic() - t0, 4),
                note,
                frames,
                round(render_time, 3),
            )
    finally:
        cameras.close()
        a.env.close()
