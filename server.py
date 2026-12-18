# SPDX-License-Identifier: GPL-3.0-only
import gzip, struct
from concurrent.futures import ThreadPoolExecutor
import zlib, numpy as np
import socket, json, threading, queue, time, io, base64, os
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from arm import Arm

jobs = queue.Queue()
cancel = threading.Event()
guard = threading.Lock()
state = {}
busy = False
listeners = set()
pool = ThreadPoolExecutor(4)
packet = b""
frame_id = 0
frame_requested = True
last_image = last_pos = 0


def pack_view(frame, quality):
    im, z = frame
    x = ((np.arange(480) + 0.5) * im.width / 480).astype(int)
    y = ((np.arange(360) + 0.5) * im.height / 360).astype(int)
    mm = np.rint(z[y[:, None], x] * 1000).clip(-32767, 32767).astype("<i2")
    mm[:, 1:] = np.diff(mm, axis=1)
    b = io.BytesIO()
    im.save(b, "WEBP", quality=quality, method=0)
    return b.getvalue(), zlib.compress(mm.tobytes(), 2)


def capture(final):
    # Keep OpenGL on the simulation thread. Encode independent views concurrently.
    work = [
        pool.submit(pack_view, a.frame(name, w, True), q)
        for name, w, q in [
            ("birdview", 960, 84),
            ("frontview", 960, 84),
            ("wide", 640, 82),
        ]
    ]
    agent = io.BytesIO()
    if final:
        a.frame("agentview", 256).save(agent, "WEBP", quality=60, method=0)
    frames = [job.result() for job in work]
    images, depths = map(list, zip(*frames))
    if not final:
        depths[2] = b""
    parts = images + depths
    data = struct.pack("<6I", *map(len, parts)) + b"".join(parts)
    return data, [
        base64.b64encode(im).decode()
        for im in [*images[:2], agent.getvalue(), images[2]]
    ] if final else None


def compact(msg):
    # MuJoCo quaternions (w,x,y,z) and positions share one fixed-size record.
    # 0.1 mm position resolution, full state supplied at the end of each action.
    d = a.env.sim.data._data
    indices = a.movers
    buf = np.empty((len(indices) + 1, 7), dtype="<i2")
    buf[:-1, :4] = np.rint(d.xquat[indices] * 32767)
    buf[:-1, 4:] = np.rint(d.xpos[indices] * 10000).clip(-32767, 32767)
    import mujoco

    q = np.empty(4)
    mujoco.mju_mat2Quat(q, np.asarray(msg["basis"]).ravel())
    buf[-1, :4] = np.rint(q * 32767)
    buf[-1, 4:] = np.rint(np.asarray(msg["pos"]) * 10000)
    data = dict(
        busy=True,
        steps=msg["steps"],
        version=msg["version"],
        pose=base64.b64encode(buf).decode(),
    )
    if "frame" in msg:
        data["frame"] = msg["frame"]
    return b"data:" + json.dumps(data, separators=(",", ":")).encode() + b"\n\n"


def broadcast(msg):
    payload = b"data:" + json.dumps(msg, separators=(",", ":")).encode() + b"\n\n"
    small = compact(msg) if msg.get("busy") else payload
    for channel in listeners:
        if channel.full():
            try:
                channel.get_nowait()
            except queue.Empty:
                pass
        channel.put_nowait(small if channel.smooth else payload)


def snapshot(note=""):
    global state, packet, busy, frame_id, frame_requested
    version = time.time_ns() // 1000
    details = a.state()
    details["live"] = a.live_pose()
    details["trace"] = [[round(v, 4) for v in p] for p in details["trace"][-80:]]
    with guard:
        if listeners and busy:
            broadcast(dict(**details, note="Moving", version=version - 1, busy=True))
    data, images = capture(True)
    with guard:
        packet, frame_id = data, version
        frame_requested = True
        state = dict(**details, images=images, note=note, version=version)
        busy = False
        broadcast(
            dict(**details, note=note, version=version, busy=False, frame=frame_id)
        )


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def events(self):
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Connection", "close")
        self.end_headers()
        self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.close_connection = True
        ch = queue.Queue(4)
        ch.smooth = self.path.endswith("fluid")
        with guard:
            listeners.add(ch)
            initial = dict(
                {k: v for k, v in state.items() if k != "images"},
                busy=busy,
                frame=frame_id,
            )
        try:
            self.wfile.write(b"data:" + json.dumps(initial).encode() + b"\n\n")
            while True:
                try:
                    frame = ch.get(timeout=10)
                except queue.Empty:
                    frame = b":ping\n\n"
                self.wfile.write(frame)
        except OSError:
            pass
        finally:
            with guard:
                listeners.discard(ch)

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
            mime.startswith(("text/html", "application/json"))
            and len(data) > 1024
            and "gzip" in self.headers.get("Accept-Encoding", "")
        ):
            data = gzip.compress(data, compresslevel=3)
            self.send_header("Content-Encoding", "gzip")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        if self.path.partition("?")[0] == "/":
            self.send(Path("index.html").read_bytes(), "text/html; charset=utf-8")
        elif self.path in ("/events?view=hd", "/events?view=fluid"):
            self.events()
        elif self.path == "/events?view=side15":
            self.send_response(204)
            self.end_headers()
        elif self.path.startswith("/live-scene?"):
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Encoding", "gzip")
            self.send_header("Cache-Control", "private,max-age=604800")
            self.send_header("Content-Length", str(len(scene)))
            self.end_headers()
            self.wfile.write(scene)
        elif self.path == "/fallback":
            global fallback_until
            fallback_until = time.monotonic() + 45
            self.send(b"{}")
        elif self.path == "/frame":
            global frame_requested
            with guard:
                data, stamp = packet, frame_id
                frame_requested = True
            self.send(data, "application/octet-stream", stamp)
        elif self.path == "/events":
            self.send(b"", "text/event-stream")
        elif self.path.partition("?")[0] == "/model":
            self.send(a.model_json, cache="?" in self.path)
        elif self.path == "/version":
            self.send(json.dumps([state["version"], busy]).encode())
        elif self.path == "/state":
            with guard:
                reply = dict(state, busy=busy)
            self.send(json.dumps(reply).encode())
        else:
            self.send_error(404)

    def do_POST(self):
        global busy
        if (
            self.path != "/action"
            or self.headers.get("X-Arm") != "1"
            or self.headers.get("Host") not in ("localhost:8791", "127.0.0.1:8791")
        ):
            return self.send_error(403)
        try:
            size = int(self.headers["Content-Length"])
            if not 0 < size <= 65536:
                raise ValueError()
            data = json.loads(self.rfile.read(size))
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
    if cancel.is_set():
        raise ValueError("Stopped")
    global last_pos, last_image, packet, frame_id, frame_requested
    now = time.monotonic()
    if not listeners or now - last_pos < 0.015:
        return
    last_pos = now
    msg = dict(
        live=a.live_pose(),
        q=a.env.sim.data._data.qpos[:9].round(6).tolist(),
        basis=a.orientation().as_matrix().tolist(),
        pos=a.pos.tolist(),
        steps=a.steps,
        busy=True,
        note="Moving",
        version=time.time_ns() // 1000,
    )
    if (
        frame_requested
        and now - last_image > 0.24
        and time.monotonic() < fallback_until
    ):
        last_image = now
        data, _ = capture(False)
        with guard:
            frame_requested = False
            packet, frame_id = data, msg["version"]
            msg["frame"] = frame_id
    with guard:
        state.update({k: v for k, v in msg.items() if k not in ("frame", "busy")})
        broadcast(msg)


if __name__ == "__main__":
    a = Arm()
    fallback_until = 0
    scene = a.live_scene()
    snapshot()
    http = ThreadingHTTPServer(("127.0.0.1", 8791), Handler)
    threading.Thread(target=http.serve_forever, daemon=True).start()
    print("ready", os.getpid())
    try:
        while True:
            data = jobs.get()
            start = a.steps
            last_image = time.monotonic() - 0.12
            last_pos = time.monotonic() - 0.02
            try:
                if data["cmd"] == "demo":
                    if a.steps != 12:
                        raise ValueError("Reset first")
                    for p in [
                        (-75, 48, 1050),
                        (-75, 48, 921),
                        "close",
                        (-75, 48, 1090),
                        (57, 233, 1090),
                        (57, 233, 960),
                        "open",
                        (57, 233, 1070),
                    ]:
                        progress()
                        if isinstance(p, str):
                            a.action(p, callback=progress)
                        else:
                            a.move([[v / 1000 for v in p]], progress)
                else:
                    a.action(data["cmd"], data.get("path"), progress)
                note = "OK"
            except (ValueError, TypeError) as e:
                note = str(e)
            snapshot(note)
            print(
                json.dumps(
                    dict(
                        action=data,
                        note=note,
                        steps=a.steps if data["cmd"] == "reset" else a.steps - start,
                        success=state["success"],
                        pos=state["pos"],
                    )
                )
            )

    finally:
        a.env.close()
