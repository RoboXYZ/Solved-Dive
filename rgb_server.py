# SPDX-License-Identifier: GPL-3.0-only
"""RGB teleoperation adapter. No simulator scene, depth, reward or contact endpoints."""

import base64, os, time, threading, queue, json, socket, gzip
from pathlib import Path

# Simulation pacing only. The controller and physics use the original time steps.
speed = float(os.getenv("SKY_SIM_SPEED", "1"))
if speed not in (1, 2):
    raise ValueError("SKY_SIM_SPEED must be 1 or 2")
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import numpy as np
import mujoco
from arm import Arm, get_libero_path

TASKS = {
    "cheese": ("put_the_cream_cheese_in_the_bowl", "把奶油奶酪放进碗里"),
    "stove": ("put_the_bowl_on_the_stove", "把碗放到炉灶上"),
    "drawer": ("open_the_middle_drawer_of_the_cabinet", "拉开柜子的中层抽屉"),
    "drawer_cheese": (
        "open_the_middle_drawer_of_the_cabinet",
        "拉开中层抽屉，把奶油奶酪放进去",
    ),
    "plate": ("push_the_plate_to_the_front_of_the_stove", "把盘子推到炉灶前方"),
}
task = os.getenv("SKY_TASK", "")
if task and task not in TASKS:
    raise ValueError("Unknown SKY_TASK")

PORT = int(os.getenv("RGB_PORT", "8794"))
os.environ["SKY_STRICT"] = "1"


class CameraArm(Arm):
    scene_seed = int(os.getenv("SKY_SEED", "41"))

    if task:
        task_path = str(
            Path(get_libero_path("bddl_files"))
            / "libero_goal"
            / (TASKS[task][0] + ".bddl")
        )

    def reset(self):
        super().reset()
        m = self.env.sim.model._model
        for name in ("birdview", "frontview", "agentview"):
            i = m.camera(name).id
            m.cam_orthographic[i] = 0
            if name == "agentview":
                normal = np.array([0.6, 0.8, 0.0]) * np.sqrt(0.75) + [0.0, 0.0, 0.5]
                right = np.array([-0.8, 0.6, 0.0])
                m.cam_pos[i] = np.array([-0.24, 0.04, 1.23]) + normal * 2
                mujoco.mju_mat2Quat(
                    m.cam_quat[i],
                    np.stack(
                        [right, np.cross(normal, right), normal], axis=1
                    ).flatten(),
                )
                m.cam_fovy[i] = np.degrees(2 * np.arctan(0.56 / 2))
            else:
                m.cam_fovy[i] = np.degrees(2 * np.arctan(0.25 / 1.5))
        self.env.sim.forward()

    def gripper_contact(self):
        # Direction control uses robot tracking error, never object contact labels.
        return False

    def state(self):
        return dict(
            q=self.env.sim.data._data.qpos[:9].round(7).tolist(),
            pos=self.pos.tolist(),
            basis=self.orientation().as_matrix().tolist(),
            steps=self.steps,
            grip=self.grip,
            index=getattr(self, "path_index", 0),
            trace=self.trace[-80:],
        )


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


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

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
            page = (
                Path(__file__)
                .with_name("index.html")
                .read_bytes()
                .replace(b"<body>", b"<body data-rgb>")
            )
            if task:
                page = page.replace(
                    "双视角抓取与搬运".encode(), TASKS[task][1].encode()
                ).replace(b"LIBERO Spatial", b"LIBERO Goal")
            if speed == 2:
                page = page.replace(
                    "RGB 相机".encode(), "RGB 相机　·　仿真 2×".encode()
                )
            self.send(page, "text/html; charset=utf-8")
        elif self.path == "/robot-model":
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
    due = t0 + ticks * (0.04485 / speed) - 0.080
    if listeners and (ticks == 1 or now - last_image >= 0.038):
        frames += int(snapshot("Moving", True))
        render_time += time.monotonic() - now
        last_image = now
    if cancel.wait(max(0, due - time.monotonic())):
        raise ValueError("Stopped")


if __name__ == "__main__":
    from rgb_camera import CameraStream

    a = CameraArm()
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
