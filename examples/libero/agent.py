# SPDX-License-Identifier: GPL-3.0-only
"""RoboParty Policy / Skydive adapter. Talks only to the local simulator."""

import os
import base64, io, json, time, sys, urllib.request as http
from math import cos, sin, radians

C, S = cos(radians(15)), sin(radians(15))
from PIL import Image, ImageDraw
from rua import Profile, Control, Policy, Skydive, Observation
from rua.providers import VisionCallback
from rua.panel import board

profile = Profile(
    ("xy", "yz", "perspective"),
    tuple(Control(k, k.upper()) for k in ["close", "open", "left", "right"]),
    "White circle: gripper. Panels share horizontal Y. In XY, right is +Y and down is +X. In the elevated side view the vertical line is calibrated to the selected depth. Click XY to lock horizontal position, then YZ to select height and move in a straight line. "
    "Only vertical coordinate matters on YZ. Use multiple waypoints. Grasp the right rim, not the center. "
    "Lift before transporting. LEFT/RIGHT turn the wrist. Finish only after success.",
    ("xy", "yz"),
    max_age=5,
    action_timeout=40,
    max_actions=90,
)
url = f"http://127.0.0.1:{int(os.getenv('DEPTH_PORT', '8791'))}/"


def read():
    with http.urlopen(url + "state", timeout=10) as r:
        return json.load(r)


def post(cmd, s, path=None):
    req = http.Request(
        url + "action",
        json.dumps(dict(cmd=cmd, path=path, version=s["version"])).encode(),
        {"X-Arm": "1", "X-View": "side15"},
    )
    with http.urlopen(req, timeout=10) as r:
        r.read()


def views(s, pending):
    im = {
        n: Image.open(io.BytesIO(base64.b64decode(x))).convert("RGB").resize((720, 540))
        for n, x in zip(profile.cameras, s["images"])
    }
    x, y, z = s["pos"]
    for k, v in [
        ("xy", 270 + 1080 * (x + 0.03)),
        ("yz", 270 + 1080 * ((x + 0.03) * S + (1.076 - z) * C)),
    ]:
        g = ImageDraw.Draw(im[k])
        u = 360 + 1080 * (y - 0.1)
        g.ellipse((u - 10, v - 10, u + 10, v + 10), outline="white", width=4)
        if pending:
            u, v = pending
            if k == "xy":
                g.ellipse((u - 8, v - 8, u + 8, v + 8), outline="cyan", width=4)
            else:
                g.line((u, 0, u, 540), "cyan", 3)
    return im


def replay_backend(s):
    obs = Observation(0, 0, views(s, None), "ready")
    _, zones = board(profile, obs, "READY", 1, "")
    clicks = []
    for p in [
        (-75, 48, 1050),
        (-75, 48, 921),
        "close",
        (-75, 48, 1090),
        (57, 233, 1090),
        (57, 233, 960),
        "open",
        (57, 233, 1070),
        "done",
    ]:
        if isinstance(p, str):
            l, t, r, b = next(z.rect for z in zones if z.key == p)
            clicks.append(((l + r) // 2, (t + b) // 2))
        else:
            x, y, z = p
            for cam, v in [
                ("xy", 270 + 1.08 * (x + 30)),
                ("yz", 270 + 1.08 * ((x + 30) * S + (1076 - z) * C)),
            ]:
                l, t, r, b = next(q.rect for q in zones if q.cam == cam)
                clicks.append(
                    (
                        round(l + (360 + 1.08 * (y - 100)) * (r - l) / 720 - 0.5),
                        round(t + v * (b - t) / 540 - 0.5),
                    )
                )
    return VisionCallback(lambda *_: clicks.pop(0))


def main():
    if sys.argv[1:] not in (["--replay"], ["--live"], ["--live", "--use-codex-login"]):
        raise SystemExit("Specify --replay or --live [--use-codex-login]")
    s = read()
    if s["busy"] or s["steps"] != 12:
        raise SystemExit("Reset the scene before starting")
    backend = (
        replay_backend(s)
        if "--replay" in sys.argv
        else Skydive(use_codex_login="--use-codex-login" in sys.argv)
    )
    pi = Policy(profile, backend, output=".tmp/runs")
    pi.reset("Pick the black bowl from table center and place on the plate.")
    pending = None
    n = 0
    deadline = time.monotonic() + 360

    def submit():
        nonlocal n
        n += 1
        pi.submit(
            n,
            views(s, pending),
            ("SUCCESS " if s["success"] else "")
            + ("select Z" if pending else "select XY")
            + " XYZ mm "
            + str([round(v * 1000) for v in s["pos"]]),
        )

    try:
        while not pi.stop_event.is_set() and time.monotonic() < deadline:
            submit()
            a = pi.poll()
            if not a:
                time.sleep(0.10)
                continue
            print(a.name, a.camera, a.xy, flush=True)
            if a.name == "done":
                pi.feedback(a.id, "completed", "finished")
                print("LIBERO success", s["success"])
                return 0 if s["success"] else 1
            if a.name == "point" and a.camera == "xy":
                pending = a.xy
                pi.feedback(a.id, "completed", "XY locked. Choose height on YZ.")
                continue
            path = None
            if a.name == "point":
                if not pending:
                    pi.feedback(a.id, "rejected", "choose XY first")
                    continue
                u, v = pending
                path = [
                    [
                        (v - 270) / 1080 - 0.03,
                        0.1 + (u - 360) / 1080,
                        1.076 + (270 - a.xy[1] + (v - 270) * S) / (1080 * C),
                    ]
                ]
            pending = None
            post("move" if path else a.name, s, path)
            while True:
                s = read()
                submit()
                if not s["busy"]:
                    break
                if not pi.valid(a.id):
                    post("stop", s)
                time.sleep(0.12)
            pi.feedback(a.id, "completed" if s["note"] == "OK" else "failed", s["note"])
        return 1
    finally:
        pi.close()


if __name__ == "__main__":
    sys.exit(main())
