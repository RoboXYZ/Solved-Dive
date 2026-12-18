# SPDX-FileCopyrightText: 2026 RoboParty
# SPDX-License-Identifier: GPL-3.0-only

"""Modified for XY/XZ waypoint control. Derived from examples/pads.py."""

import argparse
import json
import time
import uuid

import mujoco as mj
import numpy as np
from PIL import Image

from rua import Control, Policy, Profile, Skydive, VisionChat


from PIL import ImageDraw
from examples.pads import world, Judge, COLORS
from motion import Motion
from rua.panel import font

PROFILE = Profile(
    ("overhead", "side"),
    (Control("lift", "Lift to 126 mm"), Control("press", "Press at 61 mm")),
    "Click overhead XY first, then click side XZ to move. X is locked to the vertical line. "
    "For travel select the high line. Press only when aligned, then Lift before moving to another pad. "
    "The white ring is the tip. The cyan cross is pending XY.",
    ("overhead", "side"),
    action_timeout=6,
)


class Stage:
    def __init__(self, policy, d):
        self.pi, self.d = policy, d
        self.arm = Motion(d)
        self.pending = self.action = None
        self.stop_count = 0

    def choose(self, a):
        if a.name == "point" and a.camera == "overhead":
            x, y = a.xy
            if abs(x - 320) > 285 or abs(240 - y) > 228:
                raise ValueError("outside XY")
            self.pending = (x - 320, 240 - y)
            return None
        if a.name == "point" and a.camera == "side" and self.pending is not None:
            z = np.clip(round((300 - a.xy[1]) / 2), 55, 126)
            target = [*self.pending, z]
        elif a.name in ("press", "lift"):
            target = [*self.arm.goal[:2], 61 if a.name == "press" else 126]
        else:
            raise ValueError("select overhead XY first")
        self.pending = None
        return target

    def tick(self):
        a = self.action
        if a and not self.pi.valid(a.id):
            self.arm.busy = False
            self.arm.goal = self.arm.pos.copy()
            self.stop_count += 1
            self.pi.feedback(a.id, "cancelled", "stopped")
            self.action = None
        elif a and not self.arm.busy:
            ok = np.linalg.norm(self.arm.goal - self.arm.pos) < 4
            self.pi.feedback(a.id, "completed" if ok else "failed", self.telemetry())
            self.action = None
        elif not a:
            a = self.pi.poll()
            if a:
                if a.name == "done":
                    self.pi.feedback(a.id, "completed", "finished")
                else:
                    try:
                        goal = self.choose(a)
                        if goal is None:
                            self.pi.feedback(
                                a.id, "completed", "XY locked. Choose side height."
                            )
                        else:
                            self.arm.start([goal])
                            self.action = a
                    except ValueError as e:
                        self.pi.feedback(a.id, "rejected", str(e))
        self.arm.tick()

    def telemetry(self):
        return "XYZ mm %+.0f %+.0f %.0f" % tuple(self.arm.pos) + (
            " | SELECT Z" if self.pending else " | SELECT XY"
        )

    def views(self):
        # Orthographic schematic of visible pad geometry. No goal IDs in observations.
        top = Image.new("RGB", (640, 480), "#213346")
        side = Image.new("RGB", (640, 320), "#213346")
        t, s = ImageDraw.Draw(top), ImageDraw.Draw(side)
        for name, color in zip(COLORS, ["#ef423b", "#328aff", "#28bf82", "#ffbf35"]):
            x, y, z = self.d.body(name).xpos * 1000
            u, v = 320 + x, 240 - y
            t.ellipse(
                (u - 61, v - 61, u + 61, v + 61), fill=color, outline="white", width=2
            )
            s.rectangle((u - 61, 300 - 2 * (z + 11), u + 61, 256), fill=color)
        for z in [126, 61]:
            h = 300 - 2 * z
            s.line((0, h, 640, h), "#c0dfef", 2)
            s.text((5, h - 24), str(z) + " mm", font=font(18))
        x, y, z = self.arm.pos
        t.ellipse((309 + x, 229 - y, 331 + x, 251 - y), outline="white", width=4)
        s.ellipse(
            (309 + x, 289 - 2 * z, 331 + x, 311 - 2 * z), outline="white", width=4
        )
        if self.pending:
            u, v = 320 + self.pending[0], 240 - self.pending[1]
            t.line((u - 15, v, u + 15, v), "cyan", 4)
            t.line((u, v - 15, u, v + 15), "cyan", 4)
            s.line((u, 0, u, 320), "cyan", 3)
        return dict(overhead=np.array(top), side=np.array(side))


def main(args):
    m = world(args.seed)
    d = mj.MjData(m)
    mj.mj_forward(m, d)
    stage = Stage(None, d)
    see = stage.views
    if args.preview:
        from rua import Observation
        from rua.panel import board

        board(
            PROFILE,
            Observation(
                0,
                0,
                {k: Image.fromarray(a) for k, a in see().items()},
                "XYZ 0 0 0 mm / UP",
            ),
            "READY",
            1,
            "No motion yet",
        )[0].save(args.preview)
        return
    required = args.order.upper().split(",")
    if not all(c in COLORS for c in required):
        raise ValueError("unknown task")
    task = (
        "Press the spring pads in this exact order: "
        + ", then ".join(required)
        + ". Use the tip, touch each exactly once and no other pad. Lift clear after the last press, then click Finish task."
    )
    revised = args.retarget.upper().split(",") if args.retarget else []
    if any(c not in COLORS for c in revised):
        raise ValueError("unknown new task")
    correction = (
        (
            "Replace the entire goal now. Ignore the previous order. Press only "
            + ", then ".join(revised)
            + ". Touch each once, lift clear, then click Finish task."
        )
        if revised
        else ""
    )
    changed = False
    judge = Judge(m, revised or required)
    from dataclasses import replace

    backend = (
        Skydive(use_codex_login=args.use_codex_login)
        if args.provider == "skydive"
        else VisionChat(timeout=args.vision_timeout)
    )
    print(f"Backend: {type(backend).__name__} | run: {args.name}", flush=True)
    prof_kw = {"patch_threshold": args.patch_threshold}
    if args.max_age is not None:
        prof_kw["max_age"] = args.max_age
    if args.inference_timeout is not None:
        prof_kw["inference_timeout"] = args.inference_timeout
    if args.action_timeout is not None:
        prof_kw["action_timeout"] = args.action_timeout
    pi = Policy(
        replace(PROFILE, **prof_kw),
        backend=backend,
        record=args.record,
    )
    stage.pi = pi
    pi.reset(task, args.name)
    folder = pi.log.folder

    def capture(n):
        ts = time.monotonic()
        cams = see()
        pi.submit(n, cams, stage.telemetry(), captured=ts)
        if args.record and n % 10 == 1:
            Image.fromarray(np.hstack(tuple(cams.values()))).save(
                folder / f"rgb-{n:06}.jpg", quality=90
            )

    capture(0)
    deadline = time.monotonic() + 37
    while (
        not pi.connected.wait(0.05)
        and not pi.stop_event.is_set()
        and time.monotonic() < deadline
    ):
        pass
    t0 = time.monotonic()
    n = 0
    rows = []
    done = False
    elapsed = 0.0
    try:
        if not pi.connected.is_set():
            logs = [
                json.loads(s)
                for s in (folder / "events.jsonl")
                .read_text(encoding="utf8")
                .splitlines()
            ]
            error = next(
                (e["message"] for e in reversed(logs) if e["event"] == "error"),
                "No session. Check network, account access and events.jsonl.",
            )
            raise RuntimeError(error)
        while not pi.stop_event.is_set() and (time.monotonic() - t0) < args.limit:
            if (folder / "STOP").exists():
                pi.stop()
                break
            if n % 5 == 0:
                capture(n + 1)
            if (
                correction
                and not changed
                and stage.action
                and d.time - stage.begin > 0.18
            ):
                pi.steer(correction)
                changed = True
            stage.tick()
            for _ in range(10):
                mj.mj_step(m, d)
                judge.step(d)
            n += 1
            rows.append(
                [n, time.monotonic() - t0, d.time, *d.qpos[-3:], int(d.ncon > 0)]
            )
            if n % 100 == 0:
                print("tick", n, pi.phase, stage.telemetry(), flush=True)
            if pi.actions > 0 and pi.phase == "STOPPED":
                break
            time.sleep(max(0, t0 + n * 0.02 - time.monotonic()))
        elapsed = time.monotonic() - t0
        done = judge.verdict(d)
    finally:
        pi.close()
    np.savetxt(
        folder / "ticks.csv", rows, delimiter=",", header="tick,wall,sim,x,y,z,contact"
    )
    result = {
        "goal": task,
        "provider": args.provider,
        "correction": correction,
        "changed": changed,
        "stopped_actions": stage.stop_count,
        "seed": args.seed,
        "elapsed": elapsed,
        "sim": d.time,
        "contacts": judge.edges,
        "passed": bool(done),
        "finished_by_model": any(
            pi.accepted.get(x["id"], (None,))[0] == "completed"
            for x in [
                json.loads(s)
                for s in (folder / "events.jsonl")
                .read_text(encoding="utf8")
                .splitlines()
            ]
            if x["event"] == "decision" and x["name"] == "done"
        ),
        "retracted": bool(d.qpos[-1] > -0.003),
        "moves": pi.actions,
    }
    (folder / "result.json").write_text(json.dumps(result, indent=2), encoding="utf8")
    print(folder, result)
    if not (result["passed"] and result["finished_by_model"]):
        raise SystemExit(1)


def cli(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument(
        "--use-codex-login",
        action="store_true",
        help="Use your existing Codex login for Skydive only",
    )
    ap.add_argument("--name", default="pad-" + uuid.uuid4().hex[:10])
    ap.add_argument("--order", default="red,blue")
    ap.add_argument("--seed", type=int, default=23)
    ap.add_argument("--preview")
    ap.add_argument("--provider", default="skydive", choices=["vision", "skydive"])
    ap.add_argument(
        "--record",
        action="store_true",
        help="also save camera pairs and decision panels",
    )
    ap.add_argument("--retarget", help="replace instruction mid-motion")
    ap.add_argument("--patch-threshold", type=float)
    ap.add_argument("--max-age", type=float)
    ap.add_argument("--inference-timeout", type=float)
    ap.add_argument("--action-timeout", type=float)
    ap.add_argument("--vision-timeout", type=float)
    ap.add_argument("--limit", type=float, default=85)
    main(ap.parse_args(argv))


if __name__ == "__main__":
    cli()
