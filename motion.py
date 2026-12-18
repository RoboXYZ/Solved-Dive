# SPDX-License-Identifier: GPL-3.0-only
"""Orthogonal waypoint controller for RoboParty's pads. Public units: mm."""

import json
import sys
import numpy as np
import mujoco as mj
from examples.pads import world, Judge

HOME = np.array([0.0, 0.0, 126.0])


def validate(path):
    p = np.asarray(path, dtype=float)
    if p.ndim != 2 or p.shape[1] != 3 or not 1 <= len(p) <= 4096:
        raise ValueError("expected 1..4096 XYZ points")
    if (
        not np.isfinite(p).all()
        or (p < [-285, -228, 55]).any()
        or (p > [285, 228, 126]).any()
    ):
        raise ValueError("outside workspace")
    return p


class Motion:
    def __init__(self, d):
        self.d = d
        self.goal = self.pos.copy()
        self.busy = False

    @property
    def pos(self):
        return HOME + self.d.qpos[-3:] * 1000

    def start(self, path):
        self.path = np.vstack([self.goal, validate(path)])
        lengths = np.linalg.norm(np.diff(self.path, axis=0), axis=1)
        self.times = np.r_[0, np.cumsum(np.maximum(lengths / 320, 0.002))]
        self.begin = self.d.time
        self.busy = True

    def tick(self):
        if self.busy:
            t = self.d.time - self.begin
            self.goal = np.array([np.interp(t, self.times, c) for c in self.path.T])
            self.busy = t < self.times[-1] + 0.22
        self.d.qfrc_applied[-3:] = np.clip(
            (self.goal - self.pos) * 1.8 - self.d.qvel[-3:] * 11, -27, 27
        )


def replay(path):
    m = world(23)
    d = mj.MjData(m)
    judge = Judge(m, ["RED", "BLUE"])
    arm = Motion(d)
    arm.start(path)
    while arm.busy:
        arm.tick()
        mj.mj_step(m, d)
        judge.step(d)
    return dict(
        passed=bool(judge.verdict(d)),
        contacts=judge.edges,
        endpoint_mm=arm.pos.round(2).tolist(),
        seconds=round(d.time, 3),
    )


if __name__ == "__main__":
    with open(sys.argv[1]) as f:
        job = json.load(f)
    if job["seed"] != 23 or job["units"] != "mm":
        raise ValueError("use seed 23, mm")
    print(json.dumps(replay(job["points"]), indent=2))
