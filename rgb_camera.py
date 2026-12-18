# SPDX-License-Identifier: GPL-3.0-only
"""Off-process RGB camera. All scene state stays inside the simulation host."""

import multiprocessing as mp
import queue
import threading
import time


def render_frames(rx, tx, model, groups):
    import mujoco
    import numpy as np
    import io
    from PIL import Image
    from concurrent.futures import ThreadPoolExecutor

    model.vis.global_.offwidth = max(800, model.vis.global_.offwidth)
    model.vis.global_.offheight = max(600, model.vis.global_.offheight)
    data = mujoco.MjData(model)
    opts = mujoco.MjvOption()
    opts.geomgroup[:] = groups
    views = ("birdview", "frontview", "agentview")

    def encode(rgb):
        out = io.BytesIO()
        Image.fromarray(rgb).save(out, "WEBP", quality=89, method=0)
        return out.getvalue()

    with mujoco.Renderer(model, 600, 800) as camera, ThreadPoolExecutor(3) as pool:
        while True:
            try:
                msg = rx.get(timeout=2)
            except queue.Empty:
                if not mp.parent_process().is_alive():
                    return
                continue
            if msg is None:
                break
            stamp, q, mocap, quat = msg
            # Camera-only kinematics on a private copy, never fed into control.
            data.qpos[:] = q
            data.mocap_pos[:] = mocap
            data.mocap_quat[:] = quat
            mujoco.mj_fwdPosition(model, data)
            frames = []
            for name in views:
                camera.update_scene(data, camera=name, scene_option=opts)
                arr = camera.render()
                if name == "agentview":
                    arr = np.ascontiguousarray(arr[::2, ::2])
                frames.append(pool.submit(encode, arr))
            tx.put((stamp, [f.result() for f in frames]))


class CameraStream:
    def __init__(self, sim, publish):
        ctx = mp.get_context("spawn")
        self.rx = ctx.Queue(1)
        self.tx = ctx.Queue(2)
        self.sim = sim
        self.publish = publish
        self.pending = {}
        self.child = ctx.Process(
            target=render_frames,
            args=(
                self.rx,
                self.tx,
                sim.model._model,
                sim._render_context_offscreen.vopt.geomgroup.copy(),
            ),
            daemon=True,
        )
        self.child.start()
        threading.Thread(target=self.read, daemon=True).start()

    def read(self):
        while True:
            frame = self.tx.get()
            if frame is None:
                return
            stamp, images = frame
            details, note, moving, event = self.pending.pop(stamp)
            self.publish(stamp, details, note, moving, images)
            if event:
                event.set()

    def submit(self, details, note, moving):
        if not self.child.is_alive():
            raise RuntimeError("RGB renderer exited")
        if moving and self.rx.full():
            return False
        d = self.sim.data._data
        stamp = time.time_ns() // 1000
        event = None if moving else threading.Event()
        self.pending[stamp] = (details, note, moving, event)
        self.rx.put(
            (stamp, d.qpos.copy(), d.mocap_pos.copy(), d.mocap_quat.copy()), timeout=5
        )
        if event and not event.wait(25):
            raise RuntimeError("RGB renderer timeout")
        return True

    def close(self):
        if self.child.is_alive():
            self.rx.put(None, timeout=2)
            self.child.join(3)
        self.tx.put(None)
