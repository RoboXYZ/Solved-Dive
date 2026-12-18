# SPDX-License-Identifier: GPL-3.0-only
import os, glob, io, base64
import mujoco
from wrist import aim_target
from scipy.spatial.transform import Rotation
import numpy as np
from PIL import Image
from libero.libero import get_libero_path
from libero.libero.envs import OffScreenRenderEnv


class Arm:
    def __init__(self):
        task = (
            getattr(self, "task_path", None)
            or glob.glob(
                get_libero_path("bddl_files") + "/libero_spatial/*from_table_center*"
            )[0]
        )
        self.env = OffScreenRenderEnv(
            bddl_file_name=task,
            use_camera_obs=False,
            hard_reset=False,
            ignore_done=True,
            render_gpu_device_id=int(os.environ["MUJOCO_EGL_DEVICE_ID"]),
        )
        self.reset()
        self.model_json = self.preview_model()

    def reset(self):
        self.env.seed(getattr(self, "scene_seed", 23))
        self.env.reset()
        self.grip = -1
        self.steps = 0
        self.trace = []
        self.yaw = 0
        for _ in range(12):
            self.step([0] * 3)
        m = self.env.sim.model._model
        # Both panels use world Y as horizontal. Side view is elevated 15 degrees.
        for name, angle in [("birdview", 90), ("frontview", 15)]:
            i = m.camera(name).id
            t = np.deg2rad(angle)
            normal = np.array([np.cos(t), 0.0, np.sin(t)])
            right = np.array([0.0, 1.0, 0.0])
            basis = np.stack([right, np.cross(normal, right), normal], axis=1)
            m.cam_pos[i] = np.array([-0.03, 0.1, 1.076]) + normal * 1.5
            mujoco.mju_mat2Quat(m.cam_quat[i], basis.flatten())
            m.cam_orthographic[i] = 1
            m.cam_fovy[i] = 0.50
        self.env.sim.forward()

    def step(self, xyz, rot=0):
        action = np.r_[xyz, 0, 0, rot, self.grip]
        # Interactive mode: hold torques for 5 x 2 ms during open-gripper transit.
        # Keep stock LIBERO for contacts, reset and closed-gripper motion.
        if (
            os.getenv("SKY_STRICT") != "1"
            and self.steps >= 12
            and self.grip < 0
            and self.pos[2] > 1.02
            and not rot
            and np.linalg.norm(xyz) > 0
        ):
            env = self.env.env
            env.timestep += 1
            count = round(env.control_timestep / env.model_timestep)
            for i in range(0, count, 5):
                env._pre_action(action, i == 0)
                mujoco.mj_step(
                    env.sim.model._model, env.sim.data._data, nstep=min(5, count - i)
                )
            env.cur_time += env.control_timestep
            env._update_observables(force=True)
            env._post_action(action)
            self.obs = env._get_observations()
        else:
            self.obs, _, _, _ = self.env.step(action)
        self.steps += 1
        self.pos = self.obs["robot0_eef_pos"].copy()
        self.trace.append(self.pos.tolist())

    def frame(self, name, width=720, depth=False):
        m = self.env.sim.model._model
        if name == "wide":
            i = m.camera("agentview").id
            old = (
                m.cam_pos[i].copy(),
                m.cam_quat[i].copy(),
                m.cam_fovy[i],
                m.cam_orthographic[i],
            )
            normal = np.array([0.6, 0.8, 0.0]) * 0.8660254037844386 + [0, 0, 0.5]
            right = np.array([-0.8, 0.6, 0.0])
            try:
                m.cam_pos[i] = np.array([-0.24, 0.04, 1.23]) + normal * 2
                mujoco.mju_mat2Quat(
                    m.cam_quat[i],
                    np.stack(
                        [right, np.cross(normal, right), normal], axis=1
                    ).flatten(),
                )
                m.cam_fovy[i] = 1.12
                m.cam_orthographic[i] = 1
                mujoco.mj_camlight(m, self.env.sim.data._data)
                rgb = self.env.sim.render(
                    width, width * 3 // 4, camera_name="agentview", depth=depth
                )
            finally:
                m.cam_pos[i], m.cam_quat[i], m.cam_fovy[i], m.cam_orthographic[i] = old
                mujoco.mj_camlight(m, self.env.sim.data._data)
        else:
            rgb = self.env.sim.render(
                width, width * 3 // 4, camera_name=name, depth=depth
            )
        if depth:
            rgb, raw = rgb
            ctx = self.env.sim._render_context_offscreen
            cam = ctx.scn.camera[0]
            assert cam.orthographic
            near, far = cam.frustum_near, cam.frustum_far
            distance = near + raw[::-1] * (far - near)
            return Image.fromarray(rgb[::-1]), (
                2.0 if name == "wide" else 1.5
            ) - distance
        return Image.fromarray(rgb[::-1])

    def live_pose(self):
        d = self.env.sim.data._data
        return np.c_[d.xmat[self.movers], d.xpos[self.movers]].round(6).tolist()

    def live_scene(self):
        import json, gzip

        m = self.env.sim.model._model
        self.movers = []
        hide = []
        meshes = []
        textures = []
        for i, body in enumerate(m.geom_bodyid):
            if m.geom_group[i] != 1:
                continue
            name = m.body(body).name
            robot = name.startswith(("robot0_link", "gripper0"))
            if not robot and m.body_dofnum[body] != 6:
                continue
            k = m.geom_dataid[i]
            if k < 0:
                continue
            hide.append(i)
            if body not in self.movers:
                self.movers.append(body)
            start = m.mesh_vertadr[k]
            vert = m.mesh_vert[start : start + m.mesh_vertnum[k]]
            rot = np.empty(9)
            mujoco.mju_quat2Mat(rot, m.geom_quat[i])
            vert = vert @ rot.reshape(3, 3).T + m.geom_pos[i]
            start = m.mesh_faceadr[k]
            faces = m.mesh_face[start : start + m.mesh_facenum[k]]
            pitch = (
                (0.0035 if "gripper" in name or "link7" in name else 0.009)
                if robot
                else 0.003
            )
            _, inv = np.unique(
                np.rint(vert / pitch).astype(int), axis=0, return_inverse=True
            )
            inv = inv.ravel()
            pos = np.stack(
                [np.bincount(inv, v) / np.bincount(inv) for v in vert.T], axis=1
            )
            f = inv[faces]
            valid = (f[:, 0] != f[:, 1]) & (f[:, 0] != f[:, 2]) & (f[:, 1] != f[:, 2])
            f = f[valid]
            if not len(f):
                continue
            mat = m.geom_matid[i]
            color = m.mat_rgba[mat, :3] if mat >= 0 else m.geom_rgba[i, :3]
            tex = -1
            uv = None
            if not robot:
                t = m.mat_texid[mat, 1]
                if t >= 0:
                    size = (
                        int(m.tex_width[t])
                        * int(m.tex_height[t])
                        * int(m.tex_nchannel[t])
                    )
                    raw = m.tex_data[m.tex_adr[t] : m.tex_adr[t] + size].reshape(
                        m.tex_height[t], m.tex_width[t], -1
                    )
                    image = Image.fromarray(raw[:, :, :3]).resize(
                        (384, 384), Image.Resampling.BILINEAR
                    )
                    b = io.BytesIO()
                    image.save(b, "WEBP", quality=86)
                    tex = len(textures)
                    textures.append(base64.b64encode(b.getvalue()).decode())
                    tc = m.mesh_facetexcoord[start : start + m.mesh_facenum[k]][valid]
                    raw_uv = m.mesh_texcoord[m.mesh_texcoordadr[k] + tc.ravel()]
                    # Keep UV seams separate even if two vertices share a position.
                    ids = f.ravel()
                    uv = np.zeros((len(pos), 2))
                    uv[ids] = raw_uv
                    seam = np.linalg.norm(raw_uv - uv[ids], axis=1) > 0.055
                    if seam.any():
                        indices = ids.copy()
                        indices[seam] = len(pos) + np.arange(seam.sum())
                        pos = np.vstack((pos, pos[ids[seam]]))
                        uv = np.vstack((uv, raw_uv[seam]))
                        f = indices.reshape(-1, 3)

            def packed(values, factor=1):
                return base64.b64encode(
                    np.rint(values * factor).astype("<i2").tobytes()
                ).decode()

            meshes.append(
                [
                    self.movers.index(body),
                    color.round(3).tolist(),
                    tex,
                    packed(pos, 20000),
                    packed(f),
                    None if uv is None else packed(uv, 10000),
                ]
            )
        alpha = m.geom_rgba[hide, 3].copy()
        try:
            m.geom_rgba[hide, 3] = 0
            backgrounds = []
            for name in ("birdview", "frontview", "wide"):
                im, z = self.frame(name, 960 if name != "wide" else 640, True)
                b = io.BytesIO()
                im.save(b, "WEBP", quality=90)
                backgrounds.append(base64.b64encode(b.getvalue()).decode())
        finally:
            m.geom_rgba[hide, 3] = alpha
        return gzip.compress(
            json.dumps(
                dict(meshes=meshes, textures=textures, backgrounds=backgrounds),
                separators=(",", ":"),
            ).encode(),
            compresslevel=5,
        )

    def preview_model(self):
        # Express each visual mesh in the same reference pose as its joint axes.
        import json

        m = self.env.sim.model._model
        d = self.env.sim.data._data
        parts = []
        for i, body in enumerate(m.geom_bodyid):
            name = m.body(body).name
            if not name.startswith(("robot0_link", "gripper0")) or m.geom_group[i] != 1:
                continue
            k = m.geom_dataid[i]
            if k < 0:
                continue
            joint = int(name[-1]) if name.startswith("robot0_link") else 7
            if "finger" in name:
                joint = 8 if "left" in name else 9
            start = m.mesh_vertadr[k]
            vert = (
                m.mesh_vert[start : start + m.mesh_vertnum[k]]
                @ d.geom_xmat[i].reshape(3, 3).T
                + d.geom_xpos[i]
            )
            start = m.mesh_faceadr[k]
            faces = m.mesh_face[start : start + m.mesh_facenum[k]]
            cells = np.rint(vert / (0.004 if joint >= 7 else 0.012)).astype(int)
            _, index = np.unique(cells, axis=0, return_inverse=True)
            index = index.ravel()
            pos = np.stack(
                [np.bincount(index, v) / np.bincount(index) for v in vert.T], axis=1
            )
            f = index[faces]
            f = f[(f[:, 0] != f[:, 1]) & (f[:, 0] != f[:, 2]) & (f[:, 1] != f[:, 2])]
            if len(f):
                parts.append([joint, pos.round(5).ravel().tolist(), f.ravel().tolist()])
        return json.dumps(
            dict(
                parts=parts,
                q=d.qpos[:9].tolist(),
                axes=d.xaxis[:9].tolist(),
                anchors=d.xanchor[:7].tolist(),
                limits=m.jnt_range[:7].tolist(),
                pos=self.pos.tolist(),
                basis=self.orientation().as_matrix().tolist(),
            ),
            separators=(",", ":"),
        ).encode()

    def move(self, points, callback=lambda: None):
        p = np.asarray(points, float)
        if (
            p.ndim != 2
            or p.shape[1] != 3
            or not 1 <= len(p) <= 128
            or not np.isfinite(p).all()
        ):
            raise ValueError("Invalid path")
        if (p < [-0.36, -0.2, 0.875]).any() or (p > [0.36, 0.40, 1.32]).any():
            raise ValueError("Outside workspace")
        if np.linalg.norm(np.diff(np.vstack([self.pos, p]), axis=0), axis=1).sum() > 2:
            raise ValueError("Path too long")
        self.path_index = 0
        start = 0
        if self.obs["robot0_joint_pos"][3] > -0.43:
            initial = self.pos.copy()
            self.bend_elbow(callback)
            # A drawn line starts at the old pose. Rejoin its nearby prefix only,
            # without driving back into the straight-arm configuration.
            if len(p) > 1 and np.linalg.norm(initial - p[0]) < 0.012:
                arc = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))]
                nearby = p[arc < 0.065]
                start = int(np.argmin(np.linalg.norm(nearby - self.pos, axis=1)))
        for j, goal in enumerate(p[start:], start):
            self.path_index = j
            tol = 0.003 if j == len(p) - 1 else 0.009
            for _ in range(75):
                delta = goal - self.pos
                if np.linalg.norm(delta) < tol:
                    break
                if self.obs["robot0_joint_pos"][3] > -0.365:
                    raise ValueError("Arm extension limit")
                callback()
                if (
                    self.grip < 0
                    and min(self.pos[2], goal[2]) > 1.02
                    and np.linalg.norm(delta) > 0.04
                ):
                    self.step(np.clip(delta * 21, -0.82, 0.82))
                else:
                    self.step(np.clip(delta * 17, -0.42, 0.42))
            else:
                raise ValueError("Target blocked or unreachable")
        for _ in range(4):
            callback()
            self.step(np.clip((p[-1] - self.pos) * 17, -0.25, 0.25))

    def orientation(self):
        site = self.env.env.robots[0].eef_site_id
        return Rotation.from_matrix(
            self.env.sim.data.site_xmat[site].reshape(3, 3).copy()
        )

    def rotate(self, spec, callback):
        if (
            not isinstance(spec, dict)
            or spec.get("frame") not in ("world", "tool")
            or spec.get("axis") not in ("x", "y", "z")
            or type(spec.get("deg")) not in (int, float)
            or not 0.1 <= abs(spec["deg"]) <= 90
        ):
            raise ValueError("Invalid rotation")
        axis = np.eye(3)["xyz".index(spec["axis"])]
        delta = Rotation.from_rotvec(np.deg2rad(spec["deg"]) * axis)
        current = self.orientation()
        target = delta * current if spec["frame"] == "world" else current * delta
        amount = abs(spec["deg"])
        if amount > 15:
            return self.pivot_to(target, self.pos.copy(), callback)
        self.turn_to(
            target,
            callback,
            tolerance=min(0.003, max(0.00155, amount * 0.0018))
            if amount >= 0.5
            else 0.00045,
            fine=amount < 0.5,
        )

    def aim(self, spec, callback):
        self.turn_to(aim_target(self.orientation(), self.pos, spec), callback)

    def gripper_contact(self):
        m = self.env.sim.model._model
        for contact in self.env.sim.data._data.contact:
            names = [m.body(m.geom_bodyid[g]).name for g in contact.geom]
            if any(n.startswith("gripper") for n in names) and any(
                not n.startswith(("gripper", "robot")) for n in names
            ):
                return True
        return False

    def anchor(self, point, callback):
        self.move([point], callback)
        goal = np.asarray(point, float)
        # Let residual motion decay before choosing the fixed pivot.
        for i in range(40):
            callback()
            d = goal - self.pos
            if (
                i >= 6
                and np.linalg.norm(d) < 0.001
                and np.linalg.norm(self.trace[-2] - self.pos) < 0.00025
            ):
                return
            self.obs, _, _, _ = self.env.step(
                np.r_[np.clip(14 * d, -0.15, 0.15), 0, 0, 0, self.grip]
            )
            self.steps += 1
            self.pos = self.obs["robot0_eef_pos"].copy()
            self.trace.append(self.pos.tolist())
        raise ValueError("Target blocked or unreachable")

    def pivot(self, spec, callback):
        if (
            not isinstance(spec, dict)
            or "origin" not in spec
            or spec.get("axis", "z") != "z"
        ):
            raise ValueError("Invalid aim")
        target = aim_target(self.orientation(), self.pos, spec, roll_limit=180)
        anchor = np.asarray(spec["origin"], float)
        if np.linalg.norm(anchor - self.pos) > 0.003:
            raise ValueError("Anchor changed")
        # A signed intermediate target disambiguates opposite half-turns.
        roll = float(spec.get("roll", 0))
        if abs(roll) > 90:
            half = aim_target(self.orientation(), self.pos, dict(spec, roll=roll / 2))
            self.pivot_to(half, anchor, callback)
        self.pivot_to(target, anchor, callback)

    def pivot_to(self, target, anchor, callback):
        ctrl = self.env.env.robots[0].controller
        scale = np.asarray(ctrl.output_max[3:6])
        # Track measured progress, not the requested OSC increment. Large
        # deflections can take several ticks per degree under load.
        initial = (target * self.orientation().inv()).magnitude()
        best = float("inf")
        improved = 0
        reason = "Rotation timed out"
        for i in range(120 + int(420 * initial)):
            err = (target * self.orientation().inv()).as_rotvec()
            angle = np.linalg.norm(err)
            offset = anchor - self.pos
            dist = np.linalg.norm(offset)
            if angle < 0.0025 and dist < 0.0009:
                return
            if dist > 0.003 or (dist > 0.002 and self.gripper_contact()):
                reason = "Anchor changed"
                break
            score = max(angle / 0.0025, dist / 0.0009)
            if best - score > 0.12:
                best, improved = score, i
            elif i - improved >= 50:
                reason = "Rotation stalled"
                break
            callback()
            # Reduce the step as the anchor drifts or the target approaches.
            limit = 0.042 * max(0.12, 1 - dist / 0.003)
            rot = err * min(1.0, limit / max(angle, 1e-9))
            cmd = np.r_[
                np.clip(25 * offset, -0.12, 0.12),
                np.clip(rot / scale, -0.15, 0.15),
                self.grip,
            ]
            self.obs, _, _, _ = self.env.step(cmd)
            self.steps += 1
            self.pos = self.obs["robot0_eef_pos"].copy()
            self.trace.append(self.pos.tolist())
        ctrl.goal_ori = self.orientation().as_matrix()
        raise ValueError(reason)

    def place_aim(self, spec, callback):
        if (
            not isinstance(spec, dict)
            or "origin" not in spec
            or spec.get("axis", "z") != "z"
        ):
            raise ValueError("Invalid aim")
        target = aim_target(self.orientation(), self.pos, spec)
        goal = np.asarray(spec["origin"], float)
        if (goal < [-0.36, -0.2, 0.875]).any() or (goal > [0.36, 0.40, 1.32]).any():
            raise ValueError("Outside workspace")
        if self.obs["robot0_joint_pos"][3] > -0.43:
            self.bend_elbow(callback)
        initial = self.orientation()
        start = self.pos.copy()
        delta = goal - start
        rotation = (target * initial.inv()).as_rotvec()
        count = int(
            np.ceil(
                max(6, np.linalg.norm(delta) / 0.011, np.linalg.norm(rotation) / 0.055)
            )
        )
        ctrl = self.env.env.robots[0].controller
        scale = np.asarray(ctrl.output_max[3:6])
        phase = 1
        for i in range(1, 4 * count + 90):
            callback()
            t = phase / count
            t = t * t * (3 - 2 * t)
            d = start + t * delta - self.pos
            err = (
                Rotation.from_rotvec(t * rotation) * initial * self.orientation().inv()
            ).as_rotvec()
            if phase == count and np.linalg.norm(err) < 0.003:
                # Avoid pushing against an object inside the waypoint tolerance.
                if np.linalg.norm(d) < 0.0015 or (
                    np.linalg.norm(d) < 0.003 and self.gripper_contact()
                ):
                    return
            if self.obs["robot0_joint_pos"][3] > -0.365:
                raise ValueError("Arm extension limit")
            if np.linalg.norm(d) > 0.085 or np.linalg.norm(err) > 0.42:
                break
            if np.linalg.norm(d) < 0.016 and np.linalg.norm(err) < 0.09:
                phase = min(phase + 1, count)
            command = np.r_[
                np.clip(17 * d, -0.42, 0.42),
                np.clip(err / scale, -0.18, 0.18),
                self.grip,
            ]
            self.obs, _, _, _ = self.env.step(command)
            self.steps += 1
            self.pos = self.obs["robot0_eef_pos"].copy()
            self.trace.append(self.pos.tolist())
        ctrl.goal_ori = self.orientation().as_matrix()
        raise ValueError("Target blocked or unreachable")

    def turn_to(self, target, callback, tolerance=0.003, fine=False):
        center = self.pos.copy()
        ctrl = self.env.env.robots[0].controller
        scale = np.asarray(ctrl.output_max[3:6])
        correction = np.zeros(3)
        for i in range(32 if fine else 75):
            callback()
            err = (target * self.orientation().inv()).as_rotvec()
            d = center - self.pos
            if (
                i >= 6
                and np.linalg.norm(err) < tolerance
                and np.linalg.norm(d) < 0.0018
            ):
                return
            if np.linalg.norm(d) > 0.016:
                break
            if fine:
                correction = np.clip(correction + 0.13 * err, -0.0025, 0.0025)
            command = np.r_[
                np.clip(17 * d, -0.22, 0.22),
                np.clip((err + correction) / scale, -0.18, 0.18),
                self.grip,
            ]
            self.obs, _, _, _ = self.env.step(command)
            self.steps += 1
            self.pos = self.obs["robot0_eef_pos"].copy()
            self.trace.append(self.pos.tolist())
        err = (target * self.orientation().inv()).magnitude()
        if err > 2 * tolerance or np.linalg.norm(center - self.pos) > 0.003:
            ctrl.goal_ori = self.orientation().as_matrix()
            raise ValueError("Rotation blocked")

    def action(self, cmd, path=None, callback=lambda: None):
        self.path_index = 0
        if cmd == "move":
            self.move(path, callback)
        elif cmd == "anchor":
            self.anchor(path, callback)
        elif cmd == "pivot":
            self.pivot(path, callback)
        elif cmd == "place_aim":
            self.place_aim(path, callback)
        elif cmd == "aim":
            self.aim(path, callback)
        elif cmd == "rotate":
            self.rotate(path, callback)
        elif cmd == "reset":
            self.reset()
        elif cmd in ("open", "close", "left", "right"):
            if cmd in ("open", "close"):
                self.grip = 1 if cmd == "close" else -1
            for i in range(15):
                callback()
                self.step(
                    [0] * 3,
                    (0.13 if cmd == "left" else -0.13)
                    if i < 5 and cmd in ("left", "right")
                    else 0,
                )
        else:
            raise ValueError("unknown action")

    def state(self):
        return dict(
            contact=self.gripper_contact(),
            q=self.env.sim.data._data.qpos[:9].tolist(),
            basis=self.orientation().as_matrix().tolist(),
            index=getattr(self, "path_index", 0),
            elbow=bool(self.obs["robot0_joint_pos"][3] > -0.43),
            pos=self.pos.tolist(),
            steps=self.steps,
            grip=self.grip,
            success=bool(self.env.check_success()),
            trace=self.trace[-300:],
        )

    def bend_elbow(self, callback):
        # Simulated Panda only. Avoid OSC at full extension. Keep tool orientation
        # approximately fixed by sharing flexion between shoulder and wrist.
        ctrl = self.env.env.robots[0].controller
        q = self.obs["robot0_joint_pos"].copy()
        delta = -0.91 - q[3]
        end = q.copy()
        end[1] += delta * 0.54
        end[3] += delta
        end[5] -= delta * 0.46
        previous = ctrl.run_controller

        def joint_control():
            ctrl.update()
            ctrl.new_update = True
            return (
                ctrl.mass_matrix @ (320 * (goal - ctrl.joint_pos) - 36 * ctrl.joint_vel)
                + ctrl.torque_compensation
            )

        try:
            ctrl.run_controller = joint_control
            for i in range(19):
                callback()
                t = min(1.0, (i + 1) / 13)
                goal = q + (end - q) * (t * t * (3 - 2 * t))
                self.step([0.0, 0.0, 0.0])
        finally:
            ctrl.run_controller = previous
        if self.obs["robot0_joint_pos"][3] > -0.52:
            raise ValueError("Elbow recovery blocked")
