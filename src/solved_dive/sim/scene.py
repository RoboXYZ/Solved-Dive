# SPDX-License-Identifier: GPL-3.0-only
"""MuJoCo scene and robot geometry for depth rendering and Ghost previews."""
import base64
import io

import mujoco
import numpy as np
from PIL import Image


class Scene:
    def __init__(self, sim):
        self.sim = sim

    def frame(self, name, width=720, depth=False):
        m = self.sim.model._model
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
                mujoco.mj_camlight(m, self.sim.data._data)
                rgb = self.sim.render(
                    width, width * 3 // 4, camera_name="agentview", depth=depth
                )
            finally:
                m.cam_pos[i], m.cam_quat[i], m.cam_fovy[i], m.cam_orthographic[i] = old
                mujoco.mj_camlight(m, self.sim.data._data)
        else:
            rgb = self.sim.render(
                width, width * 3 // 4, camera_name=name, depth=depth
            )
        if depth:
            rgb, raw = rgb
            ctx = self.sim._render_context_offscreen
            cam = ctx.scn.camera[0]
            assert cam.orthographic
            near, far = cam.frustum_near, cam.frustum_far
            distance = near + raw[::-1] * (far - near)
            return Image.fromarray(rgb[::-1]), (
                2.0 if name == "wide" else 1.5
            ) - distance
        return Image.fromarray(rgb[::-1])

    def live_pose(self):
        d = self.sim.data._data
        return np.c_[d.xmat[self.movers], d.xpos[self.movers]].round(6).tolist()

    def live_scene(self):
        import json, gzip

        m = self.sim.model._model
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

    def preview_model(self, position, basis):
        # Express each visual mesh in the same reference pose as its joint axes.
        import json

        m = self.sim.model._model
        d = self.sim.data._data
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
                pos=position.tolist(),
                basis=basis.tolist(),
            ),
            separators=(",", ":"),
        ).encode()
