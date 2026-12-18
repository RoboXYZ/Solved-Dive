# SPDX-License-Identifier: GPL-3.0-only
"""RGB-only LIBERO observation and camera configuration."""
from pathlib import Path

import mujoco
import numpy as np
from libero.libero import get_libero_path

from .arm import Arm
from .tasks import TASKS


class CameraArm(Arm):
    def __init__(self, task, seed):
        self.scene_seed = seed
        if task:
            self.task_path = str(Path(get_libero_path("bddl_files")) / "libero_goal" / (TASKS[task][0] + ".bddl"))
        super().__init__()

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
