"""Fixed-base two-arm MuJoCo backend. All state and commands stay in-process."""
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from control import SIDES

MODEL = Path(__file__).parent / "sim" / "artixon.xml"


class ArmSimulation:
    def __init__(self, viewer=False):
        self.model = mj.MjModel.from_xml_path(str(MODEL))
        self.data = mj.MjData(self.model)
        self.arm_ids = {s: np.array([self.model.joint(f"{s}_arm_joint{i}").id
                                     for i in range(1, 7)]) for s in SIDES}
        mj.mj_resetDataKeyframe(self.model, self.data, 0)
        mj.mj_forward(self.model, self.data)
        self.viewer = None
        if viewer:
            from mujoco.viewer import launch_passive
            self.viewer = launch_passive(self.model, self.data)
            self.viewer.cam.lookat[:] = self.model.stat.center
            self.viewer.cam.distance = 1.7
            self.viewer.cam.azimuth = 125
            self.viewer.cam.elevation = -23

    def measured(self):
        states = {}
        for side in SIDES:
            site = self.data.site(side + "_tcp")
            q = Rotation.from_matrix(site.xmat.reshape(3, 3)).as_quat()
            states[side] = np.r_[site.xpos, q].tolist()
        return states

    def joints(self):
        return {self.model.joint(i).name: float(self.data.qpos[self.model.jnt_qposadr[i]])
                for i in range(self.model.njnt)}

    async def send(self, targets):
        for side, target in targets.items():
            site = self.data.site(side + "_tcp")
            current = Rotation.from_matrix(site.xmat.reshape(3, 3))
            angle = (Rotation.from_quat(target[3:]) * current.inv()).as_rotvec()
            error = np.r_[target[:3] - site.xpos, angle]
            jac = np.zeros((6, self.model.nv))
            mj.mj_jacSite(self.model, self.data, jac[:3], jac[3:], site.id)
            ids = self.arm_ids[side]
            j = jac[:, self.model.jnt_dofadr[ids]]
            delta = j.T @ np.linalg.solve(j @ j.T + .001 * np.eye(6), error)
            q = self.data.qpos[self.model.jnt_qposadr[ids]]
            goals = np.clip(q + np.clip(delta, -.12, .12), *self.model.jnt_range[ids].T)
            for joint, goal in zip(ids, goals):
                self.data.actuator(self.model.joint(joint).name).ctrl[0] = goal

    async def grip(self, side, closed):
        for finger in ("left", "right"):
            act = self.model.actuator(f"{side}_{finger}_finger")
            self.data.ctrl[act.id] = 0. if closed else max(act.ctrlrange, key=abs)

    def step(self):
        mj.mj_step(self.model, self.data, nstep=round(.05 / self.model.opt.timestep))
        mj.mj_forward(self.model, self.data)
        if self.viewer and self.viewer.is_running():
            self.viewer.sync()

    def close(self):
        if self.viewer:
            self.viewer.close()
