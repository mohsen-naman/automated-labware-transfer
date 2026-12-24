"""Damped least-squares inverse kinematics for the UR5e pinch point (T002; orientation error fixed in T003)."""
import math

import mujoco
import numpy as np


def rot_error(cur, des):
    """World-frame rotation vector (axis x angle) taking frame `cur` to frame `des`.

    T003: replaces 0.5 * sum(cross(cur_k, des_k)), which vanishes for a 180-degree error
    and let the solver report convergence on a yaw-flipped frame.
    """
    qc, qd, v = np.zeros(4), np.zeros(4), np.zeros(3)
    mujoco.mju_mat2Quat(qc, np.ascontiguousarray(cur).flatten())
    mujoco.mju_mat2Quat(qd, np.ascontiguousarray(des).flatten())
    mujoco.mju_subQuat(v, qd, qc)          # rotation from cur to des, in cur's frame
    return cur @ v


class ArmIK:
    def __init__(self, model, site, joints):
        self.model = model
        self.data = mujoco.MjData(model)
        self.site = model.site(site).id
        ids = [model.joint(j).id for j in joints]
        self.qadr = np.array([model.jnt_qposadr[i] for i in ids])
        self.dadr = np.array([model.jnt_dofadr[i] for i in ids])
        self.lo = np.array([model.jnt_range[i][0] if model.jnt_limited[i] else -2 * math.pi for i in ids])
        self.hi = np.array([model.jnt_range[i][1] if model.jnt_limited[i] else 2 * math.pi for i in ids])

    @staticmethod
    def down_frame(yaw):
        """Pinch frame pointing straight down; the fingers close along (cos yaw, sin yaw, 0)."""
        z = np.array([0.0, 0.0, -1.0])
        y = np.array([math.cos(yaw), math.sin(yaw), 0.0])
        return np.column_stack([np.cross(y, z), y, z])

    def pose(self, q):
        self.data.qpos[self.qadr] = q
        mujoco.mj_kinematics(self.model, self.data)
        return self.data.site_xpos[self.site].copy(), self.data.site_xmat[self.site].reshape(3, 3).copy()

    def solve(self, pos, rot, seed, iters=300, damping=1e-2, tol_pos=1e-4, tol_rot=1e-3):
        q = np.clip(np.array(seed, float), self.lo, self.hi)
        jac_p = np.zeros((3, self.model.nv))
        jac_r = np.zeros((3, self.model.nv))
        for it in range(iters):
            cur_p, cur_r = self.pose(q)
            err_p = np.asarray(pos) - cur_p
            err_r = rot_error(cur_r, rot)
            if np.linalg.norm(err_p) < tol_pos and np.linalg.norm(err_r) < tol_rot:
                return q, {"ok": True, "iters": it, "pos_err": float(np.linalg.norm(err_p)),
                           "rot_err": float(np.linalg.norm(err_r))}
            mujoco.mj_comPos(self.model, self.data)
            mujoco.mj_jacSite(self.model, self.data, jac_p, jac_r, self.site)
            jac = np.vstack([jac_p[:, self.dadr], jac_r[:, self.dadr]])
            err = np.concatenate([err_p, err_r])
            dq = jac.T @ np.linalg.solve(jac @ jac.T + damping ** 2 * np.eye(6), err)
            scale = max(1.0, np.max(np.abs(dq)) / 0.2)
            q = np.clip(q + dq / scale, self.lo, self.hi)
        cur_p, cur_r = self.pose(q)
        err_r = rot_error(cur_r, rot)
        return q, {"ok": False, "iters": iters, "pos_err": float(np.linalg.norm(np.asarray(pos) - cur_p)),
                   "rot_err": float(np.linalg.norm(err_r))}

    def solve_best(self, pos, rot, home, prefer=None):
        """Try several shoulder-pan seeds; return the converged solution closest to `prefer` (or home)."""
        ref = np.array(prefer if prefer is not None else home, float)
        best = None
        for pan in np.linspace(-math.pi, math.pi, 8, endpoint=False):
            seed = np.array(home, float)
            seed[0] = pan
            q, info = self.solve(pos, rot, seed)
            if info["ok"]:
                cost = float(np.linalg.norm(q - ref))
                if best is None or cost < best[2]:
                    best = (q, info, cost)
        if best is None:
            q, info = self.solve(pos, rot, ref)
            return q, info
        return best[0], best[1]
