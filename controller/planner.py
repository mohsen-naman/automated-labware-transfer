"""Posture-constrained, collision-checked motion planning for the UR5e (T003).

The planner sees only what a real controller would know:
  * the nominal cell layout (racks and tubes at their configured slots, i.e. model.qpos0), and
  * the robot's own joint positions (arm and gripper proprioception).
It never reads the live simulator state of tubes or racks; that stays with the scorer.
The belief starts at the nominal layout (model.qpos0) and is updated by the task controller
from its own log: a tube it placed is believed to sit at the nominal seat of that slot (T004).
A carried tube is attached to the pinch frame from grasp to release and collision-checked
against the world with no margin (it must pass 1.5 mm clearances in the rack holes).

Collision checks run on a private copy of the model in which every robot geom has a
contact margin of `margin` metres, so a configuration counts as colliding when any robot
geom comes within `margin` of a non-robot geom (rack, table, tube), except bodies passed
in `ignore` (the target tube during the grasp approach and while it is carried).

Arm posture family (elbow up, wrist down), chosen from the T003 exploration of IK
solution families over the six racks:
  shoulder_lift in [-pi, 0], elbow in [FAMILY_ELBOW_MIN, pi - FAMILY_ELBOW_MIN],
  wrist_2 within FAMILY_WRIST2_TOL of -pi/2 (after wrapping to (-pi, pi]),
  and the elbow at least ELBOW_ABOVE_LINE above the shoulder-to-wrist line (geometric elbow-up test; the
  joint bounds alone admitted a reach-back posture over r50_src whose upper arm entered the rack).
"""
import copy
import math

import mujoco
import numpy as np

from ik import ArmIK

ROBOT_ROOTS = ("base", "shoulder_link", "upper_arm_link", "forearm_link",
               "wrist_1_link", "wrist_2_link", "wrist_3_link")
FAMILY_ELBOW_MIN = 0.15
FAMILY_WRIST2_TOL = 0.5
ELBOW_ABOVE_LINE = 0.05   # m
MAX_JOINT_STEP = 0.05     # rad between consecutive checked configurations


def wrap(a):
    return (np.asarray(a, float) + math.pi) % (2 * math.pi) - math.pi


def robot_bodies(model):
    return {b for b in range(model.nbody)
            if model.body(b).name.startswith("gripper/") or model.body(b).name in ROBOT_ROOTS}


class PlanError(RuntimeError):
    pass


class Planner:
    def __init__(self, model, site, joints, margin=0.002):
        self.model = model
        self.ik = ArmIK(model, site, joints)
        self.robot = robot_bodies(model)
        self.margin = margin
        self.pm = copy.deepcopy(model)
        for g in range(self.pm.ngeom):
            if self.pm.geom_bodyid[g] in self.robot:
                self.pm.geom_margin[g] = margin
        self.pd = mujoco.MjData(self.pm)
        self.world = self.pm.qpos0.copy()   # the controller's belief of the free bodies (nominal slots)
        self.attached = None                # (tube body, position and rotation relative to the pinch frame)
        self.site = self.ik.site
        self.shoulder = model.body("upper_arm_link").id  # body origins sit on the joint axes
        self.elbow = model.body("forearm_link").id
        self.wrist1 = model.body("wrist_1_link").id
        self.grip_qadr = np.array([model.jnt_qposadr[j] for j in range(model.njnt)
                                   if model.jnt_bodyid[j] in self.robot
                                   and model.jnt_qposadr[j] not in set(self.ik.qadr)])

    # --- posture and collision -------------------------------------------------
    # --- the controller's world belief -------------------------------------------
    def _free_adr(self, body):
        return self.pm.jnt_qposadr[self.pm.body_jntadr[body]]

    def set_body_pos(self, body, pos):
        """Record that a free body (a tube) now sits upright at `pos` (from the task log, not the simulator)."""
        a = self._free_adr(body)
        self.world[a:a + 3] = pos
        self.world[a + 3:a + 7] = (1, 0, 0, 0)

    def shift_rack(self, rack_body, tube_bodies, dxy):
        """Record a measured rack offset (T007 command correction): move the rack and the tubes the
        controller believes are in it, in the planner's own model only."""
        self.pm.body_pos[rack_body, :2] += dxy
        for b in tube_bodies:
            a = self._free_adr(b)
            self.world[a:a + 2] += dxy

    def move_rack(self, rack_body, tube_bodies, old_centre, old_yaw, new_centre, new_yaw):
        """T022 (V2): record a re-localised rack: the rack and the tubes the controller believes are in it move by
        the same rigid transform, in the planner's own model only (from the camera, never the simulator)."""
        dyaw = new_yaw - old_yaw
        c, s = math.cos(dyaw), math.sin(dyaw)
        R = np.array([[c, -s], [s, c]])
        self.pm.body_pos[rack_body, :2] = new_centre
        q = np.zeros(4)
        mujoco.mju_axisAngle2Quat(q, np.array([0.0, 0.0, 1.0]), new_yaw)
        self.pm.body_quat[rack_body] = q
        qz = np.zeros(4)
        mujoco.mju_axisAngle2Quat(qz, np.array([0.0, 0.0, 1.0]), dyaw)
        for b in tube_bodies:
            a = self._free_adr(b)
            self.world[a:a + 2] = np.asarray(new_centre) + R @ (self.world[a:a + 2] - np.asarray(old_centre))
            out = np.zeros(4)
            mujoco.mju_mulQuat(out, qz, self.world[a + 3:a + 7].copy())
            self.world[a + 3:a + 7] = out

    def body_pos(self, body):
        a = self._free_adr(body)
        return self.world[a:a + 3].copy()

    def attach(self, body, q_grasp):
        """Carry `body` from now on, held as the belief says it is at arm configuration q_grasp."""
        d = self._place(q_grasp)
        p, r = d.site_xpos[self.site].copy(), d.site_xmat[self.site].reshape(3, 3).copy()
        a = self._free_adr(body)
        quat = self.world[a + 3:a + 7]
        rb = np.zeros(9)
        mujoco.mju_quat2Mat(rb, quat)
        self.attached = (body, r.T @ (self.world[a:a + 3] - p), r.T @ rb.reshape(3, 3))

    def detach(self, seat_pos):
        """Release the carried body; the task log records it as seated upright at `seat_pos`."""
        body = self.attached[0]
        self.attached = None
        self.set_body_pos(body, seat_pos)

    def _place(self, q, grip_q=None):
        d = self.pd
        d.qpos[:] = self.world
        d.qpos[self.ik.qadr] = q
        if grip_q is not None:
            d.qpos[self.grip_qadr] = grip_q
        mujoco.mj_kinematics(self.pm, d)
        if self.attached is not None:
            body, off, rel = self.attached
            p, r = d.site_xpos[self.site], d.site_xmat[self.site].reshape(3, 3)
            a = self._free_adr(body)
            d.qpos[a:a + 3] = p + r @ off
            quat = np.zeros(4)
            mujoco.mju_mat2Quat(quat, np.ascontiguousarray(r @ rel).flatten())
            d.qpos[a + 3:a + 7] = quat
            mujoco.mj_kinematics(self.pm, d)
        return d

    def in_family(self, q):
        """Joint bounds plus the geometric elbow-up test."""
        q = np.asarray(q, float)
        if not (-math.pi <= q[1] <= 0.0
                and FAMILY_ELBOW_MIN <= q[2] <= math.pi - FAMILY_ELBOW_MIN
                and abs(wrap(q[4]) + math.pi / 2) <= FAMILY_WRIST2_TOL):
            return False
        return self.elbow_lift(q) >= ELBOW_ABOVE_LINE

    def elbow_lift(self, q):
        """Height of the elbow above the shoulder-to-wrist line, measured perpendicular to that line."""
        d = self._place(q)
        s, e, w = d.xpos[self.shoulder], d.xpos[self.elbow], d.xpos[self.wrist1]
        axis = (w - s) / np.linalg.norm(w - s)
        perp = (e - s) - np.dot(e - s, axis) * axis
        return float(perp[2])

    def collisions(self, q, grip_q=None, ignore=()):
        """Robot-to-world contacts (within margin) at arm configuration q, in the nominal world."""
        d = self._place(q, grip_q)
        mujoco.mj_collision(self.pm, d)
        ignore = set(ignore)
        carried = {self.attached[0]} if self.attached is not None else set()
        held = self.robot | carried
        out = []
        for c in d.contact[:d.ncon]:
            b1, b2 = self.pm.geom_bodyid[c.geom1], self.pm.geom_bodyid[c.geom2]
            if (b1 in held) == (b2 in held):
                continue                          # robot-robot, robot-carried tube, or world-world
            mine, other = (b1, b2) if b1 in held else (b2, b1)
            if other in ignore:
                continue
            if mine in carried and c.dist > 0:
                continue                          # the carried tube gets no margin: only penetration counts
            out.append((self.pm.body(b1).name, self.pm.body(b2).name, round(float(c.dist) * 1000, 2)))
        return out

    def clear(self, q, grip_q=None, ignore=()):
        return self.in_family(q) and not self.collisions(q, grip_q, ignore)

    # --- inverse kinematics ----------------------------------------------------
    def solve(self, pos, rot, prefer, grip_q=None, ignore=()):
        """All seeds; keep converged, in-family, collision-free solutions; return the one nearest `prefer`."""
        prefer = np.asarray(prefer, float)
        best, rejected = None, {"not_converged": 0, "out_of_family": 0, "collision": 0}
        seeds = []
        for pan in np.linspace(-math.pi, math.pi, 12, endpoint=False):
            for lift, elbow in ((-1.5, 1.6), (-1.0, 2.0), (-2.0, 1.2)):
                seeds.append(np.array([pan, lift, elbow, -1.6, -math.pi / 2, prefer[5]]))
        for seed in [prefer] + seeds:
            q, info = self.ik.solve(pos, rot, seed)
            if not info["ok"]:
                rejected["not_converged"] += 1
                continue
            q = self._nearest_rep(q, prefer)
            if not self.in_family(q):
                rejected["out_of_family"] += 1
                continue
            if self.collisions(q, grip_q, ignore):
                rejected["collision"] += 1
                continue
            cost = float(np.linalg.norm(q - prefer))
            if best is None or cost < best[1]:
                best = (q, cost, info)
        if best is None:
            raise PlanError(f"no clear in-family IK solution at {np.round(pos, 4).tolist()}: {rejected}")
        return best[0], best[2]

    def _nearest_rep(self, q, prefer):
        """Shift revolute joints with +/-2pi ranges by whole turns toward `prefer`, within limits."""
        q = np.array(q, float)
        for k in (0, 3, 4, 5):
            shifted = prefer[k] + wrap(q[k] - prefer[k])
            if self.ik.lo[k] <= shifted <= self.ik.hi[k]:
                q[k] = shifted
        return q

    # --- paths -------------------------------------------------------------------
    def joint_path(self, q0, q1, grip_q=None, ignore=()):
        """Straight line in joint space, every configuration checked; returns the list of configurations."""
        q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
        n = max(1, int(math.ceil(np.max(np.abs(q1 - q0)) / MAX_JOINT_STEP)))
        path = [q0 + (q1 - q0) * k / n for k in range(1, n + 1)]
        for k, q in enumerate(path):
            if not self.in_family(q):
                raise PlanError(f"joint path leaves the posture family at step {k}/{n}")
            hits = self.collisions(q, grip_q, ignore)
            if hits:
                raise PlanError(f"joint path collides at step {k}/{n}: {hits[:3]}")
        return path

    def cartesian_path(self, p0, p1, rot, q_start, step=0.005, grip_q=None, ignore=(), rot_at=None, min_steps=1):
        """Straight line of the pinch site from p0 to p1 at fixed orientation, IK seeded continuously.
        rot_at (T011): a function of the fraction along the line (0 to 1) giving the orientation instead of rot,
        for a line on which the hand turns; min_steps: at least this many waypoints."""
        p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
        n = max(1, int(math.ceil(np.linalg.norm(p1 - p0) / step)), min_steps)
        q, path = np.asarray(q_start, float), []
        for k in range(1, n + 1):
            target = p0 + (p1 - p0) * k / n
            q_next, info = self.ik.solve(target, rot if rot_at is None else rot_at(k / n), q)
            if not info["ok"]:
                raise PlanError(f"cartesian IK failed at step {k}/{n}: {info}")
            if np.max(np.abs(q_next - q)) > 2 * MAX_JOINT_STEP:
                raise PlanError(f"cartesian path jumps {np.max(np.abs(q_next - q)):.3f} rad at step {k}/{n}")
            if not self.in_family(q_next):
                raise PlanError(f"cartesian path leaves the posture family at step {k}/{n}")
            hits = self.collisions(q_next, grip_q, ignore)
            if hits:
                raise PlanError(f"cartesian path collides at step {k}/{n}: {hits[:3]}")
            q = q_next
            path.append(q)
        return path
