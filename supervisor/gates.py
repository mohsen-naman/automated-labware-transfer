"""the checks supervisor gates for tube transfers (T005).

Deterministic checks built only from signals a real cell has:
  * the gripper's own joint positions (the Robotiq 2F-85 reports finger position), turned into
    a pad-to-pad gap with the robot's own kinematic model;
  * the arm's joint positions and motor efforts (UR e-series report joint currents/torques);
  * the gripper's own force (the 2F-85 reports its motor current), from T013b (D40).
The supervisor never reads tube or rack poses, contacts or any other simulator ground truth.

Gates and monitors:
  grasp   after the fingers close: the gap must match the expected cap (tube present, right size).
  hold    from grasp until release, every HOLD_PERIOD_S: the gap must stay at the cap size
          (a slipped tube lets the fingers close further; a lost tube lets them close fully).
  lower   on the way down into the destination (approach and lower): shoulder or elbow effort above
          EFFORT_NM for EFFORT_MS milliseconds means the carried tube is pushing on something.
  release before opening: hold is still good and lower never tripped.
  grip    (T013b, D40) from grasp until release: the gripper force must stay at least GRIP_FORCE_FRAC of
          the force it settled at when the grasp was confirmed; below it for GRIP_LOW_MS milliseconds means
          a weak grip, in which a tube can slide in the fingers without the gap changing.

Thresholds were set from T005 development checks (docs/decisions.md, D10) and are fixed
before the T005 run.
"""
import copy

import mujoco
import numpy as np

GAP_LOW_MM = -2.5     # gap may be at most 2.5 mm below the cap diameter
GAP_HIGH_MM = 2.0     # and at most 2.0 mm above it
HOLD_PERIOD_S = 0.01
EFFORT_NM = 20.0      # shoulder or elbow motor effort
EFFORT_MS = 10        # consecutive milliseconds above EFFORT_NM
EFFORT_JOINTS = (1, 2)  # shoulder_lift, elbow
GRIP_FORCE_FRAC = 0.5   # D40: weak grip below half the force measured at the confirmed grasp
GRIP_LOW_MS = 20        # for this many consecutive milliseconds


class Supervisor:
    def __init__(self, model, arm_qadr, grip_qadr, pad_geoms, pinch_site, pad_thickness):
        self.m = copy.deepcopy(model)       # the robot's own kinematic model
        self.d = mujoco.MjData(self.m)
        self.arm_qadr, self.grip_qadr = np.asarray(arm_qadr), np.asarray(grip_qadr)
        self.pads, self.pinch, self.pad_t = pad_geoms, pinch_site, pad_thickness
        self.effort_run = 0
        self.events = []

    # --- signals ---------------------------------------------------------------
    def finger_gap_mm(self, arm_q, grip_q):
        """Inner pad-to-pad gap from joint encoders and forward kinematics."""
        self.d.qpos[self.arm_qadr] = arm_q
        self.d.qpos[self.grip_qadr] = grip_q
        mujoco.mj_kinematics(self.m, self.d)
        y = self.d.site_xmat[self.pinch].reshape(3, 3)[:, 1]
        centre = abs(float(np.dot(self.d.geom_xpos[self.pads[0]] - self.d.geom_xpos[self.pads[1]], y)))
        return (centre - self.pad_t) * 1000

    @staticmethod
    def gap_ok(gap_mm, cap_mm):
        return cap_mm + GAP_LOW_MM <= gap_mm <= cap_mm + GAP_HIGH_MM

    # --- gates -----------------------------------------------------------------
    def grasp(self, arm_q, grip_q, cap_mm, t):
        gap = self.finger_gap_mm(arm_q, grip_q)
        ok = self.gap_ok(gap, cap_mm)
        self.events.append({"gate": "grasp", "ok": ok, "gap_mm": round(gap, 2), "t": round(t, 3)})
        return ok

    def hold(self, arm_q, grip_q, cap_mm, t, phase):
        gap = self.finger_gap_mm(arm_q, grip_q)
        ok = self.gap_ok(gap, cap_mm)
        if not ok:
            self.events.append({"gate": "hold", "ok": False, "gap_mm": round(gap, 2), "t": round(t, 3),
                                "phase": phase})
        return ok

    def reset_grip(self):
        self.grip_ref, self.grip_run, self.grip_weak = None, 0, False

    def grip_step(self, force, t, phase):
        """Call once per millisecond while holding; returns False once, when the grip turns weak (D40)."""
        f = abs(float(force))
        if getattr(self, "grip_ref", None) is None:
            self.grip_ref, self.grip_run, self.grip_weak = f, 0, False
            return True
        if self.grip_weak:
            return True
        self.grip_run = self.grip_run + 1 if f < GRIP_FORCE_FRAC * self.grip_ref else 0
        if self.grip_run >= GRIP_LOW_MS:
            self.grip_weak = True
            self.events.append({"gate": "grip", "ok": False, "force": round(f, 3), "ref": round(self.grip_ref, 3),
                                "t": round(t, 3), "phase": phase})
            return False
        return True

    def reset_lower(self):
        self.effort_run = 0

    def lower_step(self, arm_effort, t):
        """Call once per millisecond while lowering; returns False when the slot looks blocked."""
        e = float(np.max(np.abs(np.asarray(arm_effort)[list(EFFORT_JOINTS)])))
        self.effort_run = self.effort_run + 1 if e > EFFORT_NM else 0
        if self.effort_run >= EFFORT_MS:
            self.events.append({"gate": "lower", "ok": False, "effort_nm": round(e, 1), "t": round(t, 3)})
            return False
        return True

    def release(self, arm_q, grip_q, cap_mm, t, lower_ok):
        gap = self.finger_gap_mm(arm_q, grip_q)
        ok = bool(lower_ok and self.gap_ok(gap, cap_mm))
        self.events.append({"gate": "release", "ok": ok, "gap_mm": round(gap, 2), "t": round(t, 3)})
        return ok
