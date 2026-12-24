"""Joint-space execution helpers for the UR5e (T003).

The Menagerie UR5e actuators are PD position servos with no gravity compensation, so the
arm sags by about 0.014 rad at the shoulder and 0.009 rad at the elbow at grasp height
(T003 development check), which puts the pinch point several millimetres off target.
gravity_compensate() adds the arm's own bias force (gravity plus Coriolis, evaluated by
MuJoCo for the robot's own joint state) as a feed-forward torque, as a real UR controller
does. It uses no information about tubes, racks or contacts.
"""
import math

import numpy as np

V_TRANSIT = 1.0      # rad/s, joint-space limit for transit (UR5e rated 3.14 rad/s)
V_CARTESIAN = 0.10   # m/s, pinch speed for straight approach, descent and lift
CONVERGE_TOL = 0.001 # rad, largest arm joint error accepted before the next phase
CONVERGE_MAX_S = 1.0


def gravity_compensate(data, dofs):
    data.qfrc_applied[dofs] = data.qfrc_bias[dofs]


def waypoint_seconds(q_prev, q_next, v_max, timestep):
    """Time for one waypoint so that no joint exceeds v_max, rounded up to whole steps."""
    dq = float(np.max(np.abs(np.asarray(q_next) - np.asarray(q_prev))))
    return max(1, math.ceil(dq / v_max / timestep)) * timestep


# --- T011 (D26): fast execution. Off by default: the studies before T011 ran the waypoint staircase above,
# with a convergence wait after every move. On, a motion is a chain of planned paths run as one smooth
# trajectory (speed and acceleration limits, speed zones, a near-stop only where the direction turns), the
# servo command leads the reference by the servo's own damping-to-stiffness ratio (velocity feed-forward) and
# adds the arm's inertia times the reference acceleration (FAST_ACCEL_FF), and
# the arm waits for convergence only at the cap (grasp) and in the slot (place). The paths themselves, and
# every check along them, are unchanged.
FAST = False
FAST_V_JOINT = 2.5        # rad/s, open-air joint moves (UR5e joints are rated 3.14 rad/s)
FAST_A_JOINT = 8.0        # rad/s^2, open-air joint moves
FAST_V_JOINT_CAP = 3.0    # rad/s, no joint exceeds this on any move, joint or straight
FAST_A_JOINT_CAP = 8.0    # rad/s^2, no leading joint accelerates faster than this on any move, joint or straight
FAST_V_OPEN = 1.0         # m/s, pinch speed on straight open-air moves (approach, low-route legs, retract)
FAST_A_CART = 4.0         # m/s^2, pinch acceleration on straight moves
FAST_A_DOWN = 1.0         # m/s^2, pinch acceleration while the lowering effort check is on (place approach, lower)
# With a tube in the fingers the limits depend on the tube and on the hand's angle. A 50 mL cap creeps along the pads
# under a sideways load (mostly the swing's centripetal load; the creep grows with the swing speed): at 4 m/s^2 and
# 8 rad/s^2 it slid 3 mm and its base caught the hole's edge, at 2 rad/s about 2 mm, with the old 1 rad/s about 1 mm
# (T011 development). With the fingers closing along the radial line (transfer.ALIGN_CARRY) the load presses the cap
# into a pad: "aligned" limits; a route that could not be aligned uses the per-tube limits.
FAST_CARRY_V_JOINT = {"15ml": 2.5, "50ml": 2.0, "aligned": 2.5}  # rad/s, the low route's swing
FAST_CARRY_A_JOINT = {"15ml": 8.0, "50ml": 4.0, "aligned": 8.0}  # rad/s^2
FAST_CARRY_V = {"15ml": 1.0, "50ml": 0.5, "aligned": 1.0}        # m/s, the low route's straight legs
FAST_CARRY_A = {"15ml": 4.0, "50ml": 2.0, "aligned": 4.0}        # m/s^2
FAST_LIFT_A = 1.0         # m/s^2, the lift out of the source hole (at SPEED["lift"]: a faster lift dragged the tube
                          # along the pads by about 0.5 mm, T011 development)
FAST_LIFT_FREE_V = {"15ml": 1.0, "50ml": 0.5}  # m/s, the rest of the lift once the tube's base is FAST_HOLE_MARGIN
                                               # above its rack's grid (at the tube's FAST_CARRY_A)
# T034 (D64): the carry tiers of the cryovial and the media bottles (docs/T034-items-design.md, section 4: each item's
# load relative to its holding capacity at most the 50 mL tube's validated one). New keys only; the tubes' are unchanged.
# An item's tier applies to its aligned carry as well (the tier was derived for it). Step 3: the 100 mL bottle's carry
# accelerations three quarters of step 2's (4.0 rad/s^2 and 2.0 m/s^2), for the creep target of 1.5 mm (coordinator
# decision 5): its worst in-hand creep was 1.54 mm in 100 transfers, 1.46 mm on the same first 20 at the lower values.
FAST_CARRY_V_JOINT.update(cryo2=2.5, bottle100=2.0, bottle250=1.1)
FAST_CARRY_A_JOINT.update(cryo2=8.0, bottle100=3.0, bottle250=2.0)
FAST_CARRY_V.update(cryo2=1.0, bottle100=0.5, bottle250=0.5)
FAST_CARRY_A.update(cryo2=4.0, bottle100=1.5, bottle250=0.8)
FAST_LIFT_FREE_V.update(cryo2=1.0, bottle100=0.5, bottle250=0.5)
FAST_V_IN_HOLE = 0.20     # m/s, the lowering once the tube's base is FAST_ENTRY_DEPTH into the destination hole
FAST_ENTRY_DEPTH = 0.010  # m; above that the lowering keeps SPEED["lower"] (the hole entry)
FAST_EMPTY_Z = 0.18       # m, pinch height of the empty hand between racks (transfer.EMPTY_Z; TRANSIT_Z = 0.30); the
                          # pads then clear the cap tops by about 5 cm
FAST_HOLE_MARGIN = 0.005  # m
FAST_SETTLE_TOL = 0.0003  # rad, convergence wait at the cap and in the slot (TOL = 0.001 otherwise)
FAST_GRIP_STOP_A = 4.0    # rad/s^2 (joint max-norm), the most a weak-grip stop decelerates (half the joint limit:
                          # at 8 a weakly held tube swung to 20 deg in the stop in development; 4 kept every
                          # FAST-off recovery, 2 made the stop so long that tubes tilted in the swing)
FAST_ACCEL_FF = True      # add the arm's own inertia times the reference acceleration (M qdd / kp) to the command,
                          # as an industrial controller's torque feed-forward does; M from the arm's joint state
FAST_PREGRASP_LIFT = 0.03 # m, the slow descent to the cap starts this far above it (cfg.PREGRASP_LIFT = 0.08)
FAST_CORNER_JUMP = 0.05   # rad/s, largest step in the joint velocity at a corner between two path segments
FAST_SUBSTEP = 0.005      # rad, segments are split to at most this joint step for the speed profile
FAST_BLEND_CHECK_S = 0.005  # s, the planner checks a rounded corner's reference this often


def servo_gain(model, actuators):
    """Stiffness kp of each position servo (N m per rad), from the robot's own actuator model."""
    return np.array([float(model.actuator_gainprm[a, 0]) for a in actuators])


def servo_lead(model, actuators):
    """Damping-to-stiffness ratio of each position servo (kv / kp, in seconds), from the robot's own actuator
    model: commanding q + lead * qdot makes the PD servo track a moving reference without lag."""
    out = []
    for a in actuators:
        kp, kv = -float(model.actuator_biasprm[a, 1]), -float(model.actuator_biasprm[a, 2])
        out.append(kv / kp if kp > 0 else 0.0)
    return np.array(out)


class Profile:
    """Time-parametrised chain of joint waypoints. Each segment k has a speed limit v[k] and an acceleration
    limit a[k], both in the joint max-norm (rad/s, rad/s^2), the path parameter s being the joint max-norm
    distance. Node speeds come from a forward and a backward pass; the speed is linear in time on each
    (short) segment. Corners: the node speed is limited so the joint velocity jumps by at most
    FAST_CORNER_JUMP; the chain starts and ends at rest."""

    def __init__(self, q0, waypoints, v, a):
        pts, vs, acc = [np.asarray(q0, float)], [], []
        self.wp_node = []                        # node index reached at each input waypoint
        for q, vk, ak in zip(waypoints, v, a):
            q, base = np.asarray(q, float), pts[-1]
            dq = q - base
            L = float(np.max(np.abs(dq)))
            if L >= 1e-9:
                n = max(2, math.ceil(L / FAST_SUBSTEP))
                for j in range(1, n + 1):
                    pts.append(base + dq * (j / n) if j < n else q)
                    vs.append(min(vk, FAST_V_JOINT_CAP))
                    acc.append(min(ak, FAST_A_JOINT_CAP))
            self.wp_node.append(len(pts) - 1)
        self.pts = pts
        self.acc = np.array(acc)                 # acceleration limit per segment (a controlled stop uses it)
        m = len(vs)
        self.L = np.array([float(np.max(np.abs(pts[k + 1] - pts[k]))) for k in range(m)])
        self.dir = [(pts[k + 1] - pts[k]) / self.L[k] for k in range(m)] if m else []
        vn = np.zeros(m + 1)
        for i in range(1, m):
            jump = float(np.max(np.abs(self.dir[i] - self.dir[i - 1])))
            vn[i] = min(vs[i - 1], vs[i], FAST_CORNER_JUMP / jump if jump > 1e-9 else np.inf)
        for i in range(m):                       # forward: acceleration limit
            vn[i + 1] = min(vn[i + 1], math.sqrt(vn[i] ** 2 + 2 * acc[i] * self.L[i]))
        for i in range(m - 1, -1, -1):           # backward: deceleration limit
            vn[i] = min(vn[i], math.sqrt(vn[i + 1] ** 2 + 2 * acc[i] * self.L[i]))
        self.vn = vn
        self.dt = np.array([2 * self.L[k] / (vn[k] + vn[k + 1]) for k in range(m)])
        self.t = np.concatenate([[0.0], np.cumsum(self.dt)])
        self.duration = float(self.t[-1])

    def at(self, t):
        """Reference configuration, velocity and acceleration at time t (clamped to the chain)."""
        if not len(self.dt) or t >= self.duration:
            return self.pts[-1], np.zeros_like(self.pts[-1]), np.zeros_like(self.pts[-1])
        k = min(int(np.searchsorted(self.t, t, side="right")) - 1, len(self.dt) - 1)
        tau = t - self.t[k]
        acc = (self.vn[k + 1] - self.vn[k]) / self.dt[k]
        s = self.vn[k] * tau + 0.5 * acc * tau * tau
        return self.pts[k] + self.dir[k] * s, self.dir[k] * (self.vn[k] + acc * tau), self.dir[k] * acc
