"""T033 step 2 (development, not evidence): dynamic scenarios for the table map, with the truth that scores them.

Usage:
  .venv/bin/python tools/t033_scenarios.py <out dir> --jobs clean:0-2,put:0-3,removed:0-1,hover:0-1,shifted:0-2,moved:2,3,7
      (also lying:0-3)
      [--seed-base N] [--fps F] [--camera ideal|d455|d455-1] [--agent v4|v5] [--official]
  --official (T046): output in a run directory under benchmark/runs/, never the development seed base.
  --fps: every camera's frame rate (the D455 offers 5, 15 and 30; default 30); its latency stays the 30 fps figure.
  --agent: the map's identification agent (step 4): v4 (default, supervisor/agent_id.py) or v5
  (supervisor/agent_id_v5.py, its own model loader).
Each job writes <out dir>/<kind>_<index>.json (events, truth, the final map, timing); tools/t033_eval.py scores them.
Development seed base 33 000 001 (T033's own); a registered seed base (t008_study.STUDIES) is refused.

The cell: version 2 (t008_study.apply_study("V2")), marked racks (D61), the agent's own looks off; the table map on
the ideal overhead stream (camera_stream.overhead_spec()) through Executor.on_step. The cell model also holds a set
of extra objects (EXTRAS: 15 and 50 mL tubes, cryovials, two bottles, a box and a cylinder) parked on the floor out of
the camera's view, so that a simulated operator can put them on the table or into a slot mid-job, and take them away.

Scenarios (each job: a few transfers r50_src -> r50_dst, as the V2-50 clean jobs, drawn from (seed base, kind, index)):
  clean     8 transfers, nothing else happens.
  put       objects put mid-job while the arm works at the source rack: on the table (standing or lying), into a
            slot of the wrong kind (a cryovial in a 15 mL slot, a 15 mL tube in a 50 mL slot) and, once, into the
            right kind (a 50 mL tube into an empty 50 mL slot: no alert is due).
  removed   a tube taken from the 15 mL source rack mid-job; once also an object put on the table and taken away again.
  hover     after the 2nd transfer the arm hovers over r50_aux for HOVER_S; once, a cryovial is put into an r50_aux
            slot under the hovering arm (it can only be seen after the arm leaves).
  shifted   a rack nudged mid-job by a few millimetres (5 or 4 mm: rack_shifted is due; 1.5 mm: no event is due).
  lying     a 15 or 50 mL tube laid across the top of a rack the job does not use (fallen over during work), by
            index % 4 (LYING_SETS), while the arm works at the source rack; it settles under physics. Tubes only:
            never a bottle lying anywhere (owner rule). out_of_place (or unidentified) is due, at the table or at a
            slot under the tube.
  moved     the T022 case (t008_study.run_moved_case, its own draws): after about half the transfers an operator
            puts a rack down elsewhere, turned. Indices 2, 3, 7 are r50_dst moves (MOVED_MIX).

Truth (simulator; scoring only, never given to the map): each action's time, object, class and place; the visibility
of each object put (or of the place an object was taken from) per frame, from a segmentation render of the same
camera at the frame's instant; every rack's pose per frame; every object's place at the end.
"""
import json
import os
import math
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "sim"), str(ROOT / "controller"), str(ROOT / "supervisor"), str(ROOT / "tools")]

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

import cell_config as cfg  # noqa: E402
import cell  # noqa: E402
import labware as lw  # noqa: E402
import vision  # noqa: E402
import agent_id  # noqa: E402
import camera_stream as cs  # noqa: E402
import table_map as tm  # noqa: E402
import t002_cell_check as t2  # noqa: E402
import t007_recovery_check as t7  # noqa: E402
import t008_study as t8  # noqa: E402
import transfer as tr  # noqa: E402
from arm_control import V_TRANSIT  # noqa: E402
from planner import Planner  # noqa: E402
from t002_cell_check import check_gripper_calibration  # noqa: E402
from t003_grasp_check import GravCell, PLAN_MARGIN, grip_q, measure_open_grip  # noqa: E402
from t024_scene import _lying_quat, _quat_z  # noqa: E402

SEED_BASE = 33_000_001
KIND_ID = {"clean": 10, "put": 11, "removed": 12, "hover": 13, "shifted": 14, "lying": 15}   # rng streams (moved: t008's own)
TRANSFERS = {"clean": 8, "put": 6, "removed": 6, "hover": 5, "shifted": 6, "lying": 6}
HOVER_S = 8.0               # the arm hovers over a rack this long (longer than table_map.HIDDEN_ALERT_S)
HOVER_Z = 0.25              # pinch height while hovering
PARK_AT = (3.0, 3.0)        # extras wait on the floor here, out of the camera's view
JITTER_M = 0.02             # table places are drawn within this of their nominal place
# Free table places, clear of the racks, of the arm's paths between r50_src and r50_dst (x > 0), of its park pose
# (-0.35, -0.35) and of the base zone (table_map.BASE_SKIP_M), inside the camera's image.
PLACES = {"T1": (-0.30, 0.42), "T2": (-0.60, 0.38), "T3": (-0.62, -0.38), "T4": (-0.35, 0.20)}
EXTRAS = {   # name: (class, item or other shape, size for "other")
    "x_t15a": ("tube15", None), "x_t15b": ("tube15", None), "x_t50a": ("tube50", None),
    "x_cryo_a": ("cryovial", None), "x_cryo_b": ("cryovial", None), "x_b100": ("bottle100", None),
    "x_b250": ("bottle250", None), "x_box": ("other", ("box", (0.040, 0.025, 0.018))),
    "x_cyl": ("other", ("cylinder", (0.022, 0.045))),
}
# put sets by index % 4: (extra, place, at transfer); a place is a table place + pose, or a rack name (a free slot)
PUT_SETS = (
    (("x_t15a", ("T1", "lying"), 1), ("x_cryo_a", "r15_aux", 2)),
    (("x_b100", ("T2", "standing"), 1), ("x_box", ("T3", "lying"), 3)),
    (("x_t15b", "r50_aux", 1), ("x_t50a", "r50_aux", 2), ("x_b250", ("T4", "standing"), 3)),
    (("x_cyl", ("T1", "standing"), 1), ("x_cryo_b", ("T2", "lying"), 2), ("x_t50a", ("T3", "lying"), 3)),
)
# lying sets by index % 4: (tube extra, rack it is laid across, at transfer); racks the r50 jobs do not use
LYING_SETS = (("x_t15a", "r15_aux", 1), ("x_t50a", "r50_aux", 1), ("x_t15b", "r15_src", 2), ("x_t50a", "r15_dst", 2))
LYING_JITTER_M = 0.015      # the lying tube's centre within this of the rack's centre (each axis)
SHIFTS = (("r15_aux", 5.0), ("r50_aux", 1.5), ("r50_aux", 4.0))
VISIBLE_SHARE = 0.8         # truth: an object put is visible when it shows this share of its most pixels seen
ROLL_TORSION, ROLL_RESIST = 0.005, 0.002     # the extras' torsional and rolling friction (m)
CAP_RGBA = (0.15, 0.35, 0.85, 1)
LIQUID_RGBA = (0.92, 0.35, 0.60, 0.85)


def build_cell_with_extras():
    """cell.build_cell with the extras parked on the floor (the operator's objects)."""
    spec, tubes = cell.build_spec()
    world = spec.worldbody
    for k, (name, (cls, other)) in enumerate(EXTRAS.items()):
        x, y = PARK_AT[0] + 0.3 * k, PARK_AT[1]
        if other is None:
            lw.add_item(world, name, lw.ITEMS[cls], (x, y, cfg.FLOOR_Z + 0.0005), (1, 0, 0, 0), 0.5, CAP_RGBA,
                        LIQUID_RGBA)
        else:
            shape, size = other
            half_h = size[2] if shape == "box" else size[1]
            lw.add_other(world, name, shape, size, (x, y, cfg.FLOOR_Z + half_h + 0.0005), (1, 0, 0, 0),
                         (0.30, 0.45, 0.75, 1))
    model = spec.compile()
    for g in range(model.ngeom):          # the extras roll and turn against some resistance, as a real tube does:
        if model.body(model.geom_bodyid[g]).name in EXTRAS:     # without it a tube laid down rolls on for ever
            model.geom_condim[g] = 6
            model.geom_friction[g, 1:] = (ROLL_TORSION, ROLL_RESIST)
    return model, {"tubes": tubes, "xml": spec.to_xml()}


def rng_for(seed_base, kind, index):
    return np.random.default_rng([seed_base, KIND_ID[kind], index])


def rack_pose(m, name):
    b = m.body(name).id
    q = m.body_quat[b]
    return [float(m.body_pos[b, 0]), float(m.body_pos[b, 1])], float(2 * math.atan2(q[3], q[0]))


def set_free(m, d, body, pos, quat):
    a = m.jnt_qposadr[m.body_jntadr[body]]
    d.qpos[a:a + 3] = pos
    d.qpos[a + 3:a + 7] = quat
    v = m.jnt_dofadr[m.body_jntadr[body]]
    d.qvel[v:v + 6] = 0.0
    mujoco.mj_forward(m, d)


def object_centre(m, d, name):
    """An object's centre on the table (its axis' middle for an item; the body's origin for an 'other')."""
    b = m.body(name).id
    cls = EXTRAS[name][0] if name in EXTRAS else None
    if cls is None or cls == "other":
        return d.xpos[b].copy()
    L = lw.ITEMS[cls].length
    return d.xpos[b] + d.xmat[b].reshape(3, 3)[:, 2] * L / 2


class Truth:
    """Scoring side: segmentation renders of the overhead camera at the frames' instants (ideal stream: no latency),
    for the objects put or taken away, and the racks' poses."""

    def __init__(self, cell_, spec):
        m = cell_.model
        self.m, self.spec = m, spec
        self.calib = agent_id.CameraCalib.from_mount(spec.pos, spec.target, spec.fovy_deg, spec.size, spec.roll_deg)
        root = m.body_rootid[m.jnt_bodyid[m.joint(cfg.ARM_JOINTS[0]).id]]
        self.robot_body = np.array([m.body_rootid[b] == root and b != 0 for b in range(m.nbody)])
        self.seg = None
        self.items = []
        self.racks = list(cfg.RACKS)
        self.rack_series = []      # (t, {rack: (centre, yaw)}) whenever a pose changes
        self._last = None

    def _render(self, d):
        if self.seg is None:
            w, h = self.spec.size
            self.seg = mujoco.Renderer(self.m, height=h, width=w)
            self.seg.enable_segmentation_rendering()
        self.seg.update_scene(d, camera=self.spec.name)
        s = self.seg.render()
        geom = np.where((s[..., 1] == int(mujoco.mjtObj.mjOBJ_GEOM)) & (s[..., 0] >= 0), s[..., 0], -1)
        return np.where(geom >= 0, self.m.geom_bodyid[np.clip(geom, 0, None)], -1)

    def add(self, item, d):
        """An action happened (simulator side). For a removal, the pixels the object showed just before it."""
        if item["action"] == "remove" and item.get("body") is not None:
            item["_pix"] = np.flatnonzero(self._render(d).ravel() == item["body"])
        if item["action"] == "put":     # the column the map must see clear (as agent_id.hidden_by_mask samples it)
            if item.get("where") == "slot":
                rt = cfg.RACKS[item["rack"]][0]
                centre = cell.slot_xy(rt, rack_pose(self.m, item["rack"])[0], *item["slot"])
                rad, z0 = rt.pitch / 2, rt.base_t
            else:
                centre, rad, z0 = item["xy"], 0.03, 0.0
            w, h = self.spec.size
            pix = []
            for a in list(np.linspace(0, 2 * math.pi, 9)[:-1]) + [None]:
                x, y = (centre[0], centre[1]) if a is None else (centre[0] + rad * math.cos(a), centre[1] + rad * math.sin(a))
                for z in np.linspace(z0, agent_id.HIDDEN_TOP_M, 3):
                    u, v = self.calib.project([x, y, z])
                    if 0 <= round(v) < h and 0 <= round(u) < w:
                        pix.append(int(round(v)) * w + int(round(u)))
            item["_colpix"] = np.array(pix, np.int64)
        item["series"] = []
        self.items.append(item)

    def frame(self, d):
        poses = {r: rack_pose(self.m, r) for r in self.racks}
        key = json.dumps(poses)
        if key != self._last:
            self.rack_series.append((round(float(d.time), 4), poses))
            self._last = key
        live = [it for it in self.items if it.get("body") is not None]
        if not live:
            return
        bodies = self._render(d).ravel()
        for it in live:
            if it["action"] == "remove":
                pix = it["_pix"]
                share = float(self.robot_body[np.clip(bodies[pix], 0, None)][bodies[pix] >= 0].mean()) if len(pix) else 0.0
                it["series"].append((round(float(d.time), 4), round(share, 3)))
            elif "_colpix" in it:     # a put: its pixels, and whether a robot part covers its column
                cp = it["_colpix"]
                col = bool(self.robot_body[np.clip(bodies[cp], 0, None)][bodies[cp] >= 0].any()) if len(cp) else False
                it["series"].append((round(float(d.time), 4), int((bodies == it["body"]).sum()), col))
            else:
                it["series"].append((round(float(d.time), 4), int((bodies == it["body"]).sum())))

    def final_counts(self, d, bodies_of_interest):
        b = self._render(d).ravel()
        return {n: int((b == bid).sum()) for n, bid in bodies_of_interest.items()}

    def close(self):
        if self.seg is not None:
            self.seg.close()


AGENT = "v4"            # --agent: the map's identification agent


HELD_BASE_M = 0.03      # objects_at_end: an object out of every slot, its base above this, and its centre within
HELD_PINCH_M = 0.05     # this of the gripper's pinch (xy) is "held", not on the table (scoring only)
SAMPLE_S = 0.5          # D82: the map's memory and the truth's slot contents are sampled this often (scoring)
TUBE_OF = {"rack15": "tube15", "rack50": "tube50"}


def slot_truth(cell_, d):
    """Scoring only: what each rack slot holds now ({"rack:i:j": class}) and the racks' poses."""
    occ = {}
    for o in objects_at_end(cell_, d):
        if o["where"] == "slot":
            occ[f"{o['rack']}:{o['slot'][0]}:{o['slot'][1]}"] = o["class"]
    return occ, {r: [list(map(float, rack_pose(cell_.model, r)[0])), float(rack_pose(cell_.model, r)[1])]
                 for r in cfg.RACKS}


_TRANSFER = t7.transfer


def transfer_commanded(job, src, dst, slot, q_from, fault=None, tube=None, carried=None, target=None):
    """t007's transfer, unchanged; it only notes the controller's command (pick slot, place slot) on the job, for the
    map's feed (Monitor._phase). t007 calls itself through this name for a re-seat, which is noted too."""
    job.t033_cmd = {"src": src, "slot": tuple(slot), "dst": dst if target is None else target[0],
                    "place": tuple(slot) if target is None else tuple(target[1]), "mem0": len(job.mem.records)}
    return _TRANSFER(job, src, dst, slot, q_from, fault, tube, carried, target)


t7.transfer = transfer_commanded


class Monitor:
    """The stream, the map and the truth recorder, attached to one job's physics steps. D82: the controller's own
    transfers (its belief of each slot's contents, job.contents: a slot it emptied by a grasp, or filled by a
    release) go to the map as they happen (TableMap.robot_event); the map's memory and the truth are sampled every
    SAMPLE_S for scoring."""

    def __init__(self, cell_, job, specs, truth, seed=0):
        self.stream = cs.CameraStream(cell_.model, specs, seed=seed)
        self.map = tm.TableMap(specs, net=agent_id.shared_net() if AGENT == "v4" else None, now=job.d.time,
                               agent=AGENT)
        self.truth = truth
        self.events = []
        self.cell, self.job = cell_, job
        self.contents = dict(getattr(job, "contents", {}))
        self.samples, self.next_sample = [], job.d.time + SAMPLE_S
        self.cmd_sent = None
        job.ex.on_phase_start.append(self._phase)

    def _phase(self, phase):
        """D82: the controller's command, sent to the map as its transfer starts (the first phase after transfer() is
        called: the source and destination slots), and again at the place if it chose a spare slot instead."""
        cmd = getattr(self.job, "t033_cmd", None)
        if cmd is None:
            return
        dst = (cmd["dst"], cmd["place"])
        if phase == "lower":
            for rec in self.job.mem.records[cmd["mem0"]:]:
                if rec.get("checkpoint") == "pre_place_spare":
                    dst = (rec["rack"], tuple(rec["slot"]))
        # step 5: the slots' xy as the controller holds them now: again when they change within the transfer (the
        # moved case: the controller relocates the moved rack after it commanded the transfer into it)
        xys = [tr.slot_pose(cmd["src"], cmd["slot"])[1][:2], tr.slot_pose(*dst)[1][:2]]
        sent = (id(cmd), dst, tuple(round(float(v), 4) for q in xys for v in q))
        if sent == self.cmd_sent:
            return
        self.cmd_sent = sent
        self.map.robot_event({"t": self.job.d.time, "kind": "target", "xys": xys})

    def _feed(self, d):
        now = getattr(self.job, "contents", None)
        if now is None or now == self.contents:
            return
        for key in set(self.contents) | set(now):
            if self.contents.get(key) == now.get(key):
                continue
            rack, slot = key
            xy = tr.slot_pose(rack, slot)[1][:2]
            cls = TUBE_OF.get(cfg.RACKS[rack][0].name)
            if key in self.contents:
                self.map.robot_event({"t": d.time, "kind": "pick", "xy": xy, "cls": cls})
            if key in now:
                self.map.robot_event({"t": d.time, "kind": "place", "xy": xy, "cls": cls})
        self.contents = dict(now)

    def _sample(self, d):
        if d.time + 1e-9 < self.next_sample or self.map.agent is None:
            return
        self.next_sample = d.time + SAMPLE_S
        snap = self.map.snapshot()
        occ, racks = slot_truth(self.cell, d)
        self.samples.append({"t": round(float(d.time), 3),
                             "map": [[s_["rack"], *s_["slot"], s_["class"], s_["state"]] for s_ in snap["slots"]
                                     if s_["state"] != "seen"],
                             "seen": sum(s_["state"] == "seen" for s_ in snap["slots"]),
                             "map_racks": [r["centre"] if r["present"] else None for r in snap["racks"]],
                             "truth": occ, "truth_racks": racks,
                             "pinch": None if self.map.pinch_now is None else [round(float(v), 4) for v in self.map.pinch_now],
                             "target": [list(k[1:]) for k in self.map.robot_target]})

    def __call__(self, d):
        self._feed(d)
        self._sample(d)
        if d.time + 1e-9 >= self.stream._cams[0]["next"]:     # the map's camera captures now: the truth at that instant
            self.truth.frame(d)
        frames = self.stream.poll(d)
        for f in frames:
            self.events += self.map.update(f)

    def close(self):
        self.stream.close()


def free_slot(m, d, cell_, rack, rng, taken):
    rt, _, _ = cfg.RACKS[rack]
    centre, _ = rack_pose(m, rack)
    occupied = [object_centre(m, d, n)[:2] for n in list(cell_.tube_body) + list(EXTRAS)]
    free = []
    for i in range(rt.nx):
        for j in range(rt.ny):
            xy = np.array(cell.slot_xy(rt, centre, i, j))
            if (rack, i, j) not in taken and min(np.hypot(*(np.array(occupied) - xy).T)) > 0.01:
                free.append((i, j))
    return free[int(rng.integers(len(free)))]


def put(cell_, job, truth, name, place, rng, taken):
    """The operator puts an extra on the table (place: (table place, pose)) or into a free slot of a rack."""
    m, d = cell_.model, job.d
    cls, other = EXTRAS[name]
    b = m.body(name).id
    item = {"action": "put", "name": name, "class": cls, "body": int(b), "t": round(float(d.time), 4)}
    if isinstance(place, str):
        rt = cfg.RACKS[place][0]
        i, j = free_slot(m, d, cell_, place, rng, taken)
        taken.add((place, i, j))
        centre, _ = rack_pose(m, place)
        x, y = cell.slot_xy(rt, centre, i, j)
        set_free(m, d, b, (x, y, rt.base_t + 0.0005), _quat_z(float(rng.uniform(-math.pi, math.pi))))
        expected = lw.RACK_EXPECTS[rt.name]
        item.update(where="slot", rack=place, rack_type=rt.name, slot=[int(i), int(j)],
                    out_of_place=cls != expected, expect="object_new" if cls == expected else "out_of_place")
    else:
        pname, pose = place
        xy = np.array(PLACES[pname]) + rng.uniform(-JITTER_M, JITTER_M, 2)
        yaw = float(rng.uniform(-math.pi, math.pi))
        if other is not None:
            shape, size = other
            if pose == "standing":
                half_h = size[2] if shape == "box" else size[1]
                set_free(m, d, b, (*xy, half_h + 0.0005), _quat_z(yaw))
            else:
                z = size[2] if shape == "box" else size[0]
                set_free(m, d, b, (*xy, z + 0.001), _quat_z(yaw) if shape == "box" else _lying_quat(yaw))
        else:
            it = lw.ITEMS[cls]
            if pose == "standing":
                set_free(m, d, b, (*xy, 0.0005), _quat_z(yaw))
            else:
                ax = np.array([math.cos(yaw), math.sin(yaw)])
                base = xy - ax * it.length / 2
                set_free(m, d, b, (*base, it.od / 2 + 0.001), _lying_quat(yaw))
        c = object_centre(m, d, name)
        item.update(where="table", pose=pose, out_of_place=True, expect="out_of_place",
                    xy=[round(float(c[0]), 4), round(float(c[1]), 4)])
    truth.add(item, d)
    return item


def lay_across(cell_, job, truth, name, rack, rng):
    """The operator (or a fall) leaves a tube lying across the top of a rack: its centre near the rack's centre, at a
    random heading, just above the highest top under it (the rack's grid, or the tubes standing in it); it settles
    under physics. Tubes only (never a bottle lying anywhere)."""
    m, d = cell_.model, job.d
    cls, other = EXTRAS[name]
    assert other is None and cls in ("tube15", "tube50"), name
    b = m.body(name).id
    it = lw.ITEMS[cls]
    rt = cfg.RACKS[rack][0]
    centre, _ = rack_pose(m, rack)
    xy = np.array(centre) + rng.uniform(-LYING_JITTER_M, LYING_JITTER_M, 2)
    yaw = float(rng.uniform(-math.pi, math.pi))
    top = rt.grid_z
    for n in cell_.tube_body:                  # the tallest standing tube top within the lying tube's reach
        c = object_centre(m, d, n)
        if math.hypot(c[0] - xy[0], c[1] - xy[1]) <= it.length / 2 + rt.pitch:
            top = max(top, float(d.xpos[m.body(n).id][2]) + lw.ITEMS["tube15" if "_r15_" in n else "tube50"].length)
    ax = np.array([math.cos(yaw), math.sin(yaw)])
    base = xy - ax * it.length / 2
    set_free(m, d, b, (*base, top + it.od / 2 + 0.003), _lying_quat(yaw))
    c = object_centre(m, d, name)
    item = {"action": "put", "name": name, "class": cls, "body": int(b), "t": round(float(d.time), 4),
            "where": "across", "rack": rack, "rack_type": rt.name, "pose": "lying", "out_of_place": True,
            "expect": "out_of_place", "xy": [round(float(c[0]), 4), round(float(c[1]), 4)],
            "match_m": round(it.length / 2 + 0.02, 4)}
    truth.add(item, d)
    return item


def remove(cell_, job, truth, name):
    """The operator takes an object (a cell tube or an extra) away, out of the camera's view."""
    m, d = cell_.model, job.d
    b = m.body(name).id
    c = object_centre(m, d, name)
    item = {"action": "remove", "name": name, "class": EXTRAS[name][0] if name in EXTRAS else
            ("tube15" if "r15" in name else "tube50"), "body": int(b), "t": round(float(d.time), 4),
            "xy": [round(float(c[0]), 4), round(float(c[1]), 4)], "expect": "object_gone",
            "where": "table" if name in EXTRAS else "slot"}      # extras are taken from the table, tubes from slots
    truth.add(item, d)
    set_free(m, d, b, (PARK_AT[0] - 0.5, PARK_AT[1] + 0.3 * len(truth.items), cfg.FLOOR_Z + 0.2), (1, 0, 0, 0))
    return item


def shift_rack(cell_, job, truth, rack, mm, rng):
    m, d = cell_.model, job.d
    ang = float(rng.uniform(-math.pi, math.pi))
    dxy = np.array([math.cos(ang), math.sin(ang)]) * mm / 1000
    b = m.body(rack).id
    before, yaw = rack_pose(m, rack)
    m.body_pos[b, :2] += dxy
    mujoco.mj_forward(m, d)
    item = {"action": "shift", "name": rack, "rack_type": cfg.RACKS[rack][0].name, "body": int(b),
            "t": round(float(d.time), 4), "shift_mm": mm, "dxy_m": [round(float(v), 5) for v in dxy],
            "from": before, "to": rack_pose(m, rack)[0], "yaw": yaw,
            "expect": "rack_shifted" if mm >= tm.SHIFT_MIN_M * 1000 else None}
    truth.add(item, d)
    return item


def hover(cell_, job, q, rack):
    """The arm goes over a rack and stays there for HOVER_S (pinch at HOVER_Z above the rack's centre)."""
    p, c, d = cell_.planner, cell_, job.d
    centre, _ = rack_pose(c.model, rack)
    q_h, _ = p.solve(np.array([centre[0], centre[1], HOVER_Z]), tr.down(), q, grip_q(c, d))
    job.ex.run(p.joint_path(q, q_h, grip_q(c, d)), V_TRANSIT, "transit", {})
    return q_h


def objects_at_end(cell_, d):
    """Every object's class and centre at the end, and where it is (a rack slot within 10 mm, held in the gripper, or
    the table). Held (scoring rule for the protocol's Addendum 3; T046 moved_7): not in a slot, its base more than
    HELD_BASE_M above the table and its centre within HELD_PINCH_M of the gripper's pinch (in xy): a tube the robot
    holds when the job stops, which is not on the table."""
    m = cell_.model
    out = []
    pinch = d.site_xpos[m.site(cfg.PINCH_SITE).id]
    names = list(cell_.tube_body) + list(EXTRAS)
    for n in names:
        c = object_centre(m, d, n)
        if c[2] < -0.1 or abs(c[0]) > 0.8 or abs(c[1]) > 0.8:
            continue             # parked or taken away
        cls = EXTRAS[n][0] if n in EXTRAS else ("tube15" if "_r15_" in n else "tube50")
        rec = {"name": n, "class": cls, "centre": [round(float(c[0]), 4), round(float(c[1]), 4)], "where": "table"}
        b = m.body(n).id
        z_axis = d.xmat[b].reshape(3, 3)[:, 2]
        base = d.xpos[b]
        for r, (rt, _, _) in cfg.RACKS.items():
            rc, yaw = rack_pose(m, r)
            for i in range(rt.nx):
                for j in range(rt.ny):
                    lx, ly = cell.slot_xy(rt, (0.0, 0.0), i, j)
                    sx = rc[0] + math.cos(yaw) * lx - math.sin(yaw) * ly
                    sy = rc[1] + math.sin(yaw) * lx + math.cos(yaw) * ly
                    if math.hypot(base[0] - sx, base[1] - sy) < 0.01 and base[2] < 0.03 and z_axis[2] > 0.95:
                        rec.update(where="slot", rack=r, rack_type=rt.name, slot=[i, j],
                                   slot_centre=[round(sx, 4), round(sy, 4)])
        if (rec["where"] == "table" and base[2] > HELD_BASE_M
                and math.hypot(c[0] - pinch[0], c[1] - pinch[1]) <= HELD_PINCH_M):
            rec["where"] = "held"
        out.append(rec)
    return out


def run_job(cell_, specs, seed_base, kind, index, out):
    """One job of a scenario kind (not "moved"). Returns the record."""
    rng = rng_for(seed_base, kind, index)
    cond = t8.Conditions(cell_, rng)
    tubes = [t for t in t8.all_tubes() if t[0] == "r50_src"]
    picks = [tubes[k] for k in rng.choice(len(tubes), TRANSFERS[kind], replace=False)]
    job = t8.new_job(cell_, cond)
    m, d = cell_.model, job.d
    truth = Truth(cell_, specs[0])
    mon = Monitor(cell_, job, specs, truth, seed=stream_seed(seed_base, KIND_ID[kind], index))
    job.ex.on_step.append(mon)
    plan, taken, actions = [], set(), []
    if kind == "put":
        plan = [(at, "put", name, place) for name, place, at in PUT_SETS[index % len(PUT_SETS)]]
    elif kind == "removed":
        src = [n for n in cell_.tube_body if n.startswith("tube_r15_src_")]
        plan = [(2, "remove", src[int(rng.integers(len(src)))], None)]
        if index % 2 == 1:
            plan = [(1, "put", "x_box", ("T1", "lying")), (3, "remove", "x_box", None),
                    (4, "remove", src[int(rng.integers(len(src)))], None)]
    elif kind == "shifted":
        plan = [(2, "shift", *SHIFTS[index % len(SHIFTS)])]
    elif kind == "lying":
        name, rack, at = LYING_SETS[index % len(LYING_SETS)]
        plan = [(at, "lay", name, rack)]
    state = {"transfer": -1}

    def hook(phase):
        for a in [a for a in plan if a[0] == state["transfer"] and phase == "descend"]:
            plan.remove(a)
            if a[1] == "put":
                actions.append(put(cell_, job, truth, a[2], a[3], rng, taken))
            elif a[1] == "remove":
                actions.append(remove(cell_, job, truth, a[2]))
            elif a[1] == "lay":
                actions.append(lay_across(cell_, job, truth, a[2], a[3], rng))
            else:
                actions.append(shift_rack(cell_, job, truth, a[2], a[3], rng))
    job.ex.on_phase_start.append(hook)
    rows, w0 = [], time.perf_counter()
    try:
        q, _ = job.start()
        for t_i, (src, slot) in enumerate(picks):
            state["transfer"] = t_i
            res, q = t7.transfer(job, src, t8.PAIRS[src], slot, q)
            rows.append({k: res.get(k) for k in ("tube", "outcome", "placed_at", "seated", "cycle_s")})
            if res["outcome"].startswith("operator called"):
                break
            if kind == "hover" and t_i == 1:
                q = hover(cell_, job, q, "r50_aux")
                if index % 2 == 1:
                    actions.append(put(cell_, job, truth, "x_cryo_a", "r50_aux", rng, taken))
                actions.append({"action": "hover", "rack": "r50_aux", "t": round(float(d.time), 4), "s": HOVER_S})
                job.ex.seconds(HOVER_S)
        job.park(q, "final")
    except Exception as exc:  # noqa: BLE001  recorded; the map's record is still scored
        rows.append({"error": f"{type(exc).__name__}: {exc}"})
    finally:
        rec = finish(cell_, job, mon, truth, kind, index, rows, actions, w0)
        job.close()
        cond.restore()           # rack positions back (a shift); the extras start parked again in the next job's data
    return rec


def finish(cell_, job, mon, truth, kind, index, rows, actions, w0):
    d = job.d
    snap = mon.map.snapshot()
    bodies = {n: cell_.model.body(n).id for n in list(cell_.tube_body) + list(EXTRAS)}
    counts = truth.final_counts(d, bodies)
    objs = objects_at_end(cell_, d)
    for o in objs:
        o["visible_px_end"] = counts.get(o["name"], 0)
    for it in truth.items:
        it.pop("_pix", None)
        it.pop("_colpix", None)
    rec = {"kind": kind, "index": index, "sim_s": round(float(d.time), 3), "wall_s": round(time.perf_counter() - w0, 1),
           "frames": mon.map.frames, "job": rows, "actions": actions, "truth_items": truth.items,
           "rack_series": truth.rack_series, "racks_end": {r: rack_pose(cell_.model, r) for r in cfg.RACKS},
           "rack_types": {r: cfg.RACKS[r][0].name for r in cfg.RACKS}, "objects_end": objs,
           "events": mon.events, "final_map": snap, "timing_s": snap["timing_s"],
           "initial_report": mon.map.initial_report, "memory_samples": mon.samples,
           "frame_times_s": [round(v, 4) for v in mon.map.times["frame"]],
           "frame_cpu_s": [round(v, 4) for v in mon.map.times["frame_cpu"]],
           "reidentify_cpu_s": [round(v, 4) for v in mon.map.times["reidentify_cpu"]],
           "extra_times_s": [round(v, 4) for v in mon.map.times["extra"]],
           "extra_cpu_s": [round(v, 4) for v in mon.map.times["extra_cpu"]],
           "render_note": "frame rendering (the simulated camera) is outside these times",
           "load_avg": list(__import__("os").getloadavg()),
           "reidentify_times_s": [round(v, 4) for v in mon.map.times["reidentify"]]}
    mon.close()
    truth.close()
    return rec


def stream_seed(seed_base, kind_id, index):
    """The camera noise's seed of a job: from the development seed base (never T036's registered 36001 / 36101)."""
    return int(seed_base) + 1000 * int(kind_id) + int(index)


def run_moved(cell_, specs, seed_base, index):
    """The T022 moved-rack case with the map and the truth attached (t008_study.run_moved_case)."""
    holder = {}
    new_job = t8.new_job

    def monitored(cell__, cond, extra_shift=None):
        job = new_job(cell__, cond, extra_shift)
        truth = Truth(cell__, specs[0])
        mon = Monitor(cell__, job, specs, truth, seed=stream_seed(seed_base, 15, index))
        job.ex.on_step.append(mon)
        holder.update(job=job, mon=mon, truth=truth, w0=time.perf_counter())
        close = job.close

        def closing():
            holder["rec"] = finish(cell__, job, mon, truth, "moved", index, [], [], holder["w0"])
            close()
        job.close = closing
        return job
    t8.new_job = monitored
    try:
        row = t8.run_moved_case(cell_, seed_base, index)
    finally:
        t8.new_job = new_job
    rec = holder["rec"]
    rec["job"] = [{k: t.get(k) for k in ("tube", "outcome", "placed_at", "seated", "class")}
                  for t in row.get("transfers", [])]
    rec["moved_case"] = {k: row.get(k) for k in ("params", "class", "moved_at_s", "relocations", "error")}
    p = row.get("params", {})
    if p.get("centre_m"):
        rec["actions"] = [{"action": "move", "name": p["rack"], "rack_type": cfg.RACKS[p["rack"]][0].name,
                           "t": row.get("moved_at_s"), "to": p["centre_m"], "yaw": math.radians(p["yaw_deg"]),
                           "expect": "rack_moved"}]
    return rec


def parse_jobs(s):
    out = []
    for part in s.split(","):
        if ":" in part:
            kind, rng_ = part.split(":")
        else:
            rng_ = part
        if "-" in rng_:
            a, b = (int(v) for v in rng_.split("-"))
            out += [(kind, i) for i in range(a, b + 1)]
        else:
            out.append((kind, int(rng_)))
    return out


def main():
    args = sys.argv[1:]

    def opt(name, default, cast=int):
        if name in args:
            k = args.index(name)
            v = cast(args[k + 1])
            del args[k:k + 2]
            return v
        return default
    official = "--official" in args          # T046: an official run from a registered protocol (benchmark/runs/)
    if official:
        args.remove("--official")
    seed_base = opt("--seed-base", SEED_BASE)
    jobs = parse_jobs(opt("--jobs", "clean:0", str))
    fps = opt("--fps", 30.0, float)
    camera = opt("--camera", "ideal", str)
    global AGENT
    AGENT = opt("--agent", "v4", str)
    if os.environ.get("OMP_NUM_THREADS"):      # a shared machine: the classifier's threads as the environment's
        import torch
        import agent_id_v5
        torch.set_num_threads(int(os.environ["OMP_NUM_THREADS"]))
        agent_id.TORCH_THREADS = agent_id_v5.TORCH_THREADS = int(os.environ["OMP_NUM_THREADS"])   # their loaders'
    if AGENT not in ("v4", "v5"):
        sys.exit("--agent is v4 or v5")
    if camera not in ("ideal", "d455", "d455-1"):
        sys.exit("--camera is ideal (step 2), d455 (overhead and corner D455) or d455-1 (the overhead D455 alone)")
    if len(args) != 1:
        sys.exit(__doc__)
    if seed_base in set(t8.STUDIES.values()):
        sys.exit(f"seed base {seed_base} belongs to a registered study: development checks use their own")
    out = Path(args[0]).resolve()
    if official:
        if (ROOT / "benchmark" / "runs") not in out.parents:
            sys.exit("--official output goes in a run directory under benchmark/runs/")
        if seed_base == SEED_BASE:
            sys.exit(f"seed base {seed_base} is T033's development base: refused with --official")
    elif ROOT in out.parents or out == ROOT:
        sys.exit("development output goes outside the repository (for example /tmp/mas_pi_dev/T033/)")
    out.mkdir(parents=True, exist_ok=True)
    t8.apply_study("V2")
    cfg.RACK_MARK = vision.MARK_CORNERS_EXCLUDED = True       # marked racks (D61); t7.AGENT_ID stays off
    t2.build_cell = build_cell_with_extras
    if camera != "ideal":       # the D455 cameras exist in the model only when enabled before it is built
        cfg.D455_OVERHEAD_ENABLED = True
        cfg.D455_CORNER_ENABLED = camera == "d455"
    cell_ = GravCell(out)
    cell_.planner = Planner(cell_.model, cfg.PINCH_SITE, cfg.ARM_JOINTS, PLAN_MARGIN)
    cell_.nominal_body_pos = cell_.model.body_pos.copy()
    check_gripper_calibration(cell_)
    measure_open_grip(cell_)
    if camera == "ideal":
        specs = [cs.overhead_spec(fps=fps)]
    else:
        specs = [cs.d455_overhead_spec(fps=fps)] + ([cs.d455_second_spec(fps=fps)] if camera == "d455" else [])
    for kind, i in jobs:
        w0 = time.perf_counter()
        try:
            rec = run_moved(cell_, specs, seed_base, i) if kind == "moved" else run_job(cell_, specs, seed_base, kind, i,
                                                                                         out)
        except Exception as exc:  # noqa: BLE001
            import traceback
            rec = {"kind": kind, "index": i, "error": f"{type(exc).__name__}: {exc}",
                   "trace": traceback.format_exc()[-2000:]}
        rec["seed_base"], rec["fps"], rec["camera"], rec["agent"] = seed_base, specs[0].fps, camera, AGENT
        rec["cameras"] = [{"name": s_.name, "noise": s_.noise, "size": list(s_.size), "latency_s": s_.latency_s}
                          for s_ in specs]
        (out / f"{kind}_{i}.json").write_text(json.dumps(rec, default=float))
        n_ev = {}
        for e in rec.get("events", []):
            n_ev[e["kind"]] = n_ev.get(e["kind"], 0) + 1
        print(f"{kind} {i}: {rec.get('error') or ''} sim {rec.get('sim_s')} s, frames {rec.get('frames')}, "
              f"events {n_ev}, wall {time.perf_counter() - w0:.0f} s", flush=True)


if __name__ == "__main__":
    main()
