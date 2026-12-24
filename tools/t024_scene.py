"""T024 (D57, D61): randomised scenes for the AI agent, from one seed each.

A scene is the cell's table, robot and overhead camera with a random set of marked racks (any of the five types),
placed anywhere in the work area and turned (often by a half turn), filled at random with their objects (any fill),
some objects in the wrong kind of slot, and objects lying or standing on the table outside the racks, including
unexpected ones. The robot's arm takes a random shoulder pan; the two lights vary within the cell's settings.

  draw(seed)            -> scene dict (pure: only the seed's generator; no simulator)
  build(scene)          -> Scene: model and data after the objects have settled, and the truth
  Scene.render()        -> rgb, depth, segmentation (geom ids) from the overhead camera rack_rgbd

Truth (labels and scoring only; never an input of the agent): each object's class, pose, place (rack and slot, or the
table), whether it is out of place and why, and how much of it the camera sees; each rack's type, pose and whether it
is turned. Usage (examples and a load check):
  .venv/bin/python tools/t024_scene.py <out dir> --seeds 0-3 [--split train]
"""
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "sim"), str(ROOT / "controller"), str(ROOT / "supervisor"), str(ROOT / "tools")]

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

import cell_config as cfg  # noqa: E402
import cell  # noqa: E402
import labware as lw  # noqa: E402

# Seed bases per split (T024 development). A scene's generator is seeded from (split base, index).
SPLITS = {"train": 24_100_000, "val": 24_200_000, "test": 24_300_000, "test2": 24_400_000, "stress": 24_500_000,
          "stress2": 24_600_000,
          # T029 development (the rack check): never used before 10 December 2026
          "dev3": 24_900_000,
          # T029 (registered, benchmark/protocols/T029-protocol.md): never used in development
          "t029": 25_000_000, "t029_stress": 25_100_000,
          # T028 (registered, benchmark/protocols/T028-protocol.md): never used in development
          "official": 24_700_000, "official_stress": 24_800_000}

WORK_X, WORK_Y = (-0.66, 0.66), (-0.72, 0.72)
BASE_CLEAR_M = 0.27         # every rack corner and free object this far from the arm's base axis
RACK_CLEAR_M = 0.06         # rack footprints this far apart
FREE_CLEAR_M = 0.04         # free objects this far from racks and from each other
IMAGE_MARGIN_PX = 12
ON_TABLE_M = 0.77           # every footprint corner within this of the table's centre lines (the table's half size: 0.80)
RACK_COUNT_P = {2: 0.25, 3: 0.40, 4: 0.35}
RACK_TYPE_P = {"rack15": 0.28, "rack50": 0.26, "rackC2": 0.18, "rackB100": 0.14, "rackB250": 0.14}
YAW_NOMINAL_P = {0.0: 0.40, 180.0: 0.30, 90.0: 0.15, 270.0: 0.15}
YAW_NOISE_DEG = 8.0
TURNED_ABOVE_DEG = 20.0     # a rack is "turned" when its yaw is more than this from 0
WRONG_SLOT_P = {0: 0.25, 1: 0.40, 2: 0.35}
WRONG_FITS = {"rack15": ("cryovial",), "rack50": ("cryovial", "tube15"), "rackB250": ("bottle100", "cryovial"),
              "rackB100": ("cryovial",), "rackC2": ()}
FREE_COUNT_P = {0: 0.10, 1: 0.22, 2: 0.30, 3: 0.22, 4: 0.16}
FREE_CLASS_P = {"tube15": 0.22, "tube50": 0.18, "cryovial": 0.16, "bottle100": 0.10, "bottle250": 0.10, "other": 0.24}
STAND_P = 0.4               # a free object that can stand (bottles, cryovials, others) stands with this probability
TUBE_STAND_P = 0.15         # a conical tube cannot stand on a real table, but the simulated one can (its tip is a
                            # cylinder; the cell's "missing tube" fault stands it on the table): a few stand
CAP_COLOURS = ((0.95, 0.45, 0.10, 1), (0.93, 0.93, 0.93, 1), (0.15, 0.35, 0.85, 1), (0.85, 0.15, 0.15, 1),
               (0.95, 0.85, 0.15, 1), (0.20, 0.65, 0.30, 1), (0.55, 0.25, 0.70, 1))
LIQUIDS = ((0.92, 0.35, 0.60, 0.85), (0.95, 0.80, 0.20, 0.85), (0.30, 0.55, 0.95, 0.85), (0.85, 0.90, 0.95, 0.6),
           (0.80, 0.20, 0.15, 0.85))
OTHER_RGBA = ((0.20, 0.20, 0.22, 1), (0.85, 0.85, 0.80, 1), (0.30, 0.45, 0.75, 1), (0.75, 0.55, 0.30, 1),
              (0.60, 0.75, 0.55, 1), (0.90, 0.30, 0.30, 1))
SETTLE_S, SETTLE_MAX_S = 0.4, 1.2
VISIBLE_MIN_PX = 6          # truth: an object with fewer visible pixels is "hidden" (not scored)


def _pick(rng, table):
    keys = list(table)
    return keys[int(rng.choice(len(keys), p=np.array(list(table.values())) / sum(table.values())))]


def _rect(centre, yaw, size, grow=0.0):
    c, s = math.cos(yaw), math.sin(yaw)
    w, d = size[0] / 2 + grow, size[1] / 2 + grow
    return np.array([[centre[0] + c * x - s * y, centre[1] + s * x + c * y] for x, y in
                     ((-w, -d), (w, -d), (w, d), (-w, d))])


def _overlap(a, b):
    for poly in (a, b):
        for k in range(4):
            e = poly[(k + 1) % 4] - poly[k]
            n = np.array([-e[1], e[0]])
            pa, pb = a @ n, b @ n
            if pa.max() < pb.min() or pb.max() < pa.min():
                return False
    return True


def _seg_dist(p, a, b):
    ab = b - a
    t = np.clip((p - a) @ ab / (ab @ ab), 0, 1)
    return float(np.linalg.norm(p - (a + t * ab)))


def _rect_origin_dist(poly):
    """Distance from the arm's base axis (the origin) to a convex quadrilateral (0 inside)."""
    cr = [float((poly[(k + 1) % 4] - poly[k])[0] * -poly[k][1] - (poly[(k + 1) % 4] - poly[k])[1] * -poly[k][0]) for k in range(4)]
    if all(c >= 0 for c in cr) or all(c <= 0 for c in cr):
        return 0.0
    return min(_seg_dist(np.zeros(2), poly[k], poly[(k + 1) % 4]) for k in range(4))


class CameraModel:
    """The overhead camera's fixed pose and intrinsics, from the cell model (the calibrated mount)."""

    def __init__(self):
        m = cell.build_spec(racks={})[0].compile()
        d = mujoco.MjData(m)
        mujoco.mj_forward(m, d)
        self.m, self.d = m, d
        table = m.body("table").id
        self.robot_geoms = [g for g in range(m.ngeom) if m.geom_bodyid[g] not in (0, table)]
        cid = m.camera(cfg.SUPERVISOR_CAMERA[0]).id
        self.w, self.h = cfg.SUPERVISOR_CAMERA[4]
        self.f = (self.h / 2) / math.tan(math.radians(m.cam_fovy[cid]) / 2)
        self.cx, self.cy = (self.w - 1) / 2, (self.h - 1) / 2
        self.pos, self.rot = d.cam_xpos[cid].copy(), d.cam_xmat[cid].reshape(3, 3).copy()

    def project(self, p):
        c = self.rot.T @ (np.asarray(p, float) - self.pos)
        return self.cx + self.f * c[0] / -c[2], self.cy - self.f * c[1] / -c[2]

    def arm_discs(self, pan):
        """The arm at HOME turned to this shoulder pan: each robot geom's bounding sphere (centre, radius)."""
        m, d = self.m, self.d
        q = np.array(cfg.HOME, float)
        q[0] = pan
        for k, j in enumerate(cfg.ARM_JOINTS):
            d.qpos[m.joint(j).qposadr[0]] = q[k]
        mujoco.mj_kinematics(m, d)
        return np.array([d.geom_xpos[g] for g in self.robot_geoms]), m.geom_rbound[self.robot_geoms].copy()

    def hidden_by_arm(self, pts, z, discs):
        """Whether any of the points (x, y) at height z is hidden from the camera by the arm (its bounding spheres)."""
        cen, rad = discs
        P = np.column_stack([np.asarray(pts, float), np.full(len(pts), z)])
        dirs = P - self.pos
        L = np.linalg.norm(dirs, axis=1)
        u = dirs / L[:, None]
        rel = cen[None, :, :] - self.pos                                  # (1, G, 3)
        t = np.clip(np.einsum("ngk,nk->ng", np.broadcast_to(rel, (len(P),) + rel.shape[1:]), u), 0, L[:, None])
        closest = self.pos + t[..., None] * u[:, None, :]
        dist = np.linalg.norm(closest - cen[None], axis=2)
        return bool((dist < rad[None]).any())

    def inside(self, pts, z, margin=IMAGE_MARGIN_PX):
        for x, y in pts:
            u, v = self.project([x, y, z])
            if not (margin <= u < self.w - margin and margin <= v < self.h - margin):
                return False
        return True


_CAM = None


def camera_model():
    global _CAM
    if _CAM is None:
        _CAM = CameraModel()
    return _CAM


def draw(seed, split="train", index=None):
    """The scene for one seed: every random choice, nothing simulated. index: the scene's number in its split."""
    rng = np.random.default_rng(seed)
    cam = camera_model()
    racks, rects = [], []
    arm_pan = float(rng.uniform(-math.pi, math.pi))
    discs = cam.arm_discs(arm_pan)
    n_racks = _pick(rng, RACK_COUNT_P)
    for k in range(n_racks):
        rtype = _pick(rng, RACK_TYPE_P)
        rt = lw.RACK_TYPES[rtype]
        yaw_nom = _pick(rng, YAW_NOMINAL_P)
        yaw = math.radians(yaw_nom + float(rng.uniform(-YAW_NOISE_DEG, YAW_NOISE_DEG)))
        for _ in range(300):
            c = (float(rng.uniform(*WORK_X)), float(rng.uniform(*WORK_Y)))
            poly = _rect(c, yaw, rt.size_xy)
            if _rect_origin_dist(poly) < BASE_CLEAR_M or not cam.inside(poly, rt.grid_z) or np.abs(poly).max() > ON_TABLE_M:
                continue
            if cam.hidden_by_arm(_footprint_samples(c, yaw, rt.size_xy), rt.grid_z + 0.08, discs):
                continue
            if any(_overlap(_rect(c, yaw, rt.size_xy, RACK_CLEAR_M), r) for r in rects):
                continue
            break
        else:
            continue
        rects.append(poly)
        yaw_w = (math.degrees(yaw) + 180) % 360 - 180
        racks.append({"name": f"rack{k}", "type": rtype, "centre": [round(c[0], 5), round(c[1], 5)],
                      "yaw": round(yaw, 6), "yaw_nominal_deg": yaw_nom, "turned": abs(yaw_w) > TURNED_ABOVE_DEG,
                      "half_turn": yaw_nom == 180.0})
    objects = []
    for r in racks:
        rt = lw.RACK_TYPES[r["type"]]
        p_occ = float(rng.uniform(0.2, 0.9))
        for i in range(rt.nx):
            for j in range(rt.ny):
                if rng.random() < p_occ:
                    objects.append({"where": "rack", "rack": r["name"], "slot": [i, j],
                                    "class": lw.RACK_EXPECTS[r["type"]]})
    n_wrong = _pick(rng, WRONG_SLOT_P)
    for _ in range(n_wrong):
        cand = [r for r in racks if WRONG_FITS[r["type"]]]
        if not cand:
            break
        r = cand[int(rng.integers(len(cand)))]
        rt = lw.RACK_TYPES[r["type"]]
        slot = [int(rng.integers(rt.nx)), int(rng.integers(rt.ny))]
        objects = [o for o in objects if not (o.get("rack") == r["name"] and o["slot"] == slot)]
        fits = WRONG_FITS[r["type"]]
        objects.append({"where": "rack", "rack": r["name"], "slot": slot, "class": fits[int(rng.integers(len(fits)))]})
    free_rects = []
    for _ in range(_pick(rng, FREE_COUNT_P)):
        cls = _pick(rng, FREE_CLASS_P)
        o = {"where": "table", "class": cls}
        if cls == "other":
            shape = "box" if rng.random() < 0.6 else "cylinder"
            while True:
                if shape == "box":
                    size = sorted(rng.uniform(0.008, 0.07, 3).tolist(), reverse=True)
                    dims = (2 * size[0], 2 * size[1])
                    break
                size = [float(rng.uniform(0.004, 0.05)), float(rng.uniform(0.01, 0.10))]
                od, ln = 2 * size[0], 2 * size[1]
                # an unexpected cylinder must not look like one of the classes (od and length both within 20 %)
                if all(not (abs(od - it.od) < 0.2 * it.od and abs(ln - it.length) < 0.2 * it.length)
                       for it in lw.ITEMS.values()):
                    dims = (max(od, ln), od)
                    break
            o.update(shape=shape, size=[round(s, 5) for s in size],
                     rgba=list(OTHER_RGBA[int(rng.integers(len(OTHER_RGBA)))]))
            o["pose"] = "standing" if rng.random() < STAND_P else "lying"
        else:
            it = lw.ITEMS[cls]
            o["pose"] = "standing" if rng.random() < (STAND_P if it.standable else TUBE_STAND_P) else "lying"
            dims = (it.length, it.od)
        foot = (dims[1], dims[1]) if (o["pose"] == "standing" and cls != "other") else dims
        if cls == "other" and o["pose"] == "standing":
            foot = (dims[0], dims[1]) if o["shape"] == "box" else (o["size"][0] * 2, o["size"][0] * 2)
        yaw = float(rng.uniform(-math.pi, math.pi))
        for _ in range(300):
            c = (float(rng.uniform(*WORK_X)), float(rng.uniform(*WORK_Y)))
            poly = _rect(c, yaw, foot)
            if _rect_origin_dist(poly) < BASE_CLEAR_M or not cam.inside(poly, 0.0, 20) or np.abs(poly).max() > ON_TABLE_M:
                continue
            if cam.hidden_by_arm(_footprint_samples(c, yaw, foot), 0.0, discs):
                continue
            if any(_overlap(_rect(c, yaw, foot, FREE_CLEAR_M), r) for r in rects + free_rects):
                continue
            break
        else:
            continue
        free_rects.append(poly)
        o.update(xy=[round(c[0], 5), round(c[1], 5)], yaw=round(yaw, 5))
        objects.append(o)
    for k, o in enumerate(objects):
        o["name"] = f"obj{k}"
        o["fill"] = float(rng.choice((0.0, 0.25, 0.5, 0.75, 1.0)))
        o["cap_rgba"] = list(CAP_COLOURS[int(rng.integers(len(CAP_COLOURS)))])
        o["liquid_rgba"] = list(LIQUIDS[int(rng.integers(len(LIQUIDS)))])
        o["play"] = [round(float(x), 5) for x in rng.uniform(-0.001, 0.001, 2)]
    lights = {"scale": [round(float(x), 3) for x in rng.uniform(0.8, 1.2, 2)],
              "shift": [round(float(x), 3) for x in rng.uniform(-0.25, 0.25, 6)]}
    return {"seed": int(seed), "split": split, "index": index, "racks": racks, "objects": objects,
            "arm_pan": round(arm_pan, 6), "lights": lights}


def _footprint_samples(c, yaw, size, n=5):
    """Points over a rectangle (a 5 x 5 grid, corners included)."""
    loc = np.array([(x, y) for x in np.linspace(-size[0] / 2, size[0] / 2, n) for y in np.linspace(-size[1] / 2, size[1] / 2, n)])
    return loc @ np.array([[math.cos(yaw), math.sin(yaw)], [-math.sin(yaw), math.cos(yaw)]]) + np.asarray(c)


def _quat_z(yaw):
    q = np.zeros(4)
    mujoco.mju_axisAngle2Quat(q, np.array([0.0, 0.0, 1.0]), yaw)
    return q


def _lying_quat(yaw):
    """Axis horizontal, along the world direction yaw."""
    q_lay = np.zeros(4)
    mujoco.mju_axisAngle2Quat(q_lay, np.array([0.0, 1.0, 0.0]), math.pi / 2)    # z -> x
    out = np.zeros(4)
    mujoco.mju_mulQuat(out, _quat_z(yaw), q_lay)
    return out


def rack_slot_xy(rack, i, j):
    rt = lw.RACK_TYPES[rack["type"]]
    lx, ly = cell.slot_xy(rt, (0.0, 0.0), i, j)
    c, s = math.cos(rack["yaw"]), math.sin(rack["yaw"])
    return rack["centre"][0] + c * lx - s * ly, rack["centre"][1] + s * lx + c * ly


class Scene:
    def __init__(self, scene, mark=True):
        self.scene = scene
        cfg_mark = cfg.RACK_MARK
        cfg.RACK_MARK = mark               # T024: every rack in these scenes carries the A1 mark (D61); mark=False only
                                           # for the check that an unmarked rack is never read
        try:
            spec, _ = cell.build_spec(racks={})
            world = spec.worldbody
            racks = {r["name"]: r for r in scene["racks"]}
            for r in scene["racks"]:
                body = cell._add_rack(world, r["name"], lw.RACK_TYPES[r["type"]], r["centre"])
                body.quat = list(_quat_z(r["yaw"]))
            for o in scene["objects"]:
                if o["class"] == "other":
                    size = o["size"]
                    half_h = size[2] if o["shape"] == "box" else size[1]
                    if o["pose"] == "standing":
                        pos, quat = [*o["xy"], half_h + 0.001], _quat_z(o["yaw"])
                    else:
                        rad = size[1] if o["shape"] == "box" else size[0]
                        pos = [*o["xy"], (size[2] if o["shape"] == "box" else rad) + 0.001]
                        quat = _quat_z(o["yaw"]) if o["shape"] == "box" else _lying_quat(o["yaw"])
                    lw.add_other(world, o["name"], o["shape"], size, pos, quat, o["rgba"])
                    continue
                it = lw.ITEMS[o["class"]]
                if o["where"] == "rack":
                    r = racks[o["rack"]]
                    rt = lw.RACK_TYPES[r["type"]]
                    x, y = rack_slot_xy(r, *o["slot"])
                    pos, quat = [x + o["play"][0], y + o["play"][1], rt.base_t + 0.0005], _quat_z(o["yaw"] if "yaw" in o else 0.0)
                elif o["pose"] == "standing":
                    pos, quat = [*o["xy"], 0.0005], _quat_z(o["yaw"])
                else:
                    # lying: the axis horizontal at the largest radius; the base end at xy - half the length
                    ax = np.array([math.cos(o["yaw"]), math.sin(o["yaw"])])
                    base = np.asarray(o["xy"]) - ax * it.length / 2
                    pos, quat = [base[0], base[1], it.od / 2 + 0.001], _lying_quat(o["yaw"])
                lw.add_item(world, o["name"], it, pos, quat, o["fill"], o["cap_rgba"], o["liquid_rgba"])
            self.model = spec.compile()
        finally:
            cfg.RACK_MARK = cfg_mark
        m = self.model
        self.data = d = mujoco.MjData(m)
        li = scene["lights"]
        for k in range(min(2, m.nlight)):
            m.light_diffuse[k] *= li["scale"][k]
            m.light_pos[k] += np.array(li["shift"][3 * k:3 * k + 3])
        self.arm_adr = [m.joint(j).qposadr[0] for j in cfg.ARM_JOINTS]
        self.arm_q = np.array(cfg.HOME, float)
        self.arm_q[0] = scene["arm_pan"]
        self.obj_body = {o["name"]: m.body(o["name"]).id for o in scene["objects"]}
        self.rack_body = {r["name"]: m.body(r["name"]).id for r in scene["racks"]}
        self._settle()

    def _hold_arm(self):
        d = self.data
        d.qpos[self.arm_adr] = self.arm_q
        d.qvel[[self.model.jnt_dofadr[self.model.joint(j).id] for j in cfg.ARM_JOINTS]] = 0.0

    def _settle(self):
        m, d = self.model, self.data
        self._hold_arm()
        mujoco.mj_forward(m, d)
        dofs = [m.jnt_dofadr[m.body_jntadr[b]] for b in self.obj_body.values()]
        t_end = SETTLE_S
        while True:
            while d.time < t_end:
                mujoco.mj_step(m, d)
                self._hold_arm()
            speed = max((float(np.linalg.norm(d.qvel[a:a + 3])) for a in dofs), default=0.0)
            if speed < 0.005 or t_end >= SETTLE_MAX_S:
                break
            t_end += 0.2
        self.settle_speed = speed
        mujoco.mj_forward(m, d)

    def render(self, renderer=None):
        """RGB (H, W, 3) uint8, depth (H, W) float32 metres, segmentation (H, W) geom id (-1: none)."""
        m, d = self.model, self.data
        own = renderer is None
        w, h = cfg.SUPERVISOR_CAMERA[4]
        r = renderer or mujoco.Renderer(m, height=h, width=w)
        cam = cfg.SUPERVISOR_CAMERA[0]
        r.update_scene(d, camera=cam)
        rgb = r.render().copy()
        r.enable_depth_rendering()
        r.update_scene(d, camera=cam)
        depth = r.render().copy()
        r.disable_depth_rendering()
        r.enable_segmentation_rendering()
        r.update_scene(d, camera=cam)
        seg = r.render().copy()
        r.disable_segmentation_rendering()
        if own:
            r.close()
        segid = np.where(seg[..., 1] == int(mujoco.mjtObj.mjOBJ_GEOM), seg[..., 0], -1).astype(np.int32)
        return rgb, depth.astype(np.float32), segid

    def truth(self, segid=None):
        """Labels and scoring only. Objects: class, final pose, place, out of place (and why), visible pixels."""
        m, d, sc = self.model, self.data, self.scene
        racks = {r["name"]: r for r in sc["racks"]}
        vis = {}
        if segid is not None:
            body_of = m.geom_bodyid[np.clip(segid, 0, None)]
            body_of = np.where(segid >= 0, body_of, -1)
            ids, counts = np.unique(body_of, return_counts=True)
            vis = dict(zip(ids.tolist(), counts.tolist()))
        out = []
        for o in sc["objects"]:
            b = self.obj_body[o["name"]]
            pos = d.xpos[b].copy()
            axis = d.xmat[b].reshape(3, 3)[:, 2]
            it = lw.ITEMS.get(o["class"])
            length = it.length if it else (2 * o["size"][2] if o["shape"] == "box" else 2 * o["size"][1])
            centre = pos + axis * length / 2 if it else pos
            pose = "standing" if axis[2] > 0.9 else "lying" if abs(axis[2]) < 0.35 else "tilted"
            if o["class"] == "other":
                pose = o["pose"]
            rec = {"name": o["name"], "class": o["class"], "pose": pose, "xyz": [round(float(x), 5) for x in pos],
                   "centre": [round(float(x), 5) for x in centre], "visible_px": int(vis.get(b, 0)),
                   "fill": o["fill"]}
            if o["where"] == "rack":
                r = racks[o["rack"]]
                rt = lw.RACK_TYPES[r["type"]]
                sx, sy = rack_slot_xy(r, *o["slot"])
                inside = math.hypot(pos[0] - sx, pos[1] - sy) < rt.hole / 2 + 0.003 and pos[2] < 0.02
                expected = lw.RACK_EXPECTS[r["type"]]
                rec.update(where="rack" if inside else "fallen", rack=o["rack"], rack_type=r["type"],
                           slot=o["slot"], slot_xy=[round(sx, 5), round(sy, 5)], expected=expected)
                if not inside:
                    rec.update(out_of_place=True, reason="fell out of its slot")
                elif o["class"] != expected:
                    rec.update(out_of_place=True, reason=f"{o['class']} in a {expected} slot")
                else:
                    rec.update(out_of_place=False)
            else:
                rec.update(where="table", out_of_place=True,
                           reason="unexpected object on the table" if o["class"] == "other"
                           else f"{o['class']} {pose} on the table")
            rec["hidden"] = rec["visible_px"] < VISIBLE_MIN_PX
            out.append(rec)
        rk = []
        for r in sc["racks"]:
            b = self.rack_body[r["name"]]
            rq = d.xmat[b].reshape(3, 3)
            rk.append({**r, "yaw_true": round(math.atan2(rq[1, 0], rq[0, 0]), 6),
                       "centre_true": [round(float(x), 5) for x in d.xpos[b][:2]],
                       "visible_px": int(vis.get(b, 0))})
        return {"objects": out, "racks": rk, "settle_speed": round(self.settle_speed, 5)}


def parse_seeds(s):
    out = []
    for part in s.split(","):
        a, _, b = part.partition("-")
        out += list(range(int(a), int(b) + 1)) if b else [int(a)]
    return out


def main():
    from PIL import Image
    args = sys.argv[1:]
    out = Path(args[0])
    out.mkdir(parents=True, exist_ok=True)
    split = args[args.index("--split") + 1] if "--split" in args else "train"
    seeds = parse_seeds(args[args.index("--seeds") + 1]) if "--seeds" in args else [0]
    for i in seeds:
        sc = draw(SPLITS[split] + i, split, i)
        s = Scene(sc)
        rgb, depth, seg = s.render()
        t = s.truth(seg)
        Image.fromarray(rgb).save(out / f"{split}_{i:04d}.png")
        (out / f"{split}_{i:04d}.json").write_text(json.dumps({"scene": sc, "truth": t}, indent=1))
        oop = sum(o["out_of_place"] for o in t["objects"])
        print(f"{split} {i}: {len(sc['racks'])} racks, {len(t['objects'])} objects, {oop} out of place, "
              f"hidden {sum(o['hidden'] for o in t['objects'])}, settle {t['settle_speed']}")


if __name__ == "__main__":
    main()
