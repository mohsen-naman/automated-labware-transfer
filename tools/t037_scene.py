"""T037 (D71): randomised scenes for the AI agent v5, from one seed each. Extends the T024 scenes (tools/t024_scene.py,
imported, unchanged):
  - the holders are the cell's real ones: the tube racks (rack15, rack50), the Alpaqua A000280-grid cryovial rack
    (rackSBS24, alternate rows used, D70) and the two bottle locating plates (plateB100, plateB250, D67), each with its
    A1 mark (the tube racks' raised L; the new holders' side tab, sim/cell.py side_mark_box);
  - the objects are the named products: 15 and 50 mL tubes, the Corning 430659 cryovial, the DURAN GL 45 100 and
    250 mL bottles (glass: their clear geoms carry "glass" in their name, so the D455 model treats them as glass), and
    unexpected objects;
  - the cameras are the two D455s (sim/camera_stream.py, noise "d455", 1280 x 720): the overhead d455_overhead and the
    corner d455_corner;
  - the arm is in the view far more often (the R4 gap): ARM_MODE_P draws, per scene, "home" (the T024 draw: HOME turned
    to a random pan, nothing placed under the arm), "over" (HOME turned so that the arm hides 10 to 70 % of one holder
    from the overhead camera) or "reach" (the pinch lowered over a holder position, 4 to 20 cm above its top, by IK).

  draw(seed, split, index) -> scene dict (pure: the seed's generator and fixed geometry; no simulation)
  Scene(scene)             -> model and data after the objects have settled
  Scene.frames(k, seed)    -> the two D455 cameras' frames (k each, as the stream gives them)
  Scene.ideal()            -> per camera: exact rgb, depth, segmentation, and segmentation without the robot
  Scene.truth(ideal)       -> labels and scoring only

Truth (labels and scoring only; never an input of the agent): each object's class, pose, place (holder and position,
or the table), whether it is out of place and why, its visible pixels per camera and the share of it the arm hides
per camera; each holder's type, true pose, visible pixels and arm-hidden share per camera.

Seeds: development splits only (SPLITS); the registered splits of T028 and T029 (tools/t024_scene.py) are other bases,
and any split not in SPLITS is refused. Usage (examples with truth overlays):
  .venv/bin/python tools/t037_scene.py <out dir> --split dev --seeds 0-3 [--k 1]
"""
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "sim"), str(ROOT / "controller"), str(ROOT / "supervisor"), str(ROOT / "tools")]

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

import camera_stream as cs  # noqa: E402
import cell  # noqa: E402
import cell_config as cfg  # noqa: E402
import labware as lw  # noqa: E402
import t024_scene as ts  # noqa: E402

# Development seed bases (T037). Never used before 10 December 2026; registered splits come later, from the protocol.
SPLITS = {"dev": 37_100_000,        # step 1: scene examples, finder and mark measurements, the camera choice
          "train": 37_200_000, "val": 37_300_000,     # step 2: dataset
          "test": 37_400_000}       # step 2: held-out development evaluation, v4 against v5

HOLDERS = {"rack15": cfg.RACK_15, "rack50": cfg.RACK_50, "rackSBS24": lw.RACK_SBS24, "plateB100": lw.PLATE_B100,
           "plateB250": lw.PLATE_B250}
EXPECTS = {"rack15": "tube15", "rack50": "tube50", "rackSBS24": "cryovial", "plateB100": "bottle100",
           "plateB250": "bottle250"}
ITEMS = {"tube15": lw.TUBE15, "tube50": lw.TUBE50, "cryovial": lw.CORNING_430659, "bottle100": lw.DURAN_GL45_100,
         "bottle250": lw.DURAN_GL45_250}
HOLDER_P = {"rack15": 0.24, "rack50": 0.22, "rackSBS24": 0.22, "plateB100": 0.16, "plateB250": 0.16}
HOLDER_COUNT_P = {2: 0.30, 3: 0.45, 4: 0.25}
ARM_MODE_P = {"home": 0.40, "over": 0.35, "reach": 0.25}
WRONG_FITS = {"rack15": ("cryovial",), "rack50": ("cryovial", "tube15"), "rackSBS24": (),
              "plateB100": ("cryovial",), "plateB250": ("bottle100", "cryovial")}
NEAR_ARM_P = 0.5            # "over" and "reach": one more free object within NEAR_ARM_M of the arm's reach point
NEAR_ARM_M = 0.15
OCC_P = (0.2, 0.95)         # share of a holder's used positions filled
UNUSED_P = 0.35             # step 2 (Main Reviewer's decision e): an SBS rack gets 1 or 2 cryovials in positions its
                            # pattern leaves unused (rows B and D): out of place. Drawn from a second generator of the
                            # seed after everything else, so the rest of a scene is drawn as before
CAMERAS = ("d455_overhead", "d455_corner")


def _pick(rng, table):
    return ts._pick(rng, table)


class D455Model(ts.CameraModel):
    """The overhead D455's fixed pose and lens (its mount, sim/cell_config.D455_OVERHEAD), with T024's arm and image
    tests (CameraModel), for drawing scenes; the corner camera's projection for the overlays."""

    def __init__(self, mount=None, roll=None):
        import agent_id as ag
        m = cell.build_spec(racks={})[0].compile()
        d = mujoco.MjData(m)
        mujoco.mj_forward(m, d)
        self.m, self.d = m, d
        table = m.body("table").id
        self.robot_geoms = [g for g in range(m.ngeom) if m.geom_bodyid[g] not in (0, table)]
        name, pos, target, fovy, size = mount or cfg.D455_OVERHEAD
        cal = ag.CameraCalib.from_mount(pos, target, fovy, size, cfg.D455_OVERHEAD_ROLL_DEG if roll is None else roll)
        self.w, self.h = size
        self.f, self.cx, self.cy = cal.f, cal.cx, cal.cy
        self.pos, self.rot = cal.pos, cal.rot
        self._ik = None

    def arm_q(self, pan):
        q = np.array(cfg.HOME, float)
        q[0] = pan
        return q

    def arm_discs_q(self, q):
        m, d = self.m, self.d
        for k, j in enumerate(cfg.ARM_JOINTS):
            d.qpos[m.joint(j).qposadr[0]] = q[k]
        mujoco.mj_kinematics(m, d)
        return np.array([d.geom_xpos[g] for g in self.robot_geoms]), m.geom_rbound[self.robot_geoms].copy()

    def arm_discs(self, pan):
        return self.arm_discs_q(self.arm_q(pan))

    def reach(self, xyz, yaw):
        """The arm with its pinch at xyz pointing down, fingers closing along yaw (IK, the controller's solver): q or
        None."""
        from ik import ArmIK
        if self._ik is None:
            self._ik = ArmIK(self.m, cfg.PINCH_SITE, cfg.ARM_JOINTS)
        q, info = self._ik.solve_best(xyz, ArmIK.down_frame(yaw), cfg.HOME)
        return q if info["ok"] else None


_CAM = None


def camera_model():
    global _CAM
    if _CAM is None:
        _CAM = D455Model()
    return _CAM


def _hidden_share(cam, c, yaw, size, z, discs, n=7):
    pts = ts._footprint_samples(c, yaw, size, n=n)
    return float(np.mean([cam.hidden_by_arm([p], z, discs) for p in pts]))


def draw(seed, split="dev", index=None, full=()):
    """The scene for one seed: every random choice, nothing simulated. full: holder types whose every position is
    filled (an evaluation option, T033 step 3's full 15 mL rack; the random stream is the same, so the scene is the
    default one with the empty positions of those holders filled)."""
    rng = np.random.default_rng(seed)
    cam = camera_model()
    arm_mode = _pick(rng, ARM_MODE_P)
    pan = float(rng.uniform(-math.pi, math.pi))
    discs = cam.arm_discs(pan)
    holders, rects = [], []
    for k in range(_pick(rng, HOLDER_COUNT_P)):
        htype = _pick(rng, HOLDER_P)
        rt = HOLDERS[htype]
        yaw_nom = _pick(rng, ts.YAW_NOMINAL_P)
        yaw = math.radians(yaw_nom + float(rng.uniform(-ts.YAW_NOISE_DEG, ts.YAW_NOISE_DEG)))
        size = (rt.size_xy[0] + 2 * cell.side_mark_size(rt)[0], rt.size_xy[1]) if htype in cell.SIDE_MARK_TYPES else rt.size_xy
        for _ in range(300):
            c = (float(rng.uniform(*ts.WORK_X)), float(rng.uniform(*ts.WORK_Y)))
            poly = ts._rect(c, yaw, size)
            if (ts._rect_origin_dist(poly) < ts.BASE_CLEAR_M or not cam.inside(poly, rt.grid_z)
                    or np.abs(poly).max() > ts.ON_TABLE_M):
                continue
            if arm_mode == "home" and cam.hidden_by_arm(ts._footprint_samples(c, yaw, size), rt.grid_z + 0.08, discs):
                continue
            if any(ts._overlap(ts._rect(c, yaw, size, ts.RACK_CLEAR_M), r) for r in rects):
                continue
            break
        else:
            continue
        rects.append(poly)
        yaw_w = (math.degrees(yaw) + 180) % 360 - 180
        holders.append({"name": f"rack{k}", "type": htype, "centre": [round(c[0], 5), round(c[1], 5)],
                        "yaw": round(yaw, 6), "yaw_nominal_deg": yaw_nom, "turned": abs(yaw_w) > ts.TURNED_ABOVE_DEG,
                        "half_turn": yaw_nom == 180.0})
    # the arm
    arm = {"mode": arm_mode, "pan": round(pan, 6), "q": [round(float(x), 6) for x in cam.arm_q(pan)]}
    focus = None
    if arm_mode in ("over", "reach") and holders:
        h = holders[int(rng.integers(len(holders)))]
        rt = HOLDERS[h["type"]]
        if arm_mode == "reach":
            slots = cell.holder_slots(rt)
            i, j = slots[int(rng.integers(len(slots)))]
            x, y = _slot_xy(h, i, j)
            top = rt.base_t + ITEMS[EXPECTS[h["type"]]].length
            z = top + float(rng.uniform(0.04, 0.20))
            q = cam.reach((x, y, z), float(rng.uniform(-math.pi, math.pi)))
            if q is not None:
                arm.update(q=[round(float(v), 6) for v in q], target=[round(x, 5), round(y, 5), round(z, 5)],
                           holder=h["name"])
                focus = (x, y)
            else:
                arm["mode"] = arm_mode = "over"           # no IK solution: the arm over the holder instead
        if arm_mode == "over":
            best = None
            for p in np.radians(np.arange(-180, 180, 2.5)):
                frac = _hidden_share(cam, h["centre"], h["yaw"], rt.size_xy, rt.grid_z + 0.08, cam.arm_discs(p))
                if 0.1 <= frac <= 0.7 and (best is None or abs(frac - 0.4) < abs(best[1] - 0.4)):
                    best = (float(p), frac)
            if best is None:
                best = (math.atan2(h["centre"][1], h["centre"][0]), None)
            arm.update(pan=round(best[0], 6), q=[round(float(x), 6) for x in cam.arm_q(best[0])], holder=h["name"],
                       planned_hidden_share=None if best[1] is None else round(best[1], 3))
            focus = tuple(h["centre"])
    discs = cam.arm_discs_q(np.array(arm["q"]))
    objects = []
    for h in holders:
        rt = HOLDERS[h["type"]]
        p_occ = float(rng.uniform(*OCC_P))
        for i, j in cell.holder_slots(rt):
            if rng.random() < p_occ or h["type"] in full:
                objects.append({"where": "rack", "rack": h["name"], "slot": [i, j], "class": EXPECTS[h["type"]]})
    for _ in range(_pick(rng, ts.WRONG_SLOT_P)):
        cand = [h for h in holders if WRONG_FITS[h["type"]]]
        if not cand:
            break
        h = cand[int(rng.integers(len(cand)))]
        rt = HOLDERS[h["type"]]
        slots = cell.holder_slots(rt)
        slot = list(slots[int(rng.integers(len(slots)))])
        objects = [o for o in objects if not (o.get("rack") == h["name"] and o["slot"] == slot)]
        fits = WRONG_FITS[h["type"]]
        objects.append({"where": "rack", "rack": h["name"], "slot": slot, "class": fits[int(rng.integers(len(fits)))]})
    free_rects = []
    n_free = _pick(rng, ts.FREE_COUNT_P)
    near = focus is not None and rng.random() < NEAR_ARM_P
    for k in range(n_free + int(near)):
        at_arm = near and k == n_free
        cls = _pick(rng, ts.FREE_CLASS_P)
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
                if all(not (abs(od - it.od) < 0.2 * it.od and abs(ln - it.length) < 0.2 * it.length)
                       for it in ITEMS.values()):
                    dims = (max(od, ln), od)
                    break
            o.update(shape=shape, size=[round(s, 5) for s in size],
                     rgba=list(ts.OTHER_RGBA[int(rng.integers(len(ts.OTHER_RGBA)))]))
            o["pose"] = "standing" if rng.random() < ts.STAND_P else "lying"
        else:
            it = ITEMS[cls]
            o["pose"] = "standing" if rng.random() < (ts.STAND_P if it.standable else ts.TUBE_STAND_P) else "lying"
            dims = (it.length, it.od)
        foot = (dims[1], dims[1]) if (o["pose"] == "standing" and cls != "other") else dims
        if cls == "other" and o["pose"] == "standing":
            foot = (dims[0], dims[1]) if o["shape"] == "box" else (o["size"][0] * 2, o["size"][0] * 2)
        yaw = float(rng.uniform(-math.pi, math.pi))
        for _ in range(300):
            if at_arm:
                r, a = float(rng.uniform(0.0, NEAR_ARM_M)), float(rng.uniform(-math.pi, math.pi))
                c = (focus[0] + r * math.cos(a), focus[1] + r * math.sin(a))
            else:
                c = (float(rng.uniform(*ts.WORK_X)), float(rng.uniform(*ts.WORK_Y)))
            poly = ts._rect(c, yaw, foot)
            if ts._rect_origin_dist(poly) < ts.BASE_CLEAR_M or not cam.inside(poly, 0.0, 20) or np.abs(poly).max() > ts.ON_TABLE_M:
                continue
            if arm_mode == "home" and cam.hidden_by_arm(ts._footprint_samples(c, yaw, foot), 0.0, discs):
                continue
            if any(ts._overlap(ts._rect(c, yaw, foot, ts.FREE_CLEAR_M), r) for r in rects + free_rects):
                continue
            break
        else:
            continue
        free_rects.append(poly)
        o.update(xy=[round(c[0], 5), round(c[1], 5)], yaw=round(yaw, 5), near_arm=bool(at_arm))
        objects.append(o)
    for k, o in enumerate(objects):
        o["name"] = f"obj{k}" + ("_glass" if o["class"] in ("bottle100", "bottle250") else "")
        o["fill"] = float(rng.choice((0.0, 0.25, 0.5, 0.75, 1.0)))
        o["cap_rgba"] = list(ts.CAP_COLOURS[int(rng.integers(len(ts.CAP_COLOURS)))])
        o["liquid_rgba"] = list(ts.LIQUIDS[int(rng.integers(len(ts.LIQUIDS)))])
        o["play"] = [round(float(x), 5) for x in rng.uniform(-0.001, 0.001, 2)]
    lights = {"scale": [round(float(x), 3) for x in rng.uniform(0.8, 1.2, 2)],
              "shift": [round(float(x), 3) for x in rng.uniform(-0.25, 0.25, 6)]}
    rng2 = np.random.default_rng([seed, 37])
    for h in holders:
        rt = HOLDERS[h["type"]]
        if not hasattr(rt, "used") or rng2.random() >= UNUSED_P:
            continue
        free = [(i, j) for i in range(rt.nx) for j in range(rt.ny) if not rt.used(i, j)]
        for k in rng2.choice(len(free), size=int(rng2.integers(1, 3)), replace=False):
            o = {"where": "rack", "rack": h["name"], "slot": list(free[int(k)]), "class": "cryovial", "unused": True,
                 "name": f"obj{len(objects)}", "fill": float(rng2.choice((0.0, 0.25, 0.5, 0.75, 1.0))),
                 "cap_rgba": list(ts.CAP_COLOURS[int(rng2.integers(len(ts.CAP_COLOURS)))]),
                 "liquid_rgba": list(ts.LIQUIDS[int(rng2.integers(len(ts.LIQUIDS)))]),
                 "play": [round(float(x), 5) for x in rng2.uniform(-0.001, 0.001, 2)]}
            objects.append(o)
    out = {"seed": int(seed), "split": split, "index": index, "racks": holders, "objects": objects, "arm": arm,
           "lights": lights}
    if full:
        out["full"] = sorted(full)
    return out


def _slot_xy(h, i, j):
    rt = HOLDERS[h["type"]]
    lx, ly = cell.slot_xy(rt, (0.0, 0.0), i, j)
    c, s = math.cos(h["yaw"]), math.sin(h["yaw"])
    return h["centre"][0] + c * lx - s * ly, h["centre"][1] + s * lx + c * ly


class Scene:
    """A drawn scene built and settled. Marks on, both D455 cameras in the model."""

    def __init__(self, scene, mark=True):
        self.scene = scene
        saved = cfg.RACK_MARK, cfg.D455_OVERHEAD_ENABLED, cfg.D455_CORNER_ENABLED
        cfg.RACK_MARK, cfg.D455_OVERHEAD_ENABLED, cfg.D455_CORNER_ENABLED = mark, True, True
        try:
            spec, _ = cell.build_spec(racks={})
            world = spec.worldbody
            racks = {r["name"]: r for r in scene["racks"]}
            for r in scene["racks"]:
                body = cell.add_holder(world, r["name"], HOLDERS[r["type"]], r["centre"])
                body.quat = list(ts._quat_z(r["yaw"]))
            for o in scene["objects"]:
                if o["class"] == "other":
                    size = o["size"]
                    half_h = size[2] if o["shape"] == "box" else size[1]
                    if o["pose"] == "standing":
                        pos, quat = [*o["xy"], half_h + 0.001], ts._quat_z(o["yaw"])
                    else:
                        rad = size[1] if o["shape"] == "box" else size[0]
                        pos = [*o["xy"], (size[2] if o["shape"] == "box" else rad) + 0.001]
                        quat = ts._quat_z(o["yaw"]) if o["shape"] == "box" else ts._lying_quat(o["yaw"])
                    lw.add_other(world, o["name"], o["shape"], size, pos, quat, o["rgba"])
                    continue
                it = ITEMS[o["class"]]
                if o["where"] == "rack":
                    r = racks[o["rack"]]
                    rt = HOLDERS[r["type"]]
                    x, y = _slot_xy(r, *o["slot"])
                    pos, quat = [x + o["play"][0], y + o["play"][1], rt.base_t + 0.0005], ts._quat_z(0.0)
                elif o["pose"] == "standing":
                    pos, quat = [*o["xy"], 0.0005], ts._quat_z(o["yaw"])
                else:
                    ax = np.array([math.cos(o["yaw"]), math.sin(o["yaw"])])
                    base = np.asarray(o["xy"]) - ax * it.length / 2
                    pos, quat = [base[0], base[1], it.od / 2 + 0.001], ts._lying_quat(o["yaw"])
                lw.add_item(world, o["name"], it, pos, quat, o["fill"], o["cap_rgba"], o["liquid_rgba"],
                            visual_liquid=True)
            self.model = spec.compile()
        finally:
            cfg.RACK_MARK, cfg.D455_OVERHEAD_ENABLED, cfg.D455_CORNER_ENABLED = saved
        m = self.model
        self.data = d = mujoco.MjData(m)
        li = scene["lights"]
        for k in range(min(2, m.nlight)):
            m.light_diffuse[k] *= li["scale"][k]
            m.light_pos[k] += np.array(li["shift"][3 * k:3 * k + 3])
        self.arm_adr = [m.joint(j).qposadr[0] for j in cfg.ARM_JOINTS]
        self.arm_q = np.array(scene["arm"]["q"], float)
        self.obj_body = {o["name"]: m.body(o["name"]).id for o in scene["objects"]}
        self.rack_body = {r["name"]: m.body(r["name"]).id for r in scene["racks"]}
        self._settle()

    _hold_arm = ts.Scene._hold_arm
    _settle = ts.Scene._settle

    def specs(self):
        """The two D455 cameras as the stream sees them; latency 0 here (a static scene: frames are taken at once)."""
        return [cs.d455_overhead_spec(latency_s=0.0), cs.d455_second_spec(latency_s=0.0)]

    def frames(self, k=1, seed=0, noise="d455"):
        """k frames per camera of the settled scene, through sim/camera_stream.py (the official D455 model)."""
        specs = [cs.CameraSpec(**{**s.__dict__, "noise": noise}) for s in self.specs()]
        stream = cs.CameraStream(self.model, specs, seed=seed)
        out = {s.name: [] for s in specs}
        d = self.data
        t0 = d.time
        try:
            for n in range(k):
                d.time = t0 + n / specs[0].fps + 1e-6 * (n > 0)
                for f in stream.poll(d):
                    out[f.camera].append(f)
        finally:
            stream.close()
            d.time = t0
        return out

    def ideal(self):
        """Per camera: exact rgb, depth, segmentation (geom ids, -1 none) and segmentation with the robot hidden."""
        m, d = self.model, self.data
        out = {}
        for name in CAMERAS:
            w, h = (cfg.D455_OVERHEAD if name == "d455_overhead" else cfg.D455_CORNER)[4]
            r = mujoco.Renderer(m, height=h, width=w)
            try:
                r.update_scene(d, camera=name)
                rgb = r.render().copy()
                r.enable_depth_rendering()
                r.update_scene(d, camera=name)
                depth = r.render().copy().astype(np.float32)
                r.disable_depth_rendering()
                r.enable_segmentation_rendering()
                r.update_scene(d, camera=name)
                seg = r.render().copy()
                opt = mujoco.MjvOption()
                opt.geomgroup[2] = 0                    # the robot's visual geoms
                r.update_scene(d, camera=name, scene_option=opt)
                seg_nr = r.render().copy()
                r.disable_segmentation_rendering()
            finally:
                r.close()

            def ids(s):
                return np.where(s[..., 1] == int(mujoco.mjtObj.mjOBJ_GEOM), s[..., 0], -1).astype(np.int32)
            out[name] = {"rgb": rgb, "depth": depth, "seg": ids(seg), "seg_no_robot": ids(seg_nr)}
        return out

    def truth(self, ideal):
        """Labels and scoring only."""
        m, d, sc = self.model, self.data, self.scene
        racks = {r["name"]: r for r in sc["racks"]}
        vis, vis_nr = {}, {}
        for name, im in ideal.items():
            for key, seg, store in (("seg", im["seg"], vis), ("seg_no_robot", im["seg_no_robot"], vis_nr)):
                b = np.where(seg >= 0, m.geom_bodyid[np.clip(seg, 0, None)], -1)
                ids, cnt = np.unique(b, return_counts=True)
                store[name] = dict(zip(ids.tolist(), cnt.tolist()))

        def per_cam(b):
            px = {c: int(vis[c].get(b, 0)) for c in CAMERAS}
            px_nr = {c: int(vis_nr[c].get(b, 0)) for c in CAMERAS}
            arm = {c: round(1.0 - px[c] / px_nr[c], 4) if px_nr[c] else None for c in CAMERAS}
            return px, px_nr, arm
        out = []
        for o in sc["objects"]:
            b = self.obj_body[o["name"]]
            pos = d.xpos[b].copy()
            axis = d.xmat[b].reshape(3, 3)[:, 2]
            it = ITEMS.get(o["class"])
            length = it.length if it else (2 * o["size"][2] if o["shape"] == "box" else 2 * o["size"][1])
            centre = pos + axis * length / 2 if it else pos
            pose = "standing" if axis[2] > 0.9 else "lying" if abs(axis[2]) < 0.35 else "tilted"
            if o["class"] == "other":
                pose = o["pose"]
            px, px_nr, arm = per_cam(b)
            rec = {"name": o["name"], "class": o["class"], "pose": pose, "xyz": [round(float(x), 5) for x in pos],
                   "centre": [round(float(x), 5) for x in centre], "visible_px": px, "visible_px_no_robot": px_nr,
                   "arm_hidden": arm, "fill": o["fill"], "near_arm": o.get("near_arm", False)}
            if o["where"] == "rack":
                r = racks[o["rack"]]
                rt = HOLDERS[r["type"]]
                sx, sy = _slot_xy(r, *o["slot"])
                inside = math.hypot(pos[0] - sx, pos[1] - sy) < rt.hole / 2 + 0.003 and pos[2] < 0.02
                expected = EXPECTS[r["type"]]
                rec.update(where="rack" if inside else "fallen", rack=o["rack"], rack_type=r["type"],
                           slot=o["slot"], slot_xy=[round(sx, 5), round(sy, 5)], expected=expected)
                rec["used"] = not o.get("unused", False)
                if not inside:
                    rec.update(out_of_place=True, reason="fell out of its slot")
                elif o.get("unused"):
                    rec.update(out_of_place=True, reason=f"{o['class']} in an unused position")
                elif o["class"] != expected:
                    rec.update(out_of_place=True, reason=f"{o['class']} in a {expected} slot")
                else:
                    rec.update(out_of_place=False)
            else:
                rec.update(where="table", out_of_place=True,
                           reason="unexpected object on the table" if o["class"] == "other"
                           else f"{o['class']} {pose} on the table")
            # hidden: fewer than VISIBLE_MIN_PX pixels in either camera (as T024, per camera)
            rec["hidden"] = {c: px[c] < ts.VISIBLE_MIN_PX for c in CAMERAS}
            out.append(rec)
        rk = []
        for r in sc["racks"]:
            b = self.rack_body[r["name"]]
            rq = d.xmat[b].reshape(3, 3)
            px, px_nr, arm = per_cam(b)
            rk.append({**r, "yaw_true": round(math.atan2(rq[1, 0], rq[0, 0]), 6),
                       "centre_true": [round(float(x), 5) for x in d.xpos[b][:2]],
                       "visible_px": px, "arm_hidden": arm})
        return {"objects": out, "racks": rk, "settle_speed": round(self.settle_speed, 5),
                "arm": sc["arm"]}

    def robot_joints(self):
        """The arm's joint readings (what the cell's encoders give)."""
        return self.data.qpos[self.arm_adr].copy()


def check_split(split):
    if split not in SPLITS:
        sys.exit(f"split {split!r} is not a T037 development split ({', '.join(SPLITS)}); registered splits are refused")


# --- examples with truth overlays ------------------------------------------------------------------------------------
def calibs():
    import agent_id_v5 as a5
    return {s.name: a5.CameraCalib.from_mount(s.pos, s.target, s.fovy_deg, s.size, s.roll_deg)
            for s in (cs.d455_overhead_spec(), cs.d455_second_spec())}


def draw_truth(rgb, calib, cam, truth, path, title=""):
    """The camera image with the truth drawn on: each holder's outline (A1 corner ringed), each object's class
    (red: out of place), grey for an object hidden in this camera."""
    from PIL import Image, ImageDraw, ImageFont
    img = Image.fromarray(rgb)
    dr = ImageDraw.Draw(img)
    try:
        font = ImageFont.truetype("/System/Library/Fonts/Supplemental/Arial.ttf", 13)
    except OSError:
        font = ImageFont.load_default()
    for r in truth["racks"]:
        rt = HOLDERS[r["type"]]
        w, d = rt.size_xy
        a = r["yaw_true"]
        R = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
        corners = [np.asarray(r["centre_true"]) + R @ np.array(c)
                   for c in ((-w / 2, -d / 2), (w / 2, -d / 2), (w / 2, d / 2), (-w / 2, d / 2))]
        uv = [calib.project([c[0], c[1], rt.grid_z]) for c in corners]
        dr.line(uv + [uv[0]], fill=(30, 160, 60), width=2)
        u, v = uv[0]
        dr.ellipse([u - 7, v - 7, u + 7, v + 7], outline=(0, 90, 255), width=3)
        dr.text((uv[1][0] + 4, uv[1][1] + 2), f"{r['type']} (A1 ringed)", fill=(30, 160, 60), font=font)
    for o in truth["objects"]:
        it = ITEMS.get(o["class"])
        h = (it.length if it else 0.03) if o["pose"] == "standing" or o["where"] == "rack" else 0.02
        base = o["xyz"] if o["where"] == "rack" else o["centre"]
        u, v = calib.project([base[0], base[1], (o["xyz"][2] if o["where"] == "rack" else 0.0) + h])
        col = (220, 30, 30) if o["out_of_place"] else (20, 130, 220)
        hid = o["hidden"][cam]
        if hid:
            col = (130, 130, 130)
        if o["where"] != "rack" or o["out_of_place"]:
            dr.rectangle([u - 12, v - 12, u + 12, v + 12], outline=col, width=2)
            dr.text((u + 14, v - 8), f"{o['class']} {o['pose']}" + (" (hidden)" if hid else ""), fill=col, font=font)
        else:
            dr.ellipse([u - 3, v - 3, u + 3, v + 3], fill=col)
    dr.rectangle([8, 8, 900, 30], fill=(255, 255, 255))
    dr.text((14, 12), f"TRUTH {title}   green: holder, blue ring: A1   blue dot: in place   red box: out of place   "
                      f"grey: hidden in this camera", fill=(40, 40, 40), font=font)
    img.save(path)


def main():
    from PIL import Image
    args = sys.argv[1:]
    out = Path(args[0])
    out.mkdir(parents=True, exist_ok=True)
    split = args[args.index("--split") + 1] if "--split" in args else "dev"
    check_split(split)
    seeds = ts.parse_seeds(args[args.index("--seeds") + 1]) if "--seeds" in args else [0]
    k = int(args[args.index("--k") + 1]) if "--k" in args else 1
    cal = calibs()
    for i in seeds:
        sc = draw(SPLITS[split] + i, split, i)
        s = Scene(sc)
        fr = s.frames(k, seed=SPLITS[split] + i)
        ide = s.ideal()
        t = s.truth(ide)
        for name in CAMERAS:
            draw_truth(fr[name][0].rgb, cal[name], name, t, out / f"{split}_{i:04d}_{name}.png",
                       f"{split} {i} {name} arm {sc['arm']['mode']}")
            Image.fromarray(ide[name]["rgb"]).save(out / f"{split}_{i:04d}_{name}_ideal.png")
        (out / f"{split}_{i:04d}.json").write_text(json.dumps({"scene": sc, "truth": t}, indent=1))
        oop = sum(o["out_of_place"] for o in t["objects"])
        print(f"{split} {i}: arm {sc['arm']['mode']}, {len(sc['racks'])} holders "
              f"({', '.join(r['type'] for r in sc['racks'])}), {len(t['objects'])} objects, {oop} out of place, "
              f"settle {t['settle_speed']}", flush=True)


if __name__ == "__main__":
    main()
