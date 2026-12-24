"""Build the ALT tube-handling cell as a MuJoCo model (T002).

build_cell() returns (model, info). The Menagerie models in sim/assets are
loaded unmodified; everything else is added in code from cell_config.
"""
import math
from pathlib import Path

import mujoco
import numpy as np

import cell_config
from cell_config import (CAMERAS, FILLS, FLOOR_Z, RACKS, RENDER_SIZE, SUPERVISOR_CAMERA, SUPERVISOR_CAMERA_ROLL_DEG,
                         TABLE_HALF)

ASSETS = Path(__file__).resolve().parent / "assets"
ARM_XML = ASSETS / "universal_robots_ur5e" / "ur5e.xml"
GRIPPER_XML = ASSETS / "robotiq_2f85" / "2f85.xml"

GEOM = mujoco.mjtGeom


def _geom(body, name, kind, size, pos, rgba, *, mass=None, friction=None, collide=True, group=0):
    g = body.add_geom()
    if name:
        g.name = name
    g.type = kind
    g.size = list(size) + [0.0] * (3 - len(size))
    g.pos = list(pos)
    g.rgba = list(rgba)
    g.group = group
    if mass is not None:
        g.mass = mass
    if friction is not None:
        g.friction = list(friction)
    if not collide:
        g.contype = 0
        g.conaffinity = 0
    else:
        g.condim = 4
    return g


def look_at_quat(pos, target):
    pos, target = np.asarray(pos, float), np.asarray(target, float)
    forward = target - pos
    forward /= np.linalg.norm(forward)
    up = np.array([0.0, 0.0, 1.0]) if abs(forward[2]) < 0.99 else np.array([1.0, 0.0, 0.0])
    right = np.cross(forward, up)
    right /= np.linalg.norm(right)
    cam_up = np.cross(right, forward)
    mat = np.column_stack([right, cam_up, -forward])
    quat = np.zeros(4)
    mujoco.mju_mat2Quat(quat, mat.flatten())
    return quat


def slot_xy(rack_type, centre, i, j):
    x = centre[0] + (i - (rack_type.nx - 1) / 2) * rack_type.pitch
    y = centre[1] + (j - (rack_type.ny - 1) / 2) * rack_type.pitch
    return x, y


def _add_rack(world, name, rt, centre):
    body = world.add_body()
    body.name = name
    body.pos = [centre[0], centre[1], 0.0]
    grey, post = (0.80, 0.82, 0.85, 1), (0.70, 0.72, 0.75, 1)
    w, d = rt.size_xy
    _geom(body, f"{name}_base", GEOM.mjGEOM_BOX, (w / 2, d / 2, rt.base_t / 2), (0, 0, rt.base_t / 2), grey)
    zc = rt.grid_z - rt.grid_t / 2
    for k in range(rt.nx + 1):
        x = (k - rt.nx / 2) * rt.pitch
        _geom(body, f"{name}_xbar{k}", GEOM.mjGEOM_BOX, (rt.bar / 2, d / 2, rt.grid_t / 2), (x, 0, zc), grey)
    for k in range(rt.ny + 1):
        y = (k - rt.ny / 2) * rt.pitch
        _geom(body, f"{name}_ybar{k}", GEOM.mjGEOM_BOX, (w / 2, rt.bar / 2, rt.grid_t / 2), (0, y, zc), grey)
    for sx in (-1, 1):
        for sy in (-1, 1):
            _geom(body, None, GEOM.mjGEOM_BOX, (rt.bar / 2, rt.bar / 2, rt.grid_z / 2),
                  (sx * (w - rt.bar) / 2, sy * (d - rt.bar) / 2, rt.grid_z / 2), post)
    if cell_config.RACK_MARK:        # T024 (D61): off by default, so version 2's racks are unchanged
        if rt.name in SIDE_MARK_TYPES:
            _add_side_mark(body, name, rt)       # T037: the new holders carry the side tab
        else:
            _add_mark(body, name, rt)
    return body


# T037 (D61 for the T034 holders, proposal): the A1 mark of the SBS cryovial rack and the bottle plates is a tab on the
# holder's side, not the raised L of the tube racks. The L stands MARK_H above the grid: on the SBS rack the pad of the
# slot [0, 0] grasp hangs over it (pad bottom 30.8 mm, L top 40 mm; docs/T034-items-design.md section 3), and on a
# plate the drop-safe carry leaves its position through a free side with the bottle's base 15 mm above the plate (the
# L top 30 mm). The tab: a block outside the holder's -x edge at its A1 (-y) end, from the table to the holder's top,
# so nothing of it is higher than the holder. Only with RACK_MARK on; the tube racks keep the L.
SIDE_MARK_TYPES = ("rackSBS24", "plateB100", "plateB250")
SIDE_MARK_OUT = 0.012        # how far the tab stands out of the holder's edge (the plates)
SIDE_MARK_LEN = 0.020        # its length along the edge, from the A1 corner (the plates)
# T037 step 2 (Main Reviewer's decision b): a larger tab on the SBS rack, 16 x 30 mm, no taller than the rack; it stays
# at least 5 mm from every part of the gripper at every used position's grasp (measured as T034 measured its fit).
SIDE_MARK_SIZE = {"rackSBS24": (0.016, 0.030)}


def side_mark_size(rt):
    """T037: the side tab's (out, along) size for a holder type."""
    return SIDE_MARK_SIZE.get(rt.name, (SIDE_MARK_OUT, SIDE_MARK_LEN))


def side_mark_box(rt):
    """T037: the side tab as one box (half sizes, centre) in the holder frame (A1 at local -x, -y)."""
    w, d = rt.size_xy
    h = rt.grid_z / 2
    out, along = side_mark_size(rt)
    return ((out / 2, along / 2, h), (-w / 2 - out / 2, -d / 2 + along / 2, h))


def _add_side_mark(body, name, rt):
    size, pos = side_mark_box(rt)
    _geom(body, f"{name}_mark0", GEOM.mjGEOM_BOX, size, pos, cell_config.MARK_RGBA)


def mark_boxes(rt):
    """T024 (D61): the A1 orientation mark as boxes (half sizes, centres) in the rack frame: a block on the A1 corner
    post and two arms along the outer half of the two outer bars that meet there, each half a pitch long. The A1
    corner is the one next to slot [0, 0], at local (-x, -y). The mark stands MARK_H above the grid top, below every
    cap and finger: the grasp of slot [0, 0] puts one finger over this corner, 30 mm or more above the mark."""
    w, d = rt.size_xy
    h, z = cell_config.MARK_H / 2, rt.grid_z + cell_config.MARK_H / 2
    x0, y0, b, arm = -w / 2, -d / 2, rt.bar, rt.pitch / 2
    return [((b / 2, b / 2, h), (x0 + b / 2, y0 + b / 2, z)),
            ((arm / 2, b / 4, h), (x0 + b + arm / 2, y0 + b / 4, z)),
            ((b / 4, arm / 2, h), (x0 + b / 4, y0 + b + arm / 2, z))]


def _add_mark(body, name, rt):
    for k, (size, pos) in enumerate(mark_boxes(rt)):
        _geom(body, f"{name}_mark{k}", GEOM.mjGEOM_BOX, size, pos, cell_config.MARK_RGBA)


def _add_tube(world, name, rt, xy, fill):
    t = rt.tube
    body = world.add_body()
    body.name = name
    body.pos = [xy[0], xy[1], rt.base_t + 0.0005]
    joint = body.add_freejoint() if hasattr(body, "add_freejoint") else body.add_joint()
    if not hasattr(body, "add_freejoint"):
        joint.type = mujoco.mjtJoint.mjJNT_FREE
    clear = (0.86, 0.90, 0.95, 0.35)
    friction = (0.8, 0.02, 0.001)
    _geom(body, f"{name}_tip", GEOM.mjGEOM_CYLINDER, (t.tip_r, t.tip_h / 2), (0, 0, t.tip_h / 2), clear,
          mass=t.shell_mass * 0.1, friction=friction)
    _geom(body, f"{name}_body", GEOM.mjGEOM_CYLINDER, (t.od / 2, t.body_h / 2), (0, 0, t.tip_h + t.body_h / 2),
          clear, mass=t.shell_mass * 0.6 + t.liquid_mass(fill), friction=friction)
    _geom(body, f"{name}_cap", GEOM.mjGEOM_CYLINDER, (t.cap_od / 2, t.cap_h / 2),
          (0, 0, t.length - t.cap_h / 2), t.cap_rgba, mass=t.shell_mass * 0.3, friction=friction)
    if fill > 0:
        h = t.body_h * 0.85 * fill
        _geom(body, None, GEOM.mjGEOM_CYLINDER, (t.od / 2 - 0.0012, h / 2), (0, 0, t.tip_h + h / 2),
              (0.92, 0.35, 0.60, 0.85), collide=False, group=1)


def _find_site(spec, name):
    for attr in ("site", "find_site"):
        fn = getattr(spec, attr, None)
        if fn and fn(name) is not None:
            return fn(name)
    raise LookupError(f"site {name!r} not found")


def build_spec(racks=None):
    """racks: {name: (rack type, centre xy, filled at start)}; None (the default) is cell_config.RACKS. T024 scenes
    pass their own (and add their own objects)."""
    arm = mujoco.MjSpec.from_file(str(ARM_XML))
    hand = mujoco.MjSpec.from_file(str(GRIPPER_XML))
    arm.attach(hand, site=_find_site(arm, "attachment_site"), prefix="gripper/")
    for key in list(getattr(arm, "keys", [])):
        try:
            arm.delete(key)
        except Exception:  # noqa: BLE001 - older bindings: keyframes are padded instead
            pass

    opt = arm.option
    opt.timestep = 0.001
    opt.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    opt.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    opt.impratio = 10
    arm.visual.global_.offwidth, arm.visual.global_.offheight = RENDER_SIZE

    world = arm.worldbody
    table = world.add_body()
    table.name = "table"
    _geom(table, "table_top", GEOM.mjGEOM_BOX, TABLE_HALF, (0, 0, -TABLE_HALF[2]), (0.96, 0.96, 0.95, 1))
    _geom(world, "floor", GEOM.mjGEOM_PLANE, (4, 4, 0.1), (0, 0, FLOOR_Z), (0.55, 0.57, 0.60, 1))
    for pos, diffuse in (((0.6, -0.8, 2.2), 0.7), ((-0.8, 0.8, 2.4), 0.4)):
        light = world.add_light()
        light.pos = list(pos)
        light.dir = list(-np.asarray(pos) / np.linalg.norm(pos))
        light.diffuse = [diffuse] * 3
        light.castshadow = True

    tubes = []
    item_cell = racks is None and cell_config.ITEM_CELL      # T034: the item cell, read at build time (off by default)
    if item_cell:
        _add_items(world, tubes)
        _add_pad_pairs(arm, tubes)
    for name, (rt, centre, filled) in ({} if item_cell else RACKS if racks is None else racks).items():
        _add_rack(world, name, rt, centre)
        if not filled:
            continue
        for i in range(rt.nx):
            for j in range(rt.ny):
                fill = FILLS[(i * rt.ny + j) % len(FILLS)]
                tube = f"tube_{name}_{i}_{j}"
                _add_tube(world, tube, rt, slot_xy(rt, centre, i, j), fill)
                tubes.append({"name": tube, "rack": name, "slot": [i, j], "type": rt.tube.name, "fill": fill})

    for name, pos, target in CAMERAS:
        cam = world.add_camera()
        cam.name = name
        cam.pos = list(pos)
        cam.quat = list(look_at_quat(pos, target))
    name, pos, target, fovy, _ = SUPERVISOR_CAMERA
    cam = world.add_camera()
    cam.name = name
    cam.pos = list(pos)
    q = np.asarray(look_at_quat(pos, target), float)
    half = math.radians(SUPERVISOR_CAMERA_ROLL_DEG) / 2          # roll about the camera's own axis
    rolled = np.zeros(4)
    mujoco.mju_mulQuat(rolled, q, np.array([math.cos(half), 0.0, 0.0, math.sin(half)]))
    cam.quat = list(rolled)
    cam.fovy = fovy
    if cell_config.MAIN_CAMERA_ENABLED:      # T009 main camera; read at build time, off by default
        name, pos, target, fovy, size = cell_config.MAIN_CAMERA
        cam = world.add_camera()
        cam.name = name
        cam.pos = list(pos)
        cam.quat = list(look_at_quat(pos, target))
        cam.fovy = fovy
        if size[0] > RENDER_SIZE[0] or size[1] > RENDER_SIZE[1]:
            arm.visual.global_.offwidth = max(arm.visual.global_.offwidth, size[0])
            arm.visual.global_.offheight = max(arm.visual.global_.offheight, size[1])
    # T032 (D64): the D455 cameras; flags read at build time, off by default
    for enabled, mount, roll in ((cell_config.D455_OVERHEAD_ENABLED, cell_config.D455_OVERHEAD,
                                  cell_config.D455_OVERHEAD_ROLL_DEG),
                                 (cell_config.D455_CORNER_ENABLED, cell_config.D455_CORNER,
                                  cell_config.D455_CORNER_ROLL_DEG)):
        if not enabled:
            continue
        name, pos, target, fovy, size = mount
        cam = world.add_camera()
        cam.name = name
        cam.pos = list(pos)
        q = np.asarray(look_at_quat(pos, target), float)
        half = math.radians(roll) / 2                    # roll about the camera's own axis, as rack_rgbd
        rolled = np.zeros(4)
        mujoco.mju_mulQuat(rolled, q, np.array([math.cos(half), 0.0, 0.0, math.sin(half)]))
        cam.quat = list(rolled)
        cam.fovy = fovy
        arm.visual.global_.offwidth = max(arm.visual.global_.offwidth, size[0])
        arm.visual.global_.offheight = max(arm.visual.global_.offheight, size[1])
    return arm, tubes


def _add_items(world, tubes):
    """T034: the item cell's racks (cell_config.ITEM_RACKS), the sources filled with cryovials or bottles built by
    labware.add_item with a massless drawn liquid (the item weighs shell + liquid, D65). Body names use the harness's
    prefix for a carried object, tube_<rack>_<i>_<j>; fills repeat FILLS as for the tubes."""
    import labware
    for name, (rt, centre, filled) in labware.item_racks().items():
        add_holder(world, name, rt, centre)
        if not filled:
            continue
        item = rt.tube.item
        for i, j in holder_slots(rt):
            fill = FILLS[(i * rt.ny + j) % len(FILLS)]
            body = f"tube_{name}_{i}_{j}"
            x, y = slot_xy(rt, centre, i, j)
            b = labware.add_item(world, body, item, (x, y, rt.base_t + 0.0005), (1, 0, 0, 0), fill,
                                 labware.ITEM_RGBA[item.name], labware.LIQUID_RGBA, visual_liquid=True)
            if item.name in labware.GLASS_ITEMS:        # step 5: the glass shell is named so (the D455 glass rule)
                for g in b.geoms:
                    if g.name and g.name.startswith(f"{body}_p") and g.rgba[3] < 1:
                        g.name = g.name.replace(f"{body}_p", f"{body}_glass_p")
            tubes.append({"name": body, "rack": name, "slot": [i, j], "type": item.name, "fill": fill})


PAD_GEOMS = [f"gripper/{side}_pad{k}" for side in ("left", "right") for k in (1, 2)]


def _add_pad_pairs(spec, tubes):
    """T034 step 15: an explicit contact pair between each pad box and each geom of an item whose type has a pad
    friction response (labware.PAD_SOLREFFRICTION). The pair keeps every value the dynamic contact had (the pad box's,
    by priority) and sets only solreffriction. MuJoCo then skips the dynamic contact of those geom pairs. Returns the
    number of pairs."""
    import labware
    pads = {g.name: g for g in spec.geoms if g.name in PAD_GEOMS}
    n = 0
    for t in tubes:
        sr = labware.PAD_SOLREFFRICTION.get(t["type"])
        if sr is None:
            continue
        for g in spec.geoms:
            if not (g.name and g.name.startswith(t["name"] + "_p")) or g.contype == 0:
                continue
            for pname in PAD_GEOMS:
                pad = pads[pname]
                p = spec.add_pair()
                p.geomname1, p.geomname2 = pname, g.name
                p.condim = pad.condim
                p.friction = [pad.friction[0], pad.friction[0], pad.friction[1], pad.friction[2], pad.friction[2]]
                p.solref = list(pad.solref)
                p.solimp = list(pad.solimp)
                p.solreffriction = list(sr)
                p.margin = max(pad.margin, g.margin)
                p.gap = max(pad.gap, g.gap)
                n += 1
    return n


def holder_slots(rt):
    """T034: the positions of a holder that are used: every one, or a FootprintRack's used pattern (`used`, a
    function of (i, j)), as labware sets it."""
    used = getattr(rt, "used", None)
    return [(i, j) for i in range(rt.nx) for j in range(rt.ny) if used is None or used(i, j)]


def add_holder(world, name, rt, centre):
    """T034: a rack or plate (_add_rack); for a holder whose footprint is larger than its grid (labware.FootprintRack),
    the border between the outer bars and the footprint's edge, solid at the grid's height. Where the grid's outer bars
    already reach the footprint's edge (the A000280 rack's long sides: its 12.80 mm edge is 5.8 mm of material past the
    hole, the model's outer bar 6.0 mm, so 0.2 mm past the footprint), there is no border on that side."""
    body = _add_rack(world, name, rt, centre)
    if hasattr(rt, "footprint"):
        grey = (0.80, 0.82, 0.85, 1)
        w, d = rt.size_xy
        gx, gy = rt.nx * rt.pitch / 2 + rt.bar / 2, rt.ny * rt.pitch / 2 + rt.bar / 2   # outer bars' outer edges
        zc = rt.grid_z - rt.grid_t / 2
        bx, by = (w / 2 - gx) / 2, (d / 2 - gy) / 2
        for s in (-1, 1):
            if bx > 0:
                _geom(body, f"{name}_border_x{s:+d}", GEOM.mjGEOM_BOX, (bx, d / 2, rt.grid_t / 2), (s * (gx + bx), 0, zc),
                      grey)
            if by > 0:
                _geom(body, f"{name}_border_y{s:+d}", GEOM.mjGEOM_BOX, (gx, by, rt.grid_t / 2), (0, s * (gy + by), zc),
                      grey)
    return body


def build_cell():
    spec, tubes = build_spec()
    model = spec.compile()
    info = {"tubes": tubes, "xml": spec.to_xml()}
    return model, info
