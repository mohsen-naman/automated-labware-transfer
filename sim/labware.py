"""T024 (D57): the objects the AI agent identifies, and simple racks for the new ones.

Every object is a stack of coaxial cylinders along its own z axis (base at z = 0), so one builder makes them all,
and the scene generator and the scorer read the same dimensions. Lengths in metres.

Sources and assumptions (nothing downloaded; see docs/T024-ai-agent.md):
  tube15, tube50  the cell's tubes, unchanged (cell_config.TUBE_15, TUBE_50: Corning published od and length)
  bottle100       DWK DURAN laboratory bottle GL 45, 100 mL: outer diameter 56 mm, height 100 mm (glass, without
                  cap), catalogue values as published by the manufacturer; GL 45 thread (45 mm), cap about 54 mm
                  across and 26 mm tall (ASSUMED from the standard blue PP screw cap)
  bottle250       the same range, 250 mL: outer diameter 70 mm, height 143 mm; same GL 45 cap
                  Both bodies (56 and 70 mm) and the cap (54 mm) fit the Robotiq 2F-85's 85 mm stroke with at least
                  15 mm to spare; the 500 mL bottle (86 mm) would not, so it is not used.
  cryo2           2 mL screw-cap cryogenic vial, self-standing, external thread (Corning / Nunc type): body about
                  12.5 mm across, 48 mm tall with the cap (catalogue-typical values); cap 13.5 mm across, 12 mm tall
                  and a 4 mm star foot (ASSUMED)
Shell masses are ASSUMED (they matter only for settling a scene). Fill: liquid inside the clear part, as the tubes.
"""
import math
from dataclasses import dataclass

import cell_config as cfg
from cell import GEOM, _geom


@dataclass(frozen=True)
class Item:
    name: str
    label: str              # the class name the agent reports
    parts: tuple            # (z0, z1, radius, kind) bottom to top; kind "clear" (shell) or "cap"
    liquid: tuple           # (z0, z1 at full, radius) of the liquid column
    shell_mass: float
    volume_ml: float
    standable: bool         # stands on a flat table by itself (the conical 15 and 50 mL tubes do not)

    @property
    def length(self):
        return max(p[1] for p in self.parts)

    @property
    def od(self):
        return 2 * max(p[2] for p in self.parts)

    @property
    def cap_od(self):
        return 2 * max(p[2] for p in self.parts if p[3] == "cap")


def _tube_item(t, label):
    return Item(t.name, label, ((0.0, t.tip_h, t.tip_r, "clear"), (t.tip_h, t.tip_h + t.body_h, t.od / 2, "clear"),
                                (t.length - t.cap_h, t.length, t.cap_od / 2, "cap")),
                (t.tip_h, t.tip_h + t.body_h * 0.85, t.od / 2 - 0.0012), t.shell_mass, t.volume_ml, False)


def _bottle(name, label, od, h, ml, mass):
    shoulder = h - 0.030
    return Item(name, label, ((0.0, shoulder, od / 2, "clear"), (shoulder, h - 0.018, (od / 2 + 0.0225) / 2, "clear"),
                              (h - 0.018, h, 0.0225, "clear"), (h - 0.014, h + 0.012, 0.027, "cap")),
                (0.003, shoulder - 0.004, od / 2 - 0.0025), mass, ml, True)


TUBE15 = _tube_item(cfg.TUBE_15, "tube15")
TUBE50 = _tube_item(cfg.TUBE_50, "tube50")
BOTTLE100 = _bottle("bottle100", "bottle100", 0.056, 0.100, 100, 0.150)
BOTTLE250 = _bottle("bottle250", "bottle250", 0.070, 0.143, 250, 0.290)
CRYO2 = Item("cryo2", "cryovial", ((0.0, 0.004, 0.0060, "clear"), (0.004, 0.037, 0.00625, "clear"),
                                   (0.036, 0.048, 0.00675, "cap")), (0.006, 0.034, 0.0050), 0.004, 2, True)
ITEMS = {i.label: i for i in (TUBE15, TUBE50, BOTTLE100, BOTTLE250, CRYO2)}
CLASSES = ("tube15", "tube50", "bottle100", "bottle250", "cryovial", "other", "none")   # the agent's classes

# Racks for the new objects: the same construction as the tube racks (base plate, grid of bars, corner posts), so
# the fixed rack finder reads them all the same way. Pitch: the cell's rule for a diagonal grasp, pitch x sqrt(2) >=
# cap or body + 2 x (3 mm clearance + 8 mm pad + 3 mm margin), rounded up; hole: object + 3 to 4 mm. Grid heights
# differ by type, 10 mm apart (the finder's band is +-3 mm), and every mark top (grid + 15 mm) falls between bands.
RACK_C2 = cfg.RackType("rackC2", CRYO2, nx=4, ny=6, pitch=0.030, hole=0.0155, grid_z=0.025)
RACK_B100 = cfg.RackType("rackB100", BOTTLE100, nx=2, ny=3, pitch=0.080, hole=0.060, grid_z=0.035)
RACK_B250 = cfg.RackType("rackB250", BOTTLE250, nx=2, ny=3, pitch=0.095, hole=0.074, grid_z=0.045)
RACK_TYPES = {"rack15": cfg.RACK_15, "rack50": cfg.RACK_50, "rackC2": RACK_C2, "rackB100": RACK_B100,
              "rackB250": RACK_B250}
RACK_EXPECTS = {"rack15": "tube15", "rack50": "tube50", "rackC2": "cryovial", "rackB100": "bottle100",
                "rackB250": "bottle250"}


def add_item(world, name, item, pos, quat, fill, cap_rgba, liquid_rgba, friction=(0.8, 0.02, 0.001),
             visual_liquid=False):
    """A free body for one object; its frame's origin at the base centre, z along the object's axis.
    visual_liquid (T034, D65): the liquid column is drawn only and has no mass of its own, so the object weighs its
    shell plus its liquid (the liquid's mass is already on the main part). False (default, the T024 scenes): MuJoCo
    also gives the drawn column its default density (1000 kg/m^3), which counts the liquid twice."""
    body = world.add_body()
    body.name = name
    body.pos = list(pos)
    body.quat = list(quat)
    body.add_freejoint()
    clear = (0.86, 0.90, 0.95, 0.35)
    total = sum(p[1] - p[0] for p in item.parts)
    main = max(range(len(item.parts)), key=lambda k: (item.parts[k][1] - item.parts[k][0]) * item.parts[k][2] ** 2)
    for k, (z0, z1, r, kind) in enumerate(item.parts):
        frac = (z1 - z0) / total
        mass = item.shell_mass * frac + (item.volume_ml * 1e-3 * fill if k == main else 0.0)
        _geom(body, f"{name}_p{k}", GEOM.mjGEOM_CYLINDER, (r, (z1 - z0) / 2), (0, 0, (z0 + z1) / 2),
              cap_rgba if kind == "cap" else clear, mass=max(mass, 1e-4), friction=friction)
    if fill > 0:
        z0, z1, r = item.liquid
        h = (z1 - z0) * fill
        g = _geom(body, None, GEOM.mjGEOM_CYLINDER, (r, h / 2), (0, 0, z0 + h / 2), liquid_rgba, collide=False,
                  group=1)
        if visual_liquid:
            g.density = 0.0
    return body


def add_other(world, name, shape, size, pos, quat, rgba):
    """An unexpected object: a box (half sizes) or a cylinder (radius, half height), on its own free body."""
    body = world.add_body()
    body.name = name
    body.pos = list(pos)
    body.quat = list(quat)
    body.add_freejoint()
    kind = GEOM.mjGEOM_BOX if shape == "box" else GEOM.mjGEOM_CYLINDER
    _geom(body, f"{name}_p0", kind, size, (0, 0, 0), rgba, mass=0.05, friction=(0.8, 0.02, 0.001))
    return body


# --- T034: the robot moves cryovials and media bottles (docs/T034-items-design.md). Used only by the item cell
# (cell_config.ITEM_CELL, off by default); nothing above changes.

# Owner's amendment (10 December 2026): named products. The item cell uses these; CRYO2 above stays as it is for the
# T024 scenes and the agent. Sources ("S?": not confirmed in a listing, to be checked):
#   Corning 430659 cryovial, 2 mL, external thread, self-standing round bottom, polypropylene, orange cap: outer
#     diameter 12.7 mm and height 48.7 mm (distributor listings, Midland Scientific and Fisher Scientific, as read by
#     the coordinator; Corning's own page gives no dimensions). Changed from CRYO2: body 12.5 -> 12.7 mm, height
#     48.0 -> 48.7 mm. ASSUMED as in CRYO2: cap 13.5 x 12 mm, foot 12.0 mm x 4 mm, shell 4 g, liquid column.
#   DURAN Original GL 45, 100 mL (DWK 218012409 without cap): 56 x 100 mm, as BOTTLE100 (confirmed by the coordinator).
#   DURAN Original GL 45, 250 mL: 70 x 143 mm, as BOTTLE250: S?, to be checked.
CORNING_430659 = Item("cryo2", "cryovial", ((0.0, 0.004, 0.0060, "clear"), (0.004, 0.0377, 0.00635, "clear"),
                                            (0.0367, 0.0487, 0.00675, "cap")), (0.006, 0.0350, 0.0051), 0.004, 2, True)
DURAN_GL45_100 = BOTTLE100
DURAN_GL45_250 = BOTTLE250        # S?, to be checked

# Pinch height above the item's base at the grasp: the cap's mid-height plus 2 mm (cryovial) or 3 mm (bottles), where
# both pad boxes hold the cap, the pads clear the rack grid and the bottle shoulder, and the holding capacity is flat
# (design note, section 3; measured in development).
# T034 step 8 (T039-C, C4: cryovial in-hand creep worst 1.508 mm): the cryovial's pinch 2.3 mm higher, 47.0 mm. The pads'
# two boxes meet 0.9 mm above the pinch; at 44.7 mm the cap's top 3.1 mm sat on the upper box (friction 0.6) and the
# vial climbed about 1.3 mm into the hand during every place transit, whatever the speed, acceleration, grip force,
# fill or friction; at 47.0 mm the upper box holds 0.8 mm of it and the climb is gone (creep worst 0.63 mm in
# development, the empty vial at friction scale 0.6 included). The pads move up, away from the rack grid.
# T034 step 12 (T039e, the one operator call in 1000): the cryovial's pinch 0.8 mm higher, 47.8 mm. At 47.0 mm the pinch
# settles about 0.75 mm above its aim on the vial (47.75 mm above the base at the lift), which leaves only about 0.2 mm
# of the cap's top rim on the upper pad box, edge on edge with the boxes' seam. In T039e job 80 that contact gave one
# solver step of 290 to 410 N as the pads closed: the vial tipped 2.6 degrees against a grid bar, was gripped leaning,
# straightened in the hand against the bar during the lift and so sat 1.3 mm off along the pads, more than its hole's
# play. At 47.8 mm the cap's top is 0.7 mm below the seam at the close (the lower box alone holds the cap): the close's
# largest pad force falls from 18.7 / 20.7 N (p95 / worst, 110 transfers) to 14.6 / 14.9 N, and job 80 is placed. In
# the carry the vial rises back to its old height in the hand (0.78 mm, the 3D creep), with no change across the pads.
ITEM_PINCH_Z = {"cryo2": 0.0478, "bottle100": 0.102, "bottle250": 0.145}

# T034 step 15 (D106): the pad grip's friction response, per item type, as an explicit contact pair between each pad box
# and each of the item's geoms (sim/cell.py, item cell only). Every other value of the pair is the one the dynamic
# contact used before (the pad box wins by priority: condim 3, friction 0.7 / 0.6, solref 0.004 1, solimp 0.95 0.99
# 0.001); only the friction directions get their own solref (MuJoCo's solreffriction): time constant 0.002 s, damping
# ratio 1. Why: MuJoCo's friction is enforced on velocity only. A grip that should stick creeps at about
# (error in the contact's predicted acceleration) / b, where b = 2 / (dmax * time constant) pulls the slip velocity
# back. The error comes from the integrator (implicitfast integrates the arm servos' damping, kv 100 to 400, which the
# contact solver does not see; on the wrist's small inertia that is about half its acceleration) and from the hand's
# turn (the solver omits the Jacobian's rate). Measured on step 14's traced jobs (design note, section 26): Euler or
# RK4 cut the cryovial's slide from 0.91 to 0.36 / 0.50 mm; a friction time constant of 0.002 s cuts it to 0.38 mm,
# a direct damping b = 1500 to 0.21 mm, b = 2500 and above is unstable at the close. 0.002 s is twice the time
# step, the stiffest MuJoCo documents as stable. A real grip is stiffer still: a silicone pad pressed at 13 N a
# side sticks under the vial's 0.01 to 0.02 N inertial load (static friction about 1000 times that) and moves only by
# its pre-sliding deflection, micrometres. So the stiffest stable friction response is the nearest to the real
# gripper. Only the cryovial gets it: the 6 g vial is the item whose slide uses its hole's play; the bottles and the
# tubes keep the contact as registered.
PAD_SOLREFFRICTION = {"cryo2": (0.002, 1.0)}
ITEM_RGBA ={"cryo2": (0.95, 0.45, 0.05, 1), "bottle100": (0.10, 0.30, 0.75, 1), "bottle250": (0.10, 0.30, 0.75, 1)}
LIQUID_RGBA = (0.92, 0.35, 0.60, 0.85)          # as the tubes (cell._add_tube)
ITEMS_BY_NAME = {i.name: i for i in (CORNING_430659, DURAN_GL45_100, DURAN_GL45_250)}
# T034 step 5 (T037 finding): the items whose clear shell is glass. Their shell geoms are named <body>_glass_p<k> in the
# item cell (cell._add_items), so the D455 model's glass rule applies (docs/T032-d455-model.md: a transparent geom whose
# name contains "glass"). The cryovial is polypropylene.
GLASS_ITEMS = ("bottle100", "bottle250")


@dataclass(frozen=True)
class FootprintRack(cfg.RackType):
    """A holder whose outline is larger than its grid of positions: the grid (pitch, square holes of side `hole`)
    centred in `footprint` (x, y), the border solid at the grid's height (cell.add_holder adds it). size_xy is the
    footprint, so the camera's rack checks (vision) read the whole top."""
    footprint: tuple = (0.0, 0.0)
    pattern: str = "all"     # used positions: "all", "checker" ((i + j) even), "rows" (j even) or "cols" (i even)
    grasp_yaw: float = None  # the fingers' closing angle in this holder (transfer.down); None: transfer.GRASP_YAW

    @property
    def size_xy(self):
        return self.footprint

    def used(self, i, j):
        return {"all": True, "checker": (i + j) % 2 == 0, "rows": j % 2 == 0, "cols": i % 2 == 0}[self.pattern]


# The cryovial holder (owner's decisions, 10 December 2026): a standard SBS/ANSI-footprint 24-position rack, alternate
# rows used (rows A and C, j = 0 and 2: 12 vials), the standard 2F-85 pads. The fingers close across the rows (90
# degrees), into the empty rows (fit check: design note, section 12).
# Taken from the Alpaqua "Tube Rack, 24 Positions", P/N A000280 (source "Alpaqua A000280 drawing"): footprint
# 127.76 x 85.60 mm, 4 x 6 grid at 20.00 mm pitch both ways, A1 centre 13.88 mm from the short edge and 12.80 mm from
# the long edge (the grid is centred: 127.76 - 5 x 20 = 2 x 13.88; 85.60 - 3 x 20 = 2 x 12.80).
# Adapted, ASSUMED: hole 14.0 mm (the maker's 17.00 mm standard hole would let a 12.7 mm vial lean; 14.0 mm is inside
# its custom range of 12 to 17 mm) and grid top 25 mm (the maker's top plate is at 73.85 mm of 77.35; the low rack
# keeps the standard pads clear of the top, and stays in rackC2's height band, so the rack finder is unchanged).
SBS_FOOTPRINT = (0.12776, 0.08560)
RACK_SBS24 = FootprintRack("rackSBS24", CORNING_430659, nx=6, ny=4, pitch=0.020, hole=0.014, grid_z=0.025,
                           footprint=SBS_FOOTPRINT, pattern="rows", grasp_yaw=math.pi / 2)

# The bottle holders (owner's amendment): bottles stand on the bench in a low locating plate with shallow pockets, as
# the positioning trays sold for bottles. A solid plate 15 mm high (grid_t 10 mm on a 5 mm floor: pockets 10 mm deep),
# square pockets of the racks' size (2 mm per side), at the racks' pitch. Plate top 15 mm: the one free height band
# below the racks' (25 to 65 mm, 10 mm apart, +-3 mm); 5 mm would take in every rack's 4 mm base plate.
PLATE_B100 = cfg.RackType("plateB100", DURAN_GL45_100, nx=2, ny=3, pitch=0.080, hole=0.060, grid_z=0.015,
                          base_t=0.005, grid_t=0.010)
PLATE_B250 = cfg.RackType("plateB250", DURAN_GL45_250, nx=2, ny=3, pitch=0.095, hole=0.074, grid_z=0.015,
                          base_t=0.005, grid_t=0.010)
ITEM_RACK_TYPES = {"rackC2": RACK_C2, "rackSBS24": RACK_SBS24, "plateB100": PLATE_B100, "plateB250": PLATE_B250,
                   "rackB100": RACK_B100, "rackB250": RACK_B250}


@dataclass(frozen=True)
class HandledItem:
    """An item as the transfer code sees it: the field names of cell_config.Tube, which every transfer, planning,
    gate and camera function reads (rack_type.tube.*). Meanings for an item:
      od        body diameter (the part that passes the rack's hole)
      length    overall height, cap included
      cap_od    grasp diameter: the cap the fingers close on
      cap_h     2 x (length - pinch height): every existing "length - cap_h / 2" (the pinch height above the base,
                which for a tube is the cap's mid-height) then lands on the item's pinch height. It is not the cap's
                height; the real one is in .item (only the T013 carry-low reads cap_h otherwise, and it is off for items)
      tip_h     0 (no conical tip)"""
    item: Item
    pinch_z: float

    @property
    def name(self):
        return self.item.name

    @property
    def od(self):
        return 2 * next(p[2] for p in self.item.parts if p[3] == "clear" and p[1] - p[0] > 0.01)

    @property
    def length(self):
        return self.item.length

    @property
    def cap_od(self):
        return self.item.cap_od

    @property
    def cap_h(self):
        return 2 * (self.item.length - self.pinch_z)

    tip_h = 0.0

    @property
    def shell_mass(self):
        return self.item.shell_mass

    @property
    def volume_ml(self):
        return self.item.volume_ml

    def liquid_mass(self, fill):
        return self.item.volume_ml * 1e-3 * fill      # water, 1 g per mL (as cell_config.Tube)

    def mass(self, fill):
        return self.shell_mass + self.liquid_mass(fill)

    def com_z(self, fill):
        """Centre of mass above the base, as add_item distributes the mass: the shell over the parts by height,
        the liquid on the largest part."""
        return item_com_z(self.item, fill)


def item_com_z(item, fill):
    parts = item.parts
    total = sum(p[1] - p[0] for p in parts)
    main = max(range(len(parts)), key=lambda k: (parts[k][1] - parts[k][0]) * parts[k][2] ** 2)
    m = [item.shell_mass * (p[1] - p[0]) / total + (item.volume_ml * 1e-3 * fill if k == main else 0.0)
         for k, p in enumerate(parts)]
    return sum(mk * (p[0] + p[1]) / 2 for mk, p in zip(m, parts)) / sum(m)


HANDLED = {n: HandledItem(i, ITEM_PINCH_Z[n]) for n, i in ITEMS_BY_NAME.items()}


def item_racks():
    """The item cell's racks (cell_config.ITEM_RACKS) as {name: (rack type, centre, filled)}, each rack type carrying
    its HandledItem as .tube, so the transfer code handles items as it handles tubes."""
    import dataclasses
    out = {}
    for name, (type_name, centre, filled) in cfg.ITEM_RACKS.items():
        rt = ITEM_RACK_TYPES[type_name]
        out[name] = (dataclasses.replace(rt, tube=HANDLED[rt.tube.name]), centre, filled)
    return out
