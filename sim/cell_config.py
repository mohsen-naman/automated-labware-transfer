"""Dimensions, layout and assumptions for the ALT tube-handling cell (T002).

All lengths in metres, masses in kilograms. Values marked ASSUMED are
placeholders to replace with measured ones; values marked SOURCE come from
a manufacturer page cited in docs/tasks/T002-cell.md.
"""
from dataclasses import dataclass


@dataclass(frozen=True)
class Tube:
    name: str
    od: float            # outer diameter of the tube body (SOURCE: Corning)
    length: float        # overall length including cap (SOURCE: Corning)
    cap_od: float        # ASSUMED
    cap_h: float         # ASSUMED
    tip_h: float         # ASSUMED height of the conical tip, modelled as a narrow cylinder
    tip_r: float         # ASSUMED
    shell_mass: float    # ASSUMED empty tube plus cap
    volume_ml: float
    cap_rgba: tuple

    @property
    def body_h(self):
        return self.length - self.cap_h - self.tip_h

    def liquid_mass(self, fill):
        return self.volume_ml * 1e-3 * fill   # water, 1 g per mL


TUBE_15 = Tube("15ml", od=0.017, length=0.120, cap_od=0.021, cap_h=0.013, tip_h=0.022,
               tip_r=0.004, shell_mass=0.007, volume_ml=15, cap_rgba=(0.95, 0.45, 0.10, 1))
TUBE_50 = Tube("50ml", od=0.030, length=0.115, cap_od=0.034, cap_h=0.015, tip_h=0.020,
               tip_r=0.006, shell_mass=0.013, volume_ml=50, cap_rgba=(0.93, 0.93, 0.93, 1))

FILLS = (0.0, 0.5, 1.0)   # empty, half, full; assigned to slots in this repeating order


@dataclass(frozen=True)
class RackType:
    name: str
    tube: Tube
    nx: int              # slots along x
    ny: int              # slots along y
    pitch: float         # slot spacing: cap_od + 2 x (3 mm clearance + 8 mm pad + 3 mm margin), rounded up
    hole: float          # tube od + 3 mm
    grid_z: float        # top of the support grid above the rack base
    base_t: float = 0.004
    grid_t: float = 0.004

    @property
    def bar(self):
        return self.pitch - self.hole

    @property
    def size_xy(self):
        return (self.nx * self.pitch + self.bar, self.ny * self.pitch + self.bar)


RACK_15 = RackType("rack15", TUBE_15, nx=4, ny=6, pitch=0.036, hole=0.020, grid_z=0.065)
RACK_50 = RackType("rack50", TUBE_50, nx=3, ny=4, pitch=0.050, hole=0.033, grid_z=0.055)

# Robot base at the origin on the table top (z = 0). Racks sit on the table.
RACKS = {
    "r15_src": (RACK_15, (0.42, -0.36), True),    # (type, centre xy, filled at start)
    "r15_dst": (RACK_15, (0.52, 0.00), False),
    "r15_aux": (RACK_15, (0.42, 0.36), False),
    "r50_src": (RACK_50, (0.05, -0.50), True),
    "r50_dst": (RACK_50, (0.05, 0.50), False),
    "r50_aux": (RACK_50, (-0.50, 0.00), False),
}

TABLE_HALF = (0.80, 0.80, 0.02)
FLOOR_Z = -0.75

# Grasp: the pads close on the cap; the pinch point sits at the cap's mid-height.
PAD_THICKNESS = 0.008
GRASP_CLEARANCE = 0.003      # pad inner face to cap, each side, before closing
PREGRASP_LIFT = 0.08         # approach starts this far above the grasp
LIFT_HEIGHT = 0.12

ARM_JOINTS = ("shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
              "wrist_1_joint", "wrist_2_joint", "wrist_3_joint")
ARM_ACTUATORS = ("shoulder_pan", "shoulder_lift", "elbow", "wrist_1", "wrist_2", "wrist_3")
HOME = (-1.5708, -1.5708, 1.5708, -1.5708, -1.5708, 0.0)
GRIPPER_ACTUATOR = "gripper/fingers_actuator"
PINCH_SITE = "gripper/pinch"

# Cameras: name, position, look-at target.
CAMERAS = (
    ("overview", (1.35, -1.15, 1.05), (0.10, 0.00, 0.05)),
    ("front", (1.45, 0.00, 0.50), (0.20, 0.00, 0.05)),
    ("top", (0.05, 0.00, 1.80), (0.05, 0.00, 0.00)),
)
RENDER_SIZE = (1280, 720)

# Supervisor camera (T006): a fixed RGB-D camera straight above the cell, as lab cells commonly have.
# Name, position, look-at target, vertical field of view (degrees), image size (width, height).
SUPERVISOR_CAMERA = ("rack_rgbd", (0.0, 0.0, 1.60), (0.0, 0.0, 0.0), 50.0, (1280, 720))
# Roll about the camera's own axis (T008b). With 0 degrees the rack grid bars lie parallel to the pixel
# rows (about 2 mm per pixel), so a sub-pixel shift flips every bar edge at once: empty-rack offsets were
# noisy (0.4-0.9 mm std). 7 degrees breaks that alignment (0.01-0.07 mm in development).
SUPERVISOR_CAMERA_ROLL_DEG = 7.0

# Main camera (T009, D29): a fixed RGB-D camera at the front-right corner of the table, about 34 degrees above
# the horizontal, that sees the whole workstation and the gripper with the held tube from the side. The overhead
# rack_rgbd camera cannot be the main camera: from straight above, the wrist and the gripper hide the held tube
# (tools/t009_camera_check.py). Name, position, look-at target, vertical field of view (degrees), image size.
# Off by default, so the cell of every earlier study (T002-T013) is built unchanged; tools that use it set
# MAIN_CAMERA_ENABLED = True before building the cell.
MAIN_CAMERA = ("main_rgbd", (1.35, -1.25, 1.30), (0.05, 0.00, 0.05), 55.0, (1280, 720))
MAIN_CAMERA_ENABLED = False

# T024 (D61): the rack orientation mark, a raised L-shaped bracket on each rack's A1 corner (slot [0, 0]), which the
# overhead depth camera and the AI agent read. Off by default: version 2 (T022, T023) keeps the unmarked racks, and
# every earlier study builds unchanged. Tools that use it set RACK_MARK = True before building the cell. Geometry in
# sim/cell.py _add_mark; the design reasoning in docs/T024-ai-agent.md.
RACK_MARK = False
MARK_H = 0.015           # the mark's top stands this far above the rack's grid top
MARK_RGBA = (0.10, 0.25, 0.75, 1)

# T032 (D64): the Intel RealSense D455 cameras of docs/T032-d455-model.md §9 (the noise model, rate and latency are in
# sim/camera_stream.py, D455). Name, position, look-at target, vertical field of view (degrees), image size. Each is a
# new MuJoCo camera, added only when its flag is set before the cell is built: off by default, so the tube cell and
# rack_rgbd (fovy 50, read by supervisor/vision.py and supervisor/agent_id.py) are unchanged. A camera has no dynamics.
D455_OVERHEAD = ("d455_overhead", (0.0, 0.0, 1.60), (0.0, 0.0, 0.0), 58.0, (1280, 720))
D455_OVERHEAD_ROLL_DEG = 7.0        # the T008b de-aliasing roll (Main Reviewer, T032 step 1 review)
D455_OVERHEAD_ENABLED = False
D455_CORNER = ("d455_corner", (1.10, -1.10, 1.60), (0.0, 0.0, 0.0), 58.0, (1280, 720))
D455_CORNER_ROLL_DEG = 0.0
D455_CORNER_ENABLED = False

# T034 (D64): the item cell, for cryovials and media bottles (docs/T034-items-design.md, section 7). Off by default:
# the tube cell and every earlier study build unchanged. controller/items.enable() sets it, with the item settings,
# before the cell is built. Rack types are named as in labware.RACK_TYPES (labware imports this module).
ITEM_CELL = False
# Owner's decisions (10 December 2026): the cryovials in a standard SBS 24-position rack, alternate rows used; the
# bottles on the bench in low locating plates (labware.ITEM_RACK_TYPES). The test racks rackC2, rackB100 and rackB250
# can still be named here.
# T034 step 10 (D89): each source in front of the robot (+y, the arm's HOME direction), near (0.50 m from the base
# axis), its destination on the opposite side of the table, far (0.58 m): every transfer crosses the table, a base turn
# of 162 to 180 degrees. Spots of tools/t034_layout.py (FR, FL, F near; BL, BR, B far). Tests draw the positions per
# job from the same spots (t034_layout); these are the default, the page's and the demo's.
ITEM_RACKS = {
    "c2_src": ("rackSBS24", (0.3536, 0.3536), True),     # (holder type, centre xy, filled at start)
    "c2_dst": ("rackSBS24", (-0.4101, -0.4101), False),
    "b100_src": ("plateB100", (-0.3536, 0.3536), True),
    "b100_dst": ("plateB100", (0.4101, -0.4101), False),
    "b250_src": ("plateB250", (0.0, 0.50), True),
    "b250_dst": ("plateB250", (0.0, -0.58), False),
}
