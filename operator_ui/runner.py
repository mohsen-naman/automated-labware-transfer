"""Labware Transfer job runner (T035 step 2): runs one job order on the simulated cell and writes its report.

It reuses the tube system as it is: the robot's settings of version 2 (tools/t008_study.py apply_study("V2")), the
Job and transfer of tools/t007_recovery_check.py, the camera checks, the recovery and the outcomes. It adds only the
operator layer (docs/T035-design.md):
  pre-start check   the camera's check from the arm's resting pose (no motion), then again from the look pose
                    after Start, before the first tube
  messages          one per outcome that needs one (§4 of the design), levels info, notice, stop, attention
  pause, stop       Pause and Stop between tubes; after a stop: Continue, Skip or Stop job
  held tube         the owner's procedure (10 December 2026): the arm stays locked, the operator takes the tube out
                    and presses "Tube removed", the robot checks its gripper is empty (finger opening and camera),
                    asks "Area clear?", and moves only after Continue, slowly at first
  rack swap         when a job has more loads: the source rack done, the operator swaps the racks, the camera
                    checks the new racks before anything moves
  report            JSON, from what the robot knows only; printable HTML and CSV come from the JSON (report.py)

The operator is an object with the methods of `Operator` below. Development checks script it
(tools/t035_check.py); step 3 connects it to the screens. Nothing here reads the simulator's truth: the robot's
knowledge is the controller's outcomes and actions, its joint and gripper readings, the overhead camera and the
corner D455 camera.

One clock (step 3): the job clock runs with the cell's simulated time while the cell works and with the operator's
waiting time while it waits for an answer. Started, every message time and Finished are read from it, so Finished
minus Started is the working time plus the waiting time, exactly. The simulation's scoring pause after each tube
(t007 finish(), SETTLE_AFTER_S) is not the robot's work and is left out of the working time.
"""
import datetime as dt
import math
import re
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "sim"), str(ROOT / "controller"), str(ROOT / "supervisor"), str(ROOT / "tools")]

import numpy as np  # noqa: E402

import camera_stream as cs  # noqa: E402
from agent_id import CameraCalib  # noqa: E402

import t008_study as t8  # noqa: E402
import t007_recovery_check as t7  # noqa: E402
import cell_config as cfg  # noqa: E402
import fusion  # noqa: E402
import recovery  # noqa: E402
import vision  # noqa: E402
import transfer as tr  # noqa: E402
from arm_control import V_TRANSIT  # noqa: E402
from cell import slot_xy  # noqa: E402

PRODUCT = "V2"               # the robot's settings: version 2 (D52, D53, D59), as the published page describes it
RACK_NAMES = {"r15_src": "Source 15 mL", "r15_dst": "Destination 15 mL", "r15_aux": "Spare 15 mL",
              "r50_src": "Source 50 mL", "r50_dst": "Destination 50 mL", "r50_aux": "Spare 50 mL",
              # step 8 (D78): the item cell's holders (cell_config.ITEM_RACKS)
              "c2_src": "Source vial rack", "c2_dst": "Destination vial rack",
              "b100_src": "Source 100 mL plate", "b100_dst": "Destination 100 mL plate",
              "b250_src": "Source 250 mL plate", "b250_dst": "Destination 250 mL plate"}
# Step 8 (D78): what the job screen offers. A tube size runs on the tube cell (as before); an item type on the item cell
# (controller/items.py, behind cell_config.ITEM_CELL), with its holders. word: the operator's word for one of them;
# holder: the word for its holder.
ITEM_TYPES = {
    "cryo2": {"label": "2 mL cryovial", "word": "vial", "words": "vials", "holder": "rack", "racks": ("c2_src", "c2_dst")},
    "bottle100": {"label": "100 mL bottle", "word": "bottle", "words": "bottles", "holder": "plate",
                  "racks": ("b100_src", "b100_dst")},
    "bottle250": {"label": "250 mL bottle", "word": "bottle", "words": "bottles", "holder": "plate",
                  "racks": ("b250_src", "b250_dst")},
}
TUBE_TYPES = {15: {"label": "15 mL tube", "word": "tube", "words": "tubes", "holder": "rack",
                   "racks": ("r15_src", "r15_dst")},
              50: {"label": "50 mL tube", "word": "tube", "words": "tubes", "holder": "rack",
                   "racks": ("r50_src", "r50_dst")}}
ROW_LETTER_TYPES = ("rackSBS24",)   # holders named as an SBS plate: letter = row (j, front to back), number = column
CELL = "tubes"               # configure(): "tubes" (the tube cell) or "items" (the item cell)
ITEM_SETUP = None            # the item cell's settings, as tools/t034_check.setup() applied them (run record)
DEFER = True                 # item jobs: a transfer the item cell defers is taken again later (Runner.run_load)
ROWS = "ABCD"
RESUME_SPEED = 0.25          # after a stop the first move (to the look pose) runs at this fraction of transit speed
HOME_TOL_RAD = 0.02          # the arm is "at its resting pose" within this, every joint
SWAP_RELOOK_DEG = 5.0        # ASSUMED (step 12): the swap check's second look, the look pose turned about the arm's
                             # base axis this far away from the holder it could not see. Development: from the item
                             # look pose the forearm hides C1 to C3 of the destination vial rack (base -2 degrees: all seen)
GAP_OPEN_MARGIN_MM = 4.0     # gripper "open": finger gap at least the cap diameter plus this
EMPTY_GAP_BELOW_MM = 3.0     # gripper "empty" after a held-tube stop: finger gap below the tube body minus this
TUBE_SEEN_MIN_POINTS = 15    # camera: this many depth points inside the held tube's cylinder mean a tube is there
MAX_EMPTY_CHECKS = 3         # after this many "not empty" answers the job ends, the arm locked
IN_SOURCE_ENDS = ("returned", "skipped_by_operator", "not_attempted", "excluded", "stopped_here")
LOCK_SETTLE_S = 0.3          # the fingers settle this long (the arm holds still) before the gripper is read


def configure(cell="tubes"):
    """Set every module switch to the product settings (and nothing else). Call before building the cell.
    cell "items" (step 8, D78): the item cell of T034 as its own tool sets it up (tools/t034_check.setup(): version 2,
    controller/items.enable() behind cell_config.ITEM_CELL, the item-aware substitutions and the item cell's
    recoveries, tools/t034_recover.py). One cell per process: the two cells' settings are module switches."""
    global CELL, ITEM_SETUP
    if cell == "items":
        import t034_check
        ITEM_SETUP = t034_check.setup()
        CELL = "items"
        return
    CELL = "tubes"
    t8.apply_study(PRODUCT)
    cfg.D455_CORNER_ENABLED = True   # D66: the corner D455 (a camera has no dynamics: nothing physical changes)


def build_cell(out_dir):
    """The simulated cell, as tools/t008_study.py main() builds it (the item cell: as tools/t034_check.py builds it,
    with the held item's weight compensated)."""
    if CELL == "items":
        import t034_check
        Path(out_dir).mkdir(parents=True, exist_ok=True)
        return t034_check.build(Path(out_dir))
    from planner import Planner
    from t002_cell_check import check_gripper_calibration
    from t003_grasp_check import GravCell, PLAN_MARGIN, measure_open_grip
    Path(out_dir).mkdir(parents=True, exist_ok=True)
    cell = GravCell(Path(out_dir))
    cell.planner = Planner(cell.model, cfg.PINCH_SITE, cfg.ARM_JOINTS, PLAN_MARGIN)
    cell.nominal_body_pos = cell.model.body_pos.copy()
    check_gripper_calibration(cell)
    measure_open_grip(cell)
    return cell


def row_letters(rack):
    """An SBS-format holder (ROW_LETTER_TYPES) is named as SBS plates are: rows A to D from the front, columns 1 to 6
    from the left. Every other holder as the tube racks: letters from the left, numbers from the front."""
    return rack is not None and rack in cfg.RACKS and cfg.RACKS[rack][0].name in ROW_LETTER_TYPES


def slot_name(slot, rack=None):
    if row_letters(rack):
        return f"{ROWS[slot[1]]}{slot[0] + 1}"
    return f"{ROWS[slot[0]]}{slot[1] + 1}"


def slot_index(name, rack=None):
    if row_letters(rack):
        return int(name[1:]) - 1, ROWS.index(name[0])
    return ROWS.index(name[0]), int(name[1:]) - 1


def run_key(rack, slot):
    """The run order: by name (A1, A2, ... then B1 ...)."""
    return (slot[1], slot[0]) if row_letters(rack) else tuple(slot)


def rack_slots(rack):
    """The holder's positions that are used (cell.holder_slots: every one, or an SBS rack's rows A and C)."""
    from cell import holder_slots
    return holder_slots(cfg.RACKS[rack][0])


def item_type(order):
    """The order's item type: TUBE_TYPES[size] or ITEM_TYPES[item]."""
    return ITEM_TYPES[order["item"]] if order.get("item") else TUBE_TYPES[order["tube_size_ml"]]


def itemize(text, kind):
    """A tube text in an item's words (tube to vial or bottle, rack to plate). The tube cell's texts are unchanged."""
    if kind is None or kind["word"] == "tube":
        return text
    if isinstance(text, (list, tuple)):
        return type(text)(itemize(x, kind) for x in text)
    if text is None:
        return None
    w, ws, h = kind["word"], kind["words"], kind["holder"]
    for a, b in (("tubes", ws), ("tube", w), ("racks", h + "s"), ("rack", h)):
        text = re.sub(r"\b" + a + r"\b", b, text)
        text = re.sub(r"\b" + a.capitalize() + r"\b", b.capitalize(), text)
    return text


class Operator:
    """What the runner asks the operator. The default answers run a job straight through (Continue, Area clear)."""

    def before_tube(self, runner, line):          # between tubes: None, "pause" or "stop"
        return None

    def paused(self, runner):                     # while paused: "resume" or "stop"
        return "resume"

    def precheck(self, runner, msg):              # something to fix: "check_again", "start_anyway" or "back"
        return "start_anyway"

    def ready(self, runner, check):               # the check before start passed: "start" or "back"
        return "start"

    def stop(self, runner, msg):                  # a stop: "continue", "skip" or "stop"
        return "stop"

    def remove_tube(self, runner, msg):           # held tube: the operator takes it out; "tube_removed" or "stop"
        return "stop"

    def area_clear(self, runner, msg):            # before the first move after a stop: True (Continue) or False
        return True

    def notice(self, runner, msg):                # a notice: seen (the robot does not wait)
        return "continue"

    def swap(self, runner, msg):                  # rack swap: "continue" (racks swapped) or "stop"
        return "stop"


class JobOrderError(ValueError):
    pass


def tube_pairs(order):
    """The (from slot, to slot) pairs of a job order, in run order (rows: A1, A2, ... then B1 ...)."""
    src, dst = order["from_rack"], order["to_rack"]
    if src not in cfg.RACKS or dst not in cfg.RACKS:
        raise JobOrderError("unknown rack")
    rs, rd = cfg.RACKS[src][0], cfg.RACKS[dst][0]
    if order.get("item"):                       # step 8: an item job, on the item cell
        if order["item"] not in ITEM_TYPES or rs.tube.name != order["item"] or rd.tube.name != order["item"]:
            raise JobOrderError("holder and item type differ")
    else:
        size = {"rack15": 15, "rack50": 50}
        if size.get(rs.name) != order["tube_size_ml"] or size.get(rd.name) != order["tube_size_ml"]:
            raise JobOrderError("rack size and tube size differ")
    if src == dst:
        raise JobOrderError("from and to are the same rack")
    if order["tubes"] == "all":
        pairs = [(s, s) for s in rack_slots(src)]
        if order.get("item"):
            pairs.sort(key=lambda p: run_key(src, p[0]))
    else:
        try:
            pairs = [(slot_index(p["from"], src), slot_index(p["to"], dst)) for p in order["tubes"]]
        except (ValueError, IndexError, KeyError, TypeError):
            raise JobOrderError("a slot name is not valid") from None
        pairs.sort(key=lambda p: run_key(src, p[0]))
    if len({p[0] for p in pairs}) != len(pairs) or len({p[1] for p in pairs}) != len(pairs):
        raise JobOrderError("a slot is used twice")
    for a, b in pairs:
        if a not in rack_slots(src) or b not in rack_slots(dst):
            raise JobOrderError("a slot is outside its rack")
    return pairs


# ---- messages (docs/T035-design.md §4) -------------------------------------------------------------------------

HELD_GATES = ("rack_moved", "pre_place", "lower", "tilt", "release")


def _dst_from_outcome(outcome):
    """The destination slot named in a D59 outcome string ('... r15_dst [1, 2] ...'), as (rack, (i, j))."""
    try:
        part = outcome.split("destination ", 1)[1]
        rack, rest = part.split(" [", 1)
        i, j = rest.split("]", 1)[0].split(", ")
        return rack, (int(i), int(j))
    except (IndexError, ValueError):
        return None, None


def message_for(outcome, actions, src, slot, dst, to_slot, size_ml):
    """(code, level) for one transfer's outcome and actions, or None when it needs no message."""
    o, a = outcome or "", actions or []
    if o.startswith("placed"):
        if o == "placed in spare slot":
            return "placed_in_spare", "notice"
        if o == "placed after put_back and regrasp":
            return "regrasp", "info"
        if o == "placed after tilt correction":
            return "tilt_corrected", "info"
        if o == "placed after set-down and regrasp":
            return "set_down", "info"
        if "reseat" in a:
            return "reseated", "info"
        if "relocate" in a:
            return "rack_found", "info"
        return None
    if o == "skipped: source empty":
        return "tube_missing", "notice"
    if o.startswith("operator notified:"):
        if " occupied," in o:
            return "destination_occupied", "notice"
        if " not confirmed," in o:
            return "destination_unconfirmed", "notice"
        return "destination_no_path", "notice"
    if o.startswith("operator called"):
        table = {
            "operator called: grasp failed": "grasp_failed",
            "operator called: no safe regrasp": "no_safe_regrasp",
            "operator called after put_back": "put_back_unconfirmed",
            "operator called: source slot not seen": "source_not_seen",
            "operator called: unclear": "source_not_seen",
            "operator called: wrong_tube": "wrong_tube",
            "operator called: source_empty": "tube_lost",
            "operator called: rack moved, not re-localised": "rack_not_found",
            "operator called: rack_moved": "rack_not_found_holding",
            "operator called: pre_place": "destination_unclear",
            "operator called: lower": "lower_blocked",
            "operator called: tilt": "tilt_not_corrected",
            "operator called: release": "release_unsafe",
            "operator called: no put-back path": "no_safe_path",
            "operator called: no safe path": "no_safe_path",
            "operator called": "held_by_body",
        }
        if o in table:
            return table[o], "stop"
        if "tube returned to its source slot, not confirmed seated" in o:
            return "returned_unconfirmed", "stop"
        if o.startswith("operator called after carry_low") or o == "operator called: no safe low place":
            return "carry_low_stop", "stop"
        return "stop_other", "stop"
    return None


# Step 8 (D78): the item cell's own recoveries (tools/t034_recover.py) and its operator calls that the tube cell does not
# have. The tube outcomes keep message_for's codes (in the item's words).
ITEM_DEST_CODES = ("reseated_after_look", "set_down_table", "left_slot_repicked", "dropped_repicked",
                   "placement_unconfirmed")


def item_message_for(outcome, actions, held=False):
    """(code, level) for an item cell's transfer, or None: its own recoveries first, then message_for's codes. held:
    the arm still holds the item when the transfer ends (the controller's attachment), recorded with the attempt."""
    o, a = outcome or "", actions or []
    if o == "placed after re-seat":
        return "reseated_after_look", "info"
    if o == "placed after re-pick from the table":
        if "set_down_table" in a:
            return "set_down_table", "info"
        if "item_left_slot" in a:
            return "left_slot_repicked", "info"
        return "dropped_repicked", "info"
    mk = message_for(o, a, None, None, None, None, None)
    if mk is not None and mk[0] == "stop_other":
        if held:
            return "item_held", "stop"
        if o.startswith("operator called: placement"):
            return "placement_unconfirmed", "stop"
        if "bottle" in o:
            return "item_on_table", "stop"
    return mk


def after_place_of(res):
    """The item cell's looks after the place in one transfer's result (tools/t034_recover.py after_place_look): the
    look after the placement (res "after_place") and the look after a recovery's own placement, a re-seat or a re-pick
    from the table (res "recovery" "after_place"). The last look's state, the number of looks, and whether the arm
    went to the look pose for one. None when the cell did not look (nothing placed)."""
    looks = [x for x in (res.get("after_place"), (res.get("recovery") or {}).get("after_place")) if x]
    if not looks:
        return None
    return {"state": looks[-1].get("state"), "looks": sum(x.get("looks") or 1 for x in looks),
            "parked": any(bool(x.get("parked")) for x in looks)}


def item_message_text(code, s, t, S, D, kind, outcome=""):
    """The item cell's own messages: title, what happened, what the robot did, what to do."""
    w, W = kind["word"], kind["word"].capitalize()
    texts = {
        "reseated_after_look": (f"{W} {s} was not seated: picked up and placed again",
                                f"The camera's look after the place did not see {w} {s} seated in {D} {t}.",
                                f"Picked the {w} up again and placed it in {D} {t}; the camera then saw it seated.",
                                "Nothing."),
        "set_down_table": (f"{W} {s} slipped in the gripper: set down, picked up again and placed",
                           f"The grip on {w} {s} weakened during the carry.",
                           f"Set the {w} down on the table, found it standing, picked it up again and placed it in "
                           f"{D} {t}.", "Nothing."),
        "left_slot_repicked": (f"{W} {s} fell out of {t}: found on the table and placed again",
                               f"The camera's look after the place saw {D} {t} empty.",
                               f"Found the {w} standing on the table, picked it up and placed it in {D} {t}.",
                               "Nothing."),
        "dropped_repicked": (f"{W} {s} dropped: found on the table and placed",
                             f"The gripper lost {w} {s}.",
                             f"Found the {w} standing on the table, picked it up and placed it in {D} {t}.",
                             "Check the table for spilled liquid after the job."),
        "placement_unconfirmed": (f"{W} {s} placed in {t}, but not confirmed seated",
                                  f"The camera's look after the place did not see {w} {s} seated in {D} {t}.",
                                  "Holding still. Nothing is in the gripper.",
                                  [f"Push {w} {s} fully down into {D} {t}.", "Press Continue to go on, or Stop job."]),
        "item_on_table": (f"{W} {s} left the gripper and could not be picked up again",
                          f"{W} {s} left the gripper, and the robot could not pick it up again safely.",
                          "Holding still. Nothing is in the gripper.",
                          [f"Find {w} {s} on the table and take it away.", "Press Skip to go on, or Stop job."]),
        "deferred": (f"{W} {s}: deferred, done later",
                     f"A holder was found moved, and the robot had no drop-safe route for {w} {s} yet.",
                     f"Left {w} {s} in its slot; the robot moves the others first and comes back to it.", "Nothing."),
        "item_held": (f"{W} {s} is held in the gripper and could not be put down",
                      f"The grip on {w} {s} weakened, and the robot could not put it down safely.",
                      f"Stopped, holding {w} {s}. The arm is locked.",
                      [f"Hold the {w}, then take it out of the gripper.", f"Press {W} removed."]),
    }
    return texts[code]


# The messages about the destination: their Where is the destination slot (step 5). Every other message is about the
# tube in its source slot, or the source rack, and its Where is the source slot.
DEST_CODES = ("destination_occupied", "destination_unconfirmed", "destination_no_path", "placed_in_spare",
              "tube_lost", "rack_not_found_holding", "destination_unclear", "lower_blocked", "release_unsafe")


def where_of(code, src, slot, dst, to_slot, outcome=""):
    """The rack and slot a message is about, as {"rack", "slot"}, or None."""
    if (code in DEST_CODES or code in ITEM_DEST_CODES) and dst is not None and to_slot is not None:
        r, ds = (_dst_from_outcome(outcome) if code.startswith("destination_") else (None, None))
        rack = r if ds is not None and r in RACK_NAMES else dst
        return {"rack": rack, "slot": slot_name(ds if ds is not None else to_slot, rack)}
    if slot is not None:
        return {"rack": src, "slot": slot_name(slot, src)}
    return None


def message_text(code, src, slot, dst, to_slot, size_ml, outcome="", kind=None):
    """Title, what happened, what the robot did, what to do (plain words, rack and slot). kind: the item type of an
    item job (ITEM_TYPES; step 8): the same texts in the item's words, and the item cell's own messages."""
    s, t = slot_name(slot, src), slot_name(to_slot, dst)
    S, D = f"{RACK_NAMES[src]}", f"{RACK_NAMES[dst]}"
    if code in ("destination_occupied", "destination_unconfirmed", "destination_no_path", "returned_unconfirmed"):
        r, ds = _dst_from_outcome(outcome)
        if ds is not None:
            t, D = slot_name(ds, r), RACK_NAMES.get(r, D)
    if kind is not None and kind["word"] != "tube":
        if code in ITEM_DEST_CODES or code in ("item_on_table", "item_held", "deferred"):
            return item_message_text(code, s, t, S, D, kind, outcome)
        if code == "wrong_tube":
            return (f"The {kind['word']} in {s} is not a {kind['label']}", f"The cap in {S} {s} has the wrong size.",
                    "Holding still. Nothing is in the gripper.",
                    [f"Take the item out of {s}, or put the right {kind['word']} in.",
                     "Press Continue to look again, or Skip."])
        return itemize(message_text(code, src, slot, dst, to_slot, size_ml, outcome), kind)
    texts = {
        "regrasp": (f"Weak grip on {s}: put back and grasped again", f"The grip weakened as tube {s} was lifted.",
                    f"Put the tube back in its slot, looked, grasped it again and placed it in {D} {t}.", "Nothing."),
        "tilt_corrected": (f"Tube {s} tilted in the gripper: straightened and placed",
                           f"Tube {s} tilted in the gripper during the carry.",
                           f"Showed the tube to the camera, straightened it and placed it in {D} {t}.", "Nothing."),
        "set_down": (f"Tube {s} slipped in the gripper: set down, grasped again and placed",
                     f"Tube {s} slipped in the gripper.", f"Set it down, grasped it again and placed it in {D} {t}.",
                     "Nothing."),
        "reseated": (f"Grip weakened while placing {s}: picked up and placed again",
                     "The grip weakened during the place.", f"Picked the tube up again and placed it in {D} {t}.",
                     "Nothing."),
        "rack_found": ("A rack moved: found again", "A rack was not where the robot expected it.",
                       "The camera found the rack in its new place; the job goes on there.", "Nothing."),
        "placed_in_spare": (f"{D} {t} not empty: tube placed in a spare slot", f"{D} {t} was not empty.",
                            "Placed the tube in a spare rack slot.", "Check the spare rack after the job."),
        "tube_missing": (f"Source {s} is empty", f"The camera saw no tube in {S}, slot {s}.", f"Skipped {s}.",
                         f"Check where tube {s} is."),
        "destination_occupied": (f"Destination {t} is not empty", f"Another tube was already standing in {D}, slot {t}.",
                                 f"Put the tube back in its own slot, {S} {s}, and checked it is seated. "
                                 "This tube is not moved.",
                                 f"Nothing now. After the job, take the extra tube out of {D} {t}, then move tube {s}."),
        "destination_unconfirmed": (f"Destination {t} could not be confirmed free",
                                    f"The camera could not confirm {D} {t} is free.",
                                    f"Put the tube back in its own slot, {S} {s}. This tube is not moved.",
                                    f"After the job, check {D} {t}."),
        "destination_no_path": (f"No safe path to Destination {t}", f"The arm found no safe way to {D} {t}.",
                                f"Put the tube back in its own slot, {S} {s}. This tube is not moved.",
                                f"After the job, check {D} {t}."),
        "grasp_failed": (f"Tube {s} could not be gripped", f"The gripper closed on tube {s} but did not hold its cap.",
                         f"Opened the gripper and moved clear. Tube {s} is still in {S} {s}. Nothing is in the gripper.",
                         [f"Check tube {s}: cap on, standing upright, pushed fully down into its slot.",
                          f"Press Continue to try {s} again, or Skip to leave it in place."]),
        "no_safe_regrasp": (f"Tube {s} put back, but no safe way to grasp it again",
                            "The grip weakened and the tube was put back.",
                            f"Moved clear. Tube {s} is in {S} {s}.",
                            [f"Check tube {s} stands upright.", f"Press Continue to try {s} again, or Skip."]),
        "put_back_unconfirmed": (f"Tube {s} put back, but the camera cannot confirm it",
                                 "The grip weakened and the tube was put back.", f"Moved clear of {S} {s}.",
                                 [f"Push tube {s} fully down into its slot.", f"Press Continue to try {s} again, or Skip."]),
        "source_not_seen": (f"The camera cannot see {S} {s}", f"Slot {s} was hidden from the camera, twice.",
                            "Holding still. Nothing is in the gripper.",
                            ["Remove anything over the rack (a hand, a glove, paper).",
                             f"Press Continue to look again, or Skip to leave {s}."]),
        "wrong_tube": (f"The tube in {s} is not {size_ml} mL", f"The cap in {S} {s} has the wrong size.",
                       "Holding still. Nothing is in the gripper.",
                       [f"Take the tube out of {s}, or put the right tube in.", "Press Continue to look again, or Skip."]),
        "tube_lost": (f"Tube {s} is not in {D} {t} any more", "The tube the robot had placed is not in its slot.",
                      "Holding still.", ["Find the tube.", "Press Skip to go on, or Stop job."]),
        "returned_unconfirmed": (f"Tube put back in {s}, but the camera cannot confirm it is seated",
                                 f"{D} {t} was not empty; the tube was put back.", "Holding still.",
                                 [f"Push tube {s} fully down into its slot. It is not moved.", "Press Continue to go on."]),
        "rack_not_found": (f"{S} moved and could not be found", f"{S} is not where the robot expected it, and the "
                           "camera could not find it on the table.", "Holding still. Nothing is in the gripper.",
                           ["Put the rack flat on the table where the camera can see it.",
                            "Press Continue to look again, Skip to leave this tube, or Stop job."]),
        "rack_not_found_holding": (f"{D} moved and could not be found; the robot holds tube {s}",
                                   f"{D} is not where the robot expected it, and the camera could not find it.",
                                   f"Stopped, holding tube {s}. The arm is locked.",
                                   [f"Take tube {s} out of the gripper.", f"Put {D} back in its place.",
                                    "Press Tube removed."]),
        "destination_unclear": (f"Destination {t} cannot be checked; the robot holds tube {s}",
                                f"The camera could not check {D} {t}.", f"Stopped, holding tube {s}. The arm is locked.",
                                [f"Take tube {s} out of the gripper.", "Clear the camera's view of the rack.",
                                 "Press Tube removed."]),
        "lower_blocked": (f"Tube {s} met resistance going into {t}", f"The tube pushed on something in {D} {t}.",
                          f"Stopped, holding tube {s}. The arm is locked.",
                          [f"Take tube {s} out of the gripper.", f"Check {D} {t}.", "Press Tube removed."]),
        "tilt_not_corrected": (f"Tube {s} is tilted in the gripper and could not be straightened",
                               "The tube tilted in the gripper.", f"Stopped, holding tube {s}. The arm is locked.",
                               [f"Take tube {s} out of the gripper.", "Press Tube removed."]),
        "release_unsafe": (f"Not safe to open the gripper over {t}", "A check failed just before the release.",
                           f"Stopped, holding tube {s}. The arm is locked.",
                           [f"Take tube {s} out of the gripper.", "Press Tube removed."]),
        "no_safe_path": ("No safe path for the arm", f"The arm found no safe path while moving tube {s}.",
                         "Stopped. The arm is locked.", [f"If tube {s} is in the gripper, take it out.",
                                                         "Press Tube removed."]),
        "held_by_body": (f"Tube {s} slipped down in the gripper", "The tube slid down and hangs in the fingers.",
                         "Stopped, holding the tube. The arm is locked.",
                         ["Hold the tube, then take it out of the gripper.", "Press Tube removed."]),
        "carry_low_stop": (f"Tube {s} slipped in the gripper and could not be placed", "The tube slid in the gripper.",
                           "Stopped. The arm is locked.", [f"Take tube {s} out of the gripper.", "Press Tube removed."]),
        "stop_other": (f"Stopped at tube {s}", "A check stopped the robot.", "Stopped. The arm is locked.",
                       ["Check the tube and the racks.", "Press Continue, Skip or Stop job."]),
    }
    return texts[code]


# ---- the robot's own readings ----------------------------------------------------------------------------------

def finger_gap_mm(job):
    from t003_grasp_check import arm_q, grip_q
    return float(job.sup.finger_gap_mm(arm_q(job.cell, job.d), grip_q(job.cell, job.d)))


def pinch_xyz(job):
    """The pinch point from the arm's joint readings (forward kinematics of the robot's own model, the planner's)."""
    from t003_grasp_check import arm_q
    p = job.cell.planner
    return p._place(arm_q(job.cell, job.d)).site_xpos[p.site].copy()


class CornerCamera:
    """The corner D455 of D66 (cell_config.D455_CORNER, camera_stream.d455_second_spec) for the held-tube check.
    Noise "ideal" for now; T033 switches the cell to the noisy d455 model. Latency 0: the arm is locked and the scene
    still while the robot looks, so a frame's age does not matter, and the cell's clock does not have to run on to
    release it. The calibration is the mount's (CameraCalib.from_mount), as on a real cell; no simulator pose."""

    def __init__(self, model):
        self.spec = cs.d455_second_spec(noise="ideal", latency_s=0.0)
        self.stream = cs.CameraStream(model, [self.spec])
        s = self.spec
        self.calib = CameraCalib.from_mount(s.pos, s.target, s.fovy_deg, s.size, s.roll_deg)

    def depth(self, d):
        frames = self.stream.poll(d)
        return frames[-1].depth if frames else None

    def close(self):
        self.stream.close()


def tube_points_below_pinch(job, rt, cam):
    """Depth points, seen by the corner camera, inside the cylinder a held tube would fill under the pinch (its
    body, below the cap and the finger pads). A new frame, no motion. The overhead camera cannot see there (the wrist
    and the gripper hide a held tube from straight above, tools/t009_camera_check.py). Returns the count, or None
    when no new frame came."""
    depth = cam.depth(job.d)
    if depth is None:
        return None
    pin = pinch_xyz(job)
    top, bottom = pin[2] - rt.tube.cap_h - 0.008, pin[2] - rt.tube.length + 0.010
    r = rt.tube.od / 2 + 0.004
    P = cam.calib.points(np.nan_to_num(depth, nan=0.0)).reshape(-1, 3)
    ok = np.isfinite(depth).reshape(-1)
    inside = ok & (np.hypot(P[:, 0] - pin[0], P[:, 1] - pin[1]) <= r) & (P[:, 2] >= bottom) & (P[:, 2] <= top)
    return int(inside.sum())


class Runner:
    """One job order on the simulated cell. prepare() makes the job; run() runs it and returns the report."""

    def __init__(self, cell, order, operator=None, conditions=None, start_time=None, wait_clock=None):
        """start_time: the wall time of the job's start (datetime; default: now, at run()). wait_clock: a clock in
        seconds that runs while the operator decides (default time.monotonic; the check tool scripts it)."""
        self.cell, self.order = cell, dict(order)
        self.op = operator or Operator()
        self.cond = conditions
        self.start_time = start_time
        self.wait_clock = wait_clock or time.monotonic
        self.waited, self.settled = 0.0, 0.0
        self.current = None                  # (line, from slot, to slot) of the tube being moved
        self.on_change = []                  # callables run after every state change, message and answer
        self.pairs = tube_pairs(self.order)
        self.src, self.dst = self.order["from_rack"], self.order["to_rack"]
        self.size = self.order.get("tube_size_ml")
        self.item = self.order.get("item")         # step 8: an item job (ITEM_TYPES), else None (a tube job)
        self.kind = item_type(self.order)
        self.rt = cfg.RACKS[self.src][0]
        self.activity = None                       # step 8: the item cell's latest recovery step, as it happens
        self.messages, self.events, self.tubes, self.loads, self.swaps = [], [], [], [], []
        self.state = "idle"
        self.job, self.q = None, None
        self.ended = None

    # -- bookkeeping ------------------------------------------------------------------------------------------
    def working(self):
        """The cell's working time so far: simulated time since the job was made, less the scoring pauses."""
        if self.job is None or not hasattr(self, "t0"):
            return 0.0
        return float(self.job.d.time - self.t0) - self.settled

    def t(self):
        """The job clock, s: working time plus the operator's waiting time."""
        return round(self.working() + self.waited, 3)

    def clock(self, t=None):
        if self.start_time is None:
            return None
        return (self.start_time + dt.timedelta(seconds=self.t() if t is None else t)).strftime("%H:%M:%S")

    def changed(self):
        for f in self.on_change:
            f(self)

    def ask(self, fn, *args):
        """Ask the operator; the time the answer takes is waiting time (the cell's clock stands still)."""
        w0 = self.wait_clock()
        ans = fn(*args)
        waited = max(0.0, self.wait_clock() - w0)
        self.waited += waited
        return ans, waited

    def event(self, **kw):
        self.events.append({"t_job_s": self.t(), "wall": self.clock(), **kw})
        self.changed()

    def set_state(self, state):
        if state != self.state:
            self.state = state
            self.event(state=state)

    def message(self, code, level, line=None, src=None, slot=None, dst=None, to_slot=None, outcome=None, text=None,
                buttons=()):
        if text is None:
            text = message_text(code, src, slot, dst, to_slot, self.size, outcome or "",
                                self.kind if self.item else None)
        title, happened, did, todo = text
        m = {"id": f"M{len(self.messages) + 1}", "level": level, "code": code, "line": line,
             "tube": slot_name(slot, src or self.src) if slot is not None else None,
             "where": where_of(code, src, slot, dst, to_slot, outcome or ""),
             "title": title, "happened": happened, "robot_did": did, "you_do": todo,
             "buttons": list(buttons), "answer": None, "outcome": outcome,
             "t_job_s": self.t(), "wall": self.clock(), "waited_s": 0.0}
        self.messages.append(m)
        self.changed()
        return m

    def answer(self, m, button, waited_s=0.0):
        m["answer"] = button
        m["answered_wall"] = self.clock()
        m["waited_s"] = round(m.get("waited_s", 0.0) + waited_s, 3)
        self.changed()

    # -- job ----------------------------------------------------------------------------------------------------
    def prepare(self):
        """Make the job (and apply the development conditions). The scripted operator may change the cell after
        this and before run(); nothing has moved yet."""
        self.job = t7.Job(self.cell, True, True)
        if self.cond is not None:
            self.cond.apply(self.job)
        if not hasattr(self.job, "true_shift"):
            self.job.true_shift = {}
        self.t0 = float(self.job.d.time)
        if self.item:
            self.follow_recovery()
        return self.job

    # Step 8 (D78): the item cell's recovery steps, shown as they happen. The cell writes each step to its memory
    # (supervisor/memory.py, tools/t034_recover.py log()); the runner reads each record as it is written and changes
    # nothing in it.
    ACTIVITY = {
        "set_down_wanted": "Weak grip: setting the {w} down on the table",
        "put_back_seated": "Put back in its slot",
        "put_back_not_seated": "Put back, not seated: holding it",
        "set_down_table": "Set down on the table: looking for it",
        "table_look": "Looking for the {w} on the table",
        "table_still": "Found standing on the table: picking it up again",
        "repick_grasp": "Picked up again from the table",
        "repick_release": "Placed",
        "recovery_stopped": "A check stopped the recovery",
        "reseat_after_look": "Placed again",
    }
    LOOK_WORDS = {"seated": "seated", "not_seated": "not seated: picking it up and placing it again",
                  "not_placed": "the slot is empty: looking for the {w} on the table", "unclear": "not clear"}

    def follow_recovery(self):
        mem = self.job.mem
        orig = mem.append

        def append(record):
            out = orig(record)
            try:
                self._activity(record)
            except Exception:  # noqa: BLE001  the screens' line only; the cell's record is written already
                pass
            return out
        mem.append = append

    def _activity(self, rec):
        cp, w = rec.get("checkpoint"), self.kind["word"]
        if cp == "after_place_look":
            st = (rec.get("fused") or {}).get("state")
            rack, slot = rec.get("rack"), rec.get("slot")
            sn = slot_name(tuple(slot), rack) if slot is not None else None
            where = f" {RACK_NAMES.get(rack, '')} {sn}" if sn else ""
            text = f"Look after place,{where}: " + self.LOOK_WORDS.get(st, str(st).replace("_", " ")).format(w=w)
            self.activity = {"text": text, "look": st, "wall": self.clock(), "t_job_s": self.t()}
            self.event(robot="look after place", rack=rack, slot=sn, state=st)
            return
        if cp in self.ACTIVITY:
            text = self.ACTIVITY[cp].format(w=w)
            self.activity = {"text": text, "look": None, "wall": self.clock(), "t_job_s": self.t()}
            self.event(robot=text)

    def precheck(self, phase, pairs):
        """The camera's check of the chosen slots (no motion). phase "rest": the arm at its resting pose, before
        Start; "look": from the look pose job.start() went to, before the first tube. Returns (items, problems)."""
        job, items, problems = self.job, [], []
        job.cam.capture(job.d)
        racks = []
        for rack in (self.src, self.dst):
            rt = cfg.RACKS[rack][0]
            pres = vision.rack_presence(job.cam, rt, tr.rack_centre(rack), tr.rack_yaw(rack))
            racks.append((rack, pres["verdict"]))
        bad_racks = [r for r, v in racks if v == "moved"]
        far = self.start_offset_problems() if phase == "look" else []     # step L1: off by more than the clamp
        detail = []
        if bad_racks:
            detail.append("not in their places: " + ", ".join(RACK_NAMES[r] for r in bad_racks))
        if far:
            detail.append(", ".join(RACK_NAMES[r] for r in far) + f" more than {recovery.CLAMP_MM:.0f} mm from "
                          f"{'its place' if len(far) == 1 else 'their places'}: put "
                          f"{'it' if len(far) == 1 else 'them'} back on {'its spot' if len(far) == 1 else 'their spots'}")
        items.append({"name": "racks", "result": "fix" if (bad_racks or far) else "pass",
                      "detail": "; ".join(detail) if detail
                      else f"{RACK_NAMES[self.src]} and {RACK_NAMES[self.dst]} found in their places",
                      **({"off_place": list(far)} if far else {})})
        cap_mm = self.rt.tube.cap_od * 1000
        sn, dn = (lambda x: slot_name(x, self.src)), (lambda x: slot_name(x, self.dst))
        empty, wrong, unseen_src, taken, unseen_dst = [], [], [], [], []
        for a, b in pairs:
            f = fusion.fuse_pre_pick(job.measure(self.src, a), cap_mm)
            {"source_empty": empty, "wrong_tube": wrong, "unclear": unseen_src}.get(f["state"], []).append(a)
            g = fusion.fuse_pre_place(True, job.measure(self.dst, b))
            {"destination_blocked": taken, "retained_destination_unclear": unseen_dst}.get(g["state"], []).append(b)
        n = len(pairs)
        k = self.kind
        if self.item:                              # step 8: the item's words (one type per job)
            items.append({"name": "item_type", "result": "fix" if wrong else "pass",
                          "detail": (f"wrong cap size in {', '.join(map(sn, wrong))}" if wrong
                                     else f"{n - len(empty) - len(unseen_src)} caps measured: all {k['label']}s"),
                          "slots": [sn(s) for s in wrong]})
        else:
            items.append({"name": "tube_size", "result": "fix" if wrong else "pass",
                          "detail": (f"wrong cap size in {', '.join(map(sn, wrong))}" if wrong
                                     else f"{n - len(empty) - len(unseen_src)} caps measured: all {self.size} mL"),
                          "slots": [sn(s) for s in wrong]})
        items.append({"name": "items_to_move" if self.item else "tubes_to_move", "result": "fix" if empty else "pass",
                      "detail": (f"{n - len(empty)} of {n} chosen slots hold a {k['word']}; empty: "
                                 f"{', '.join(map(sn, empty))}" if empty
                                 else f"{n - len(unseen_src)} of {n} chosen slots hold a {k['word']}"),
                      "slots": [sn(s) for s in empty]})
        items.append({"name": "destination_slots", "result": "fix" if taken else "pass",
                      "detail": (f"not empty: {', '.join(map(dn, taken))}" if taken
                                 else f"{n - len(unseen_dst)} of {n} free"),
                      "slots": [dn(s) for s in taken]})
        if unseen_src or unseen_dst:
            items.append({"name": "not_seen", "result": "later" if phase == "rest" else "fix",
                          "detail": "hidden by the arm, checked from the look pose after Start" if phase == "rest"
                          else "still hidden", "slots": [sn(s) for s in unseen_src]
                          + [f"to {dn(s)}" for s in unseen_dst]})
        if phase == "rest":
            from t003_grasp_check import arm_q
            gap = finger_gap_mm(job)
            items.append({"name": "gripper", "result": "pass" if gap >= cap_mm + GAP_OPEN_MARGIN_MM else "fix",
                          "detail": f"open, {gap:.0f} mm" if gap >= cap_mm + GAP_OPEN_MARGIN_MM else
                          f"not open ({gap:.0f} mm)"})
            at = bool(np.all(np.abs(np.asarray(arm_q(self.cell, job.d)) - np.asarray(cfg.HOME)) < HOME_TOL_RAD))
            items.append({"name": "arm", "result": "pass" if at else "fix",
                          "detail": "at its resting pose" if at else "away from its resting pose"})
        for it in items:
            it["phase"] = phase
        problems = [it for it in items if it["result"] == "fix"]
        affected = set(empty) | set(wrong) | {a for a, b in pairs if b in taken}
        if far:                                  # step L1: a holder off its place: none of its transfers is made
            affected |= {a for a, b in pairs}
        if phase == "look":
            affected |= set(unseen_src) | {a for a, b in pairs if b in unseen_dst}
        return items, problems, affected

    def run_precheck(self, phase, pairs, relook=False):
        """Check, and on a problem ask the operator (Check again, Start anyway, Back). Returns the excluded source
        slots, or None when the operator went back (the job does not start). relook (step 12, the swap check): when a
        slot of either holder is hidden in the check's frame (chosen or not: the swapped-in holders are seen whole,
        so the job does the same for every choice of slots), the robot looks once more from a second look pose
        (relook_hidden), checks again there and returns to the look pose; the operator is asked only if a problem
        remains."""
        self.set_state("checking")
        tried, away = not relook, False
        if relook and self.unmeasured_at_start() and self.relook_hidden(
                [(r, None) for r in self.unmeasured_at_start()]):
            # step 13: a holder the job start could not measure (the arm at the look pose hides part of it) is
            # checked from the second look pose straight away: the same for every job, whatever the arm's rest
            tried, away = True, True
        while True:
            items, problems, affected = self.precheck(phase, pairs)
            self.prechecks.append({"phase": phase, "t_job_s": self.t(), "wall": self.clock(),
                                   "result": "fix" if problems else "pass", "items": items})
            if not tried:
                tried = True
                hidden = self.hidden_slots()
                if hidden and self.relook_hidden(hidden):
                    away = True
                    self.prechecks[-1]["relook"] = True
                    continue
            if away:
                self.return_from_relook()
                away = False
            if not problems:
                return set()
            self.set_state("attention")
            text = ("Something to fix before start" if phase == "rest" else "Something to fix before the first tube",
                    "; ".join(f"{p['name'].replace('_', ' ')}: {p['detail']}" for p in problems),
                    "Holding still.", ["Fix it, then press Check again.",
                                       "Or press Start anyway: the affected tubes stay where they are."])
            if self.item:
                text = itemize(text, self.kind)
            m = self.message("precheck", "attention", text=text, buttons=("check_again", "start_anyway", "back"))
            ans, w = self.ask(self.op.precheck, self, m)
            self.answer(m, ans, w)
            if ans == "start_anyway":
                self.prechecks[-1]["started_anyway"] = sorted(slot_name(s, self.src) for s in affected)
                return affected
            if ans == "back":
                return None
            self.set_state("checking")

    def run(self):
        if self.job is None:
            self.prepare()
        job = self.job
        self.prechecks = []
        if self.start_time is None:
            self.start_time = dt.datetime.now().replace(microsecond=0)
        excluded = self.run_precheck("rest", self.pairs)
        if excluded is not None:
            go, _ = self.ask(self.op.ready, self, self.prechecks[-1])
            if go != "start":
                excluded = None
        if excluded is None:
            self.ended = "cancelled"
            self.finished_t = self.t()
            self.set_state("done")
            return self.report()
        self.set_state("running")
        self.q, self.offsets = job.start()
        # Step L1 (D106, T035 L1 review): a job holder the job start measured beyond the clamp (recovery.correction
        # "beyond clamp: operator": not corrected) is a problem of the check before the first tube, not left to the
        # transfers. A normal job has none, so nothing changes for it.
        self.offset_state = {r: (v or {}).get("verdict") for r, v in self.offsets.items()}
        self.offset_looked = set()
        more = self.run_precheck("look", [p for p in self.pairs if p[0] not in excluded])
        if more is None:
            self.ended = "cancelled"
            self.finish_job(moved_ok=True)
            return self.report()
        excluded |= more
        self.set_state("running")
        line = 0
        for load in range(1, int(self.order.get("loads", 1)) + 1):
            if load > 1:
                if not self.swap(load):
                    self.ended = "stopped"
                    break
                excluded = self.swap_excluded
            self.loads.append({"load": load, "t_job_s": self.t()})
            stopped = self.run_load(load, line, excluded)
            line += len(self.pairs)
            if stopped:
                self.ended = "stopped"
                break
        else:
            self.ended = "done"
        self.finish_job(moved_ok=self.free_to_move)
        return self.report()

    def run_load(self, load, line0, excluded):
        """Every tube of one load. Returns True when the job was stopped."""
        job = self.job
        self.free_to_move = True
        stop_all = False
        # Step 8 (the coordinator's note on T034 step 7): an item transfer the cell defers (a re-localised holder with
        # no drop-safe route yet: the result's "deferred") goes to the end of the remaining list and is taken again
        # after the others, as the item cell's fault tool does (tools/t034_faults.py, DEFER). A deferred line may be
        # deferred again only after another item was placed in between (the tool's `waiting` rule). The tube cell
        # never defers: its loop is the same as before.
        queue, rows, waiting = list(enumerate(self.pairs)), {}, set()
        while queue:
            k, (a, b) = queue.pop(0)
            line = line0 + k + 1
            row = rows.get(k)
            if row is None:
                row = {"line": line, "load": load, "from": {"rack": self.src, "slot": slot_name(a, self.src)},
                       "to": {"rack": self.dst, "slot": slot_name(b, self.dst)}, "attempts": [], "messages": [],
                       "cell_time_s": 0.0, "start_job_s": self.t(), "_slots": (a, b),
                       "_work": [self.working(), None]}       # working time at the tube's start and end (estimate)
                rows[k] = row
                self.tubes.append(row)
            elif row.get("deferrals"):                    # a deferred line taken again: its Start is now (step 8b)
                row.setdefault("first_job_s", row["start_job_s"])
                row["start_job_s"] = self.t()
            if stop_all:
                row["end"] = "not_attempted"
                continue
            if a in excluded:
                row["end"] = "excluded"
                continue
            ask = self.op.before_tube(self, line)
            if ask == "pause":
                self.event(operator="pause")
                self.set_state("paused")
                ask, w = self.ask(self.op.paused, self)
                self.event(operator=ask, waited_s=round(w, 3))
                self.set_state("running")
            if ask == "stop":
                self.event(operator="stop")
                row["end"] = "not_attempted"
                stop_all = True
                continue
            self.current = (line, a, b)
            self.changed()
            if self.item and DEFER:                      # the item cell reads this flag (T034 step 7); inert before
                job.t034_defer_ok = k not in waiting
            deferred = False
            while True:
                t_before = float(job.d.time)
                relook_s, far = self.relook_before_transfer() if self.item else (0.0, [])
                if far and not self.holder_back(far, line):
                    row["end"] = "not_attempted"        # the operator stopped: nothing more moves
                    stop_all = True
                    break
                res, self.q = t7.transfer(job, self.src, self.dst, a, self.q,
                                          target=None if a == b else (self.dst, b))
                if relook_s and not res.get("deferred"):  # the second look's time is the transfer's, as in the cell
                    res["relook_s"] = relook_s
                    for kk in ("cycle_s", "robot_cycle_s"):
                        if res.get(kk) is not None:
                            res[kk] = round(res[kk] + relook_s, 3)
                rc = res.get("robot_cycle_s")
                if rc is not None:
                    self.settled += float(job.d.time) - t_before - rc
                elif not res.get("deferred"):            # a deferral has no scoring pause: its time is working time
                    self.settled += t7.SETTLE_AFTER_S
                att = {"outcome": res["outcome"], "actions": list(res["actions"]),
                       "placed_at": ([res["placed_at"][0], slot_name(res["placed_at"][1], res["placed_at"][0])]
                                     if res.get("placed_at") else None),
                       "robot_cycle_s": res.get("robot_cycle_s")}
                if self.item:                    # step 8: the item cell's own look after the place, and the hold
                    att["after_place"] = after_place_of(res)
                    att["held_after"] = self.cell.planner.attached is not None
                if self.item and res.get("deferred"):
                    att["deferred"] = {"reason": res.get("defer_reason")}
                row["attempts"].append(att)
                row["cell_time_s"] = round(row["cell_time_s"] + (att["robot_cycle_s"] or 0.0), 3)
                if "deferred" in att:                  # done later: the others first
                    m = self.message("deferred", "info", line, self.src, a, self.dst, b, res.get("outcome"))
                    row["messages"].append(m["id"])
                    row.setdefault("deferrals", 0)
                    row["deferrals"] += 1
                    waiting.add(k)
                    queue.append((k, (a, b)))
                    deferred = True
                    break
                if self.item and (res.get("outcome") or "").startswith("placed"):
                    waiting.clear()
                if self.item:
                    mk = item_message_for(res["outcome"], res["actions"], att["held_after"])
                else:
                    mk = message_for(res["outcome"], res["actions"], self.src, a, self.dst, b, self.size)
                if mk is None:
                    row["end"] = "placed" if res["outcome"].startswith("placed") else "unknown"
                    break
                code, level = mk
                m = self.message(code, level, line, self.src, a, self.dst, b, res["outcome"],
                                 buttons={"info": (), "notice": ("continue", "stop"),
                                          "stop": self._stop_buttons(code)}[level])
                row["messages"].append(m["id"])
                if level == "info":
                    row["end"] = "placed"
                    break
                if level == "notice":
                    ans = self.op.notice(self, m)            # the robot does not wait (decision 3): no waiting time
                    self.answer(m, ans)
                    row["end"] = {"tube_missing": "skipped", "placed_in_spare": "placed"}.get(code, "returned")
                    if ans == "stop":
                        stop_all = True
                    break
                # a stop
                if code == "placement_unconfirmed":      # step 8: the item stands in its destination slot
                    row["_placed_hint"] = [self.dst, slot_name(b, self.dst)]
                    row["_go_on_end"] = "placed"
                elif code == "item_on_table":
                    row["_skip_end"] = "on_table"
                verdict = self.handle_stop(m, code, row)
                if verdict == "retry":
                    continue
                if verdict == "stop":
                    stop_all = True
                break
            row["_work"][1] = self.working()
            self.current = None
            self.changed()
        return stop_all

    def _stop_buttons(self, code):
        if code in ("item_held",):
            return ("tube_removed", "stop")
        if code == "placement_unconfirmed":
            return ("continue", "stop")
        if code == "item_on_table":
            return ("skip", "stop")
        if self.held_codes(code):
            return ("tube_removed", "stop")
        if code in ("returned_unconfirmed",):
            return ("continue", "stop")
        if code == "tube_lost":
            return ("skip", "stop")
        return ("continue", "skip", "stop")

    @staticmethod
    def held_codes(code):
        return code in ("rack_not_found_holding", "destination_unclear", "lower_blocked", "tilt_not_corrected",
                        "release_unsafe", "no_safe_path", "held_by_body", "carry_low_stop", "stop_other")

    def handle_stop(self, m, code, row):
        """A stop: the arm stays locked (the cell's clock stands still) until the operator answers.
        Returns "retry" (the same tube again), "next" (go on) or "stop" (end the job)."""
        job, p = self.job, self.cell.planner
        self.set_state("stopped")
        holding = p.attached is not None
        row.setdefault("stops", []).append({"message": m["id"], "holding": holding})
        if holding:
            # The owner's procedure: the operator takes the tube out and presses "Tube removed"; the robot checks
            # its gripper is empty from the finger opening and the camera; then asks "Area clear?".
            body = p.attached[0]
            cam = CornerCamera(self.cell.model)
            try:
                before = tube_points_below_pinch(job, self.rt, cam)
                verdict = self._clear_held(m, row, cam, before)
            finally:
                cam.close()
            if verdict == "stop":
                return "stop"
            p.attached = None                          # the robot's belief: the tube is with the operator
            job.watch.carrying = False
            p.set_body_pos(body, [9.0, 9.0, -1.0])
            a = row["_slots"][0]
            job.contents.pop((self.src, a), None)
            job.mem.set_slot(self.src, a, "removed")
            row["end"] = "removed_by_operator"
            self.event(operator="tube_removed", message=m["id"])
            ok, w = self.ask(self.op.area_clear, self, m)
            self.answer(m, "continue" if ok else "stop", w)
            if not ok:
                self.free_to_move = False
                return "stop"
            self.event(operator="area_clear", message=m["id"])
            self.resume_slowly()
            self.set_state("running")
            return "next"
        ans, w = self.ask(self.op.stop, self, m)
        self.answer(m, ans, w)
        if ans == "stop":                              # after a stop the robot does not move again in this job
            row["end"] = self._stopped_end(row)
            self.free_to_move = False
            return "stop"
        ok, w = self.ask(self.op.area_clear, self, m)
        self.answer(m, ans if ok else "stop", w)
        if not ok:
            row["end"] = self._stopped_end(row)
            self.free_to_move = False
            return "stop"
        self.event(operator="area_clear", message=m["id"])
        self.resume_slowly()
        self.set_state("running")
        if ans == "skip":
            row["end"] = row.pop("_skip_end", "skipped_by_operator")
            return "next"
        if "_go_on_end" in row:                       # step 8: Continue goes on to the next item
            row["end"] = row.pop("_go_on_end")
            return "next"
        return "retry"

    @staticmethod
    def _stopped_end(row):
        """Where a stopped job leaves the tube: in its source slot (the tube cell); step 8: an item placed but not
        confirmed stays in its destination slot, an item that left the gripper is on the table."""
        return row.pop("_go_on_end", None) or row.pop("_skip_end", None) or "stopped_here"

    def _clear_held(self, m, row, cam, before):
        """The owner's procedure, steps 2 and 3: Tube removed, then the gripper confirmed empty from the finger
        opening and the corner camera. Returns "empty" or "stop" (the arm stays locked)."""
        job = self.job
        asking, checks = m, row["stops"][-1].setdefault("gripper_checks", [])
        while True:
            ans, w = self.ask(self.op.remove_tube, self, asking)
            if ans == "stop" or len(checks) >= MAX_EMPTY_CHECKS:
                self.answer(asking, "stop", w)
                self.free_to_move = False
                row["end"] = "held"
                return "stop"
            self.answer(asking, "tube_removed", w)
            job.ex.hold_cap = None                 # the robot knows the operator is taking the tube
            job.watch.phase = "locked"
            job.ex.seconds(LOCK_SETTLE_S)          # the arm holds still; the fingers settle
            gap = finger_gap_mm(job)
            seen = tube_points_below_pinch(job, self.rt, cam)
            # the fingers close on a tube's body width; an item is gripped by its cap (step 8)
            grip_mm = (self.rt.tube.cap_od if self.item else self.rt.tube.od) * 1000
            gap_ok = gap < grip_mm - EMPTY_GAP_BELOW_MM
            saw = before is not None and before >= TUBE_SEEN_MIN_POINTS
            cam_ok = saw and seen is not None and seen < TUBE_SEEN_MIN_POINTS
            checks.append({"gap_mm": round(gap, 2), "camera_points_before": before, "camera_points_after": seen,
                           "camera_saw_tube_before": saw, "empty": bool(gap_ok and cam_ok)})
            if gap_ok and cam_ok:
                return "empty"
            why = (f"The finger opening is {gap:.0f} mm: something is still between the fingers." if not gap_ok
                   else "The camera still sees a tube under the gripper." if saw
                   else "The camera cannot see under the gripper, so it cannot confirm it is empty.")
            asking = self.message("gripper_not_empty", "stop", row["line"], self.src, row["_slots"][0], text=itemize((
                "The gripper is not confirmed empty", why, "The arm stays locked.",
                ["Take the tube out of the gripper.", "Press Tube removed, or Stop job."]), self.kind),
                buttons=("tube_removed", "stop"))
            row["messages"].append(asking["id"])

    def resume_slowly(self):
        """The first move after a stop: to the look pose at RESUME_SPEED of the transit speed, then a new frame."""
        from t003_grasp_check import grip_q
        job, p, c = self.job, self.cell.planner, self.cell
        q_park, _ = p.solve(tr.PARK_PINCH, tr.down(), self.q, grip_q(c, job.d))
        job.watch.phase = "transit"
        job.ex.run(p.joint_path(self.q, q_park, grip_q(c, job.d)), V_TRANSIT * RESUME_SPEED, "transit", {})
        job.capture("resume")
        self.q = q_park
        self.event(robot="resumed slowly")

    def swap(self, load):
        """Rack swap before load `load`: the robot rests at the look pose; the operator swaps the racks; the camera
        finds the new racks where the operator put them and checks them, and the robot takes its beliefs about them
        from that look."""
        job, p = self.job, self.cell.planner
        self.q = job.park(self.q, "load_end")
        self.look_placements(load - 1, relook=True)    # the camera's verdict on every placement of the load
        self.set_state("attention")
        m = self.message("rack_swap", "attention", text=itemize((
            f"{RACK_NAMES[self.src]} is done: swap the racks",
            f"Load {load - 1} is finished.", "Resting at the look pose.",
            [f"Take away {RACK_NAMES[self.dst]} (full) and put an empty rack in its place.",
             f"Take away {RACK_NAMES[self.src]} (empty) and put a full rack in its place.",
             "Put each rack down so that its marked corner (A1) is at the front left.", "Press Continue."]), self.kind),
            buttons=("continue", "stop"))
        ans, w = self.ask(self.op.swap, self, m)
        self.answer(m, ans, w)
        if ans != "continue":
            return False
        # The robot forgets both racks' contents and takes them again from the camera (names by slot, as transfer
        # does for every tube it picks).
        for rack in (self.src, self.dst):
            for s_ in rack_slots(rack):
                name = job.contents.pop((rack, s_), None)
                if name is not None:
                    p.set_body_pos(self.cell.tube_body[name], [9.0, 9.0, -1.0])
        job.pending = [x for x in job.pending if x[0] not in (self.src, self.dst)]
        for key in [k for k in job.audit if k.split(" ")[0] in (self.src, self.dst)]:
            del job.audit[key]
        while True:
            self.set_state("checking")
            job.capture("swap")
            found = {rack: self.locate(rack) for rack in (self.src, self.dst)}
            self.swaps.append({"load": load, "t_job_s": self.t(), "racks": found})
            lost = [r for r, f in found.items() if f["result"] != "ok"]
            if not lost:
                break
            self.set_state("attention")
            m2 = self.message("rack_not_found_swap", "attention", text=itemize((
                "A new rack was not found", "Not found: " + ", ".join(RACK_NAMES[r] for r in lost) + ".",
                "Holding still at the look pose.",
                ["Put the rack flat in its place, marked corner (A1) to the front left.", "Press Check again."]),
                self.kind), buttons=("check_again", "stop"))
            a2, w2 = self.ask(self.op.precheck, self, m2)
            self.answer(m2, a2, w2)
            if a2 not in ("check_again", "start_anyway"):
                return False
        for rack in (self.src, self.dst):         # step L1: the swapped-in holders were located (not offset-measured)
            getattr(self, "offset_state", {})[rack] = "located"
        excluded = self.run_precheck("look", self.pairs, relook=True)
        if excluded is None:
            return False
        for s_ in rack_slots(self.src):
            img = job.measure(self.src, s_)
            if img.get("status") == "occupied":
                name = f"tube_{self.src}_{s_[0]}_{s_[1]}"
                _, seat = tr.slot_pose(self.src, s_)
                p.set_body_pos(self.cell.tube_body[name], seat)
                job.contents[(self.src, s_)] = name
                job.mem.set_slot(self.src, s_, "full")
                job.mem.used.pop(name, None)
        for s_ in rack_slots(self.dst):
            job.mem.set_slot(self.dst, s_, "empty")
        self.swap_excluded = excluded
        self.set_state("running")
        return True

    def locate(self, rack):
        """Find a swapped-in rack in the frame just taken: where the robot believes it, if the grid is there; else
        searched over the table (vision.find_rack, as the version 2 relocation does), the half turn taken from the
        operator's instruction (marked corner front left: the yaw nearest the rack's believed yaw). Every slot must be
        reachable. Moves the robot's belief of the rack (transfer.RACK_POSE and the planner's model) there."""
        job, p, c = self.job, self.cell.planner, self.cell
        rt = cfg.RACKS[rack][0]
        pres = vision.rack_presence(job.cam, rt, tr.rack_centre(rack), tr.rack_yaw(rack))
        out = {"presence": pres["verdict"], "share": pres["share"]}
        # Always searched: a rack put down 10 mm off still passes the presence check (S6b, step 3: shares 0.58 and
        # 0.71 for racks 13 and 11 mm off), and the robot then grasps beside the caps.
        exclude = [(tr.rack_centre(r), tr.rack_yaw(r), cfg.RACKS[r][0].size_xy) for r in cfg.RACKS if r != rack]
        res = vision.find_rack(job.cam, rt, exclude)
        out["search"] = res.get("status")
        if res["status"] != "ok":
            out["result"] = "not found"
            return out
        # The grid repeats every pitch: with a row hidden, the search can settle one row over (step 12). The check
        # weighs the table seen where a pose puts the rack's bars, and moves the pose a whole pitch if clearly better.
        rows = vision.rack_row_check(job.cam, rt, res["centre"], float(res["yaw"]))
        job.mem.append({"checkpoint": "rack_row_check", "rack": rack, **rows})   # the robot's record, not the report
        if rows["moved_rows"] != [0, 0]:
            res = {**res, "centre": rows["centre"]}
        old_c, old_yaw = tr.rack_centre(rack), tr.rack_yaw(rack)
        yaw = float(res["yaw"])
        while yaw - old_yaw > math.pi / 2:
            yaw -= math.pi
        while yaw - old_yaw < -math.pi / 2:
            yaw += math.pi
        old_pose = tr.RACK_POSE.get(rack)
        old_offset = tr.RACK_OFFSET.get(rack)
        tr.RACK_POSE[rack] = (float(res["centre"][0]), float(res["centre"][1]), yaw)
        tr.RACK_OFFSET.pop(rack, None)
        from t003_grasp_check import arm_q
        unreachable = []
        for s_ in rack_slots(rack):
            cap, _ = tr.slot_pose(rack, s_)
            try:
                p.solve(cap, tr.down(tr.grasp_yaw(rack)), arm_q(c, job.d), None, set(c.tube_body.values()))
            except Exception:  # noqa: BLE001  PlanError: out of reach
                unreachable.append(slot_name(s_, rack))
        if unreachable:
            if old_pose is None:
                tr.RACK_POSE.pop(rack, None)
            else:
                tr.RACK_POSE[rack] = old_pose
            if old_offset is not None:
                tr.RACK_OFFSET[rack] = old_offset
            out.update(result="out of reach", unreachable=unreachable)
            return out
        p.move_rack(c.model.body(rack).id, [], old_c, old_yaw, tr.rack_centre(rack), yaw)
        out.update(result="ok", centre_m=[round(float(x), 4) for x in tr.rack_centre(rack)],
                   moved_mm=round(float(np.linalg.norm(tr.rack_centre(rack) - old_c)) * 1000, 1),
                   turned_deg=round(math.degrees(yaw - old_yaw), 2))
        self.event(robot="rack found", rack=rack, moved_mm=out["moved_mm"], turned_deg=out["turned_deg"])
        return out

    def start_offset_problems(self):
        """Step L1: the job's holders whose offset at the job start was beyond the clamp (not corrected). The first
        check uses the job start's own measurement; every later check (Check again: the operator has put the holder
        back) measures it again in that check's frame and applies the correction as the job start does
        (remeasure_offset). Holders the job start could not measure are looked at again before their first transfer
        (relook_before_transfer, holder_back)."""
        state = getattr(self, "offset_state", {})
        out = []
        for rack in dict.fromkeys((self.src, self.dst)):
            if state.get(rack) != "beyond clamp: operator":
                continue
            if rack in self.offset_looked:
                self.remeasure_offset(rack)
            self.offset_looked.add(rack)
            if state.get(rack) == "beyond clamp: operator":
                out.append(rack)
        return out

    def relook_before_transfer(self):
        """Step L1 (T049 prep, the coordinator's decision of 16 Dec 2026): a source or destination holder the job
        start could not measure is looked at again before its first transfer, by the item cell's own second look
        (t034_recover.relook_hidden: the same call, arm pose and moment as inside the transfer, which then finds it
        done and skips it). A holder that look finds beyond the clamp is not transferred to or from: the caller asks
        the operator (holder_back). Returns (seconds the second look took, [holders beyond the clamp])."""
        import t034_recover as rc
        job = self.job
        if not (rc.HIDDEN_RELOOK and job.supervised):
            return 0.0, []
        start = getattr(job, "t034_start_offsets", None) or {}
        before = {r: dict(start.get(r) or {}) for r in (self.src, self.dst)}
        self.q, relook_s = rc.relook_hidden(job, (self.src, self.dst), self.q)
        far = []
        for rack in dict.fromkeys((self.src, self.dst)):
            v = start.get(rack) or {}
            if v.get("relook") and not before[rack].get("relook"):
                self.offsets[rack] = v
                self.offset_state[rack] = v.get("verdict")
                if v.get("verdict") == "beyond clamp: operator":
                    far.append(rack)
        return relook_s, far

    def holder_back(self, far, line):
        """Step L1: holders the second look found more than the clamp from their places, before any transfer to or
        from them. The operator is asked as at the check before the first tube (Check again, Start anyway, Back). Check
        again measures the holders again from where the arm is (the second look pose, which shows them whole) and
        applies the correction as the job start does. Start anyway and Back leave every remaining transfer undone
        (each uses these holders). Returns True to go on with the transfer."""
        job = self.job
        while True:
            detail = (", ".join(RACK_NAMES[r] for r in far) + f" more than {recovery.CLAMP_MM:.0f} mm from "
                      f"{'its place' if len(far) == 1 else 'their places'}: put {'it' if len(far) == 1 else 'them'} "
                      f"back on {'its spot' if len(far) == 1 else 'their spots'}")
            items = [{"name": "racks", "result": "fix", "detail": detail, "off_place": list(far), "phase": "transfer"}]
            self.prechecks.append({"phase": "transfer", "line": line, "t_job_s": self.t(), "wall": self.clock(),
                                   "result": "fix", "items": items})
            self.set_state("attention")
            first = not any(r.get("end") == "placed" for r in self.tubes)   # nothing placed yet in this job
            text = (f"Something to fix before the {'first' if first else 'next'} tube", f"racks: {detail}", "Holding still.",
                    ["Fix it, then press Check again.",
                     "Or press Start anyway or Back: the remaining tubes stay where they are."])
            if self.item:
                text = itemize(text, self.kind)
            m = self.message("precheck", "attention", text=text, buttons=("check_again", "start_anyway", "back"))
            ans, w = self.ask(self.op.precheck, self, m)
            self.answer(m, ans, w)
            if ans != "check_again":
                self.set_state("running")
                return False
            self.set_state("checking")
            job.cam.capture(job.d)
            job.captures += 1
            far = [r for r in far if self.remeasure_offset(r) == "beyond clamp: operator"]
            if not far:
                self.prechecks[-1]["after"] = "pass"
                self.set_state("running")
                return True

    def remeasure_offset(self, rack):
        """Step L1: one holder's offset measured again in the last frame, and the correction applied as Job.start
        applies it (transfer.RACK_OFFSET and the planner's holder with the items in it)."""
        job, c = self.job, self.cell
        rt, centre, _ = cfg.RACKS[rack]
        centres = [slot_xy(rt, centre, i, j) for i in range(rt.nx) for j in range(rt.ny)]
        off = vision.rack_offset(job.cam, rt, centre, centres, t7.seated_top(rack))
        dxy, verdict = recovery.correction(off)
        applied = bool(dxy is not None and job.correct)
        if applied:
            tr.RACK_OFFSET[rack] = (float(dxy[0]), float(dxy[1]))
            tubes = [b for n, b in c.tube_body.items() if n.startswith(f"tube_{rack}_")]
            c.planner.shift_rack(c.model.body(rack).id, tubes, dxy)
        rec = {**off, "verdict": verdict, "applied": applied, "again": True}
        self.offsets[rack] = rec
        self.offset_state[rack] = verdict
        start = getattr(job, "t034_start_offsets", None)
        if start is not None and rack in start:
            start[rack] = rec
        job.mem.append({"checkpoint": "rack_offset", "rack": rack, "measured": off, "verdict": verdict,
                        "applied": applied, "again": True, "t": round(job.d.time, 3)})
        self.event(robot="measured again", rack=rack, verdict=verdict)
        return verdict

    def unmeasured_at_start(self):
        """Step 13: the source and destination holders the job start could not measure (tools/t034_recover: start
        offset status unknown, or measured later by its relook): the arm at the look pose hides part of them, the
        same in every job of the cell."""
        start = getattr(self.job, "t034_start_offsets", None) or {}
        return [r for r in (self.dst, self.src) if r in start
                and ((start[r] or {}).get("status") == "unknown" or (start[r] or {}).get("relook"))]

    def hidden_slots(self):
        """(rack, slot) of the source and destination holders that the last frame does not show (status unknown)."""
        job = self.job
        return [(r, s_) for r in (self.src, self.dst) for s_ in rack_slots(r)
                if job.measure(r, s_).get("status") == "unknown"]

    def relook_hidden(self, hidden):
        """Step 12: the frame from the look pose does not show some slots (the arm hides them). The arm turns the look
        pose SWAP_RELOOK_DEG about its base axis away from the destination holder if any of them is in it, else from
        the source holder. Used by the swap check (whose next frame precheck takes there) and (step 13) by the looks
        at the placements at a load's end and the job's end. Camera only. Returns False if no such pose is
        reachable."""
        from t003_grasp_check import grip_q
        job, p, c = self.job, self.cell.planner, self.cell
        rack = self.dst if any(x == self.dst for x, _ in hidden) else self.src   # the destination's first (step 13)
        park = np.asarray(tr.PARK_PINCH, float)
        r_p, a_p = float(np.hypot(*park[:2])), math.atan2(park[1], park[0])
        hc = tr.rack_centre(rack)
        a_h = math.atan2(hc[1], hc[0])
        side = 1.0 if tr.wrap(a_p - a_h) >= 0 else -1.0
        a = a_p + side * math.radians(SWAP_RELOOK_DEG)
        pinch = [r_p * math.cos(a), r_p * math.sin(a), float(park[2])]
        try:
            q_look, _ = p.solve(pinch, tr.down(), self.q, grip_q(c, job.d))
            path = p.joint_path(self.q, q_look, grip_q(c, job.d))
        except Exception:  # noqa: BLE001  PlanError: no second look; the operator is asked as before
            return False
        job.watch.phase = "transit"
        job.ex.run(path, V_TRANSIT, "transit", {})
        self.q = q_look
        self.event(robot="looked again", rack=rack, turned_deg=round(side * SWAP_RELOOK_DEG, 1))
        return True

    def return_from_relook(self):
        """Back to the look pose after the second look (load 2 starts from there, as without it)."""
        self.q = self.job.park(self.q, "relook_return")

    def finish_job(self, moved_ok):
        """End of the job: to the look pose for the camera's final verdict on every placement, if the robot may move;
        otherwise a frame from where it stands."""
        job = self.job
        if moved_ok and self.q is not None:
            try:
                self.q = job.park(self.q, "final")
            except Exception as exc:  # noqa: BLE001  recorded; the report says the final look was not taken
                self.final_error = f"{type(exc).__name__}: {exc}"
                job.capture("final_here")
        elif self.q is not None:
            job.capture("final_here")
        self.look_placements(None, relook=moved_ok and getattr(self, "final_error", None) is None)
        self.finished_t = self.t()
        self.current = None
        self.set_state("done")

    def look_placements(self, load, relook=False):
        """The camera's verdict, from the frame just taken, on every tube this job placed (of one load, or every one
        not yet looked at). A fresh look at each slot, so a verdict taken while a rack was away (the tube system's
        audit at its own captures) is replaced by what the camera sees now. relook (step 13; the arm at the look pose):
        when the destination holder is one the job start could not measure (unmeasured_at_start: the arm at the look
        pose hides part of it, C1 to C3 of the cryovial destination on D89) and this look has placements, the look is
        taken from the second look pose (relook_hidden) and the arm returns to the look pose. Only the verdicts
        change, never a placement."""
        if relook and self.q is not None and self.dst in self.unmeasured_at_start() and any(
                (load is None or r["load"] == load) and "camera_after" not in r and r.get("end") == "placed"
                for r in self.tubes) and self.relook_hidden([(self.dst, None)]):
            self.job.capture("relook")
            self._look_placements(load)
            self.return_from_relook()
            return
        self._look_placements(load)

    def _look_placements(self, load):
        job = self.job
        for r in self.tubes:
            if (load is not None and r["load"] != load) or "camera_after" in r:
                continue
            last = r["attempts"][-1] if r["attempts"] else None
            placed = (last["placed_at"] or r.get("_placed_hint")) if last else None
            if r.get("end") == "placed" and placed:
                rack, sn = placed
                f = fusion.fuse_seated(job.measure(rack, slot_index(sn, rack)), t7.seated_top(rack))
                r["camera_after"] = f["state"]
            elif r.get("end") in IN_SOURCE_ENDS:       # the tube should still be in its own slot: is it?
                st = job.measure(self.src, r["_slots"][0]).get("status")
                r["camera_after"] = {"occupied": "seen", "empty": "empty"}.get(st, "hidden")

    # -- report (only what the robot knows) ---------------------------------------------------------------------
    def report(self):
        rows, notices, stops, info = [], 0, 0, 0
        for m in self.messages:
            notices += m["level"] == "notice"
            stops += m["level"] == "stop"
            info += m["level"] == "info"
        moved = not_moved = unconfirmed = 0
        work = 0.0
        for r in self.tubes:
            a, b = r["_slots"]
            end = r.get("end", "not_attempted")
            last = r["attempts"][-1] if r["attempts"] else None
            final, result, reason, seen = None, "not_moved", None, None
            placed = (last["placed_at"] or r.get("_placed_hint")) if last else None
            if end == "placed" and placed:
                rack, sn = placed
                seen = r.get("camera_after")
                final = {"rack": rack, "slot": sn}
                result = "moved" if seen == "seated" else "unconfirmed"
            elif end == "returned":
                final, reason = {"rack": self.src, "slot": slot_name(a, self.src)}, "returned"
                seen = r.get("camera_after")
            elif end == "skipped":
                reason = "skipped"
            elif end == "on_table":                    # step 8: an item the operator took off the table
                reason = "on_table"
            elif end == "removed_by_operator":
                reason = "removed_by_operator"
            elif end == "skipped_by_operator":
                final, reason = {"rack": self.src, "slot": slot_name(a, self.src)}, "skipped_by_operator"
                seen = r.get("camera_after")
            elif end in ("not_attempted", "excluded", "stopped_here"):
                final = {"rack": self.src, "slot": slot_name(a, self.src)}
                reason = {"not_attempted": "not_attempted", "excluded": "precheck",
                          "stopped_here": "stopped"}[end]
                seen = r.get("camera_after")
            if end in IN_SOURCE_ENDS and seen == "empty":
                final = None                           # the camera does not see it in its own slot
            elif end == "held":
                reason = "held"
            if result == "moved":
                moved += 1
            elif result == "unconfirmed":
                unconfirmed += 1
            else:
                not_moved += 1
            work += r["cell_time_s"]
            note = note_for(r, reason, self.messages, seen, self.kind if self.item else None)
            first = {}
            if r.get("first_job_s") is not None:      # step 8b: a deferred line; Start is when it was done
                first = {"first_start_s": round(r["first_job_s"], 2)}
                note = (note + " " if note else "") + f"First taken {self.clock(r['first_job_s'])}."
            rows.append({"line": r["line"], "load": r["load"], "from": r["from"], "to": r["to"], "final": final,
                         "result": result, "reason": reason, "camera_after": seen,
                         "start_s": round(r["start_job_s"], 2), **first, "cell_time_s": round(r["cell_time_s"], 2),
                         "messages": r["messages"],
                         "note": note,
                         "stops": r.get("stops", []),
                         "attempts": r["attempts"]})
        job_s = getattr(self, "finished_t", None)
        started = self.start_time
        extra = {}
        if self.item:                                  # step 8: the item type, its words and the holders' names
            k = self.kind
            extra = {"item": {"type": self.item, "label": k["label"], "word": k["word"], "words": k["words"],
                              "holder": k["holder"]},
                     "holders": {r: {"name": RACK_NAMES[r], "naming": "rows" if row_letters(r) else "letters"}
                                 for r in (self.src, self.dst)}}
        return {
            "format": "tube-transfer-report/1", "job": self.order, **extra, "cell": "Cell 1", "settings": PRODUCT,
            "started": started.isoformat(timespec="seconds") if started else None,
            "finished": ((started + dt.timedelta(seconds=job_s)).isoformat(timespec="milliseconds")
                         if started and job_s is not None else None),
            "end": self.ended, "precheck": self.prechecks, "swaps": self.swaps,
            "summary": {"planned": len(rows), "moved": moved, "not_moved": not_moved, "unconfirmed": unconfirmed,
                        "notices": notices, "stops": stops, "info": info, "tube_time_s": round(work, 2),
                        "job_s": job_s, "working_s": round(self.working(), 3), "waited_s": round(self.waited, 3)},
            "tubes": rows, "messages": self.messages, "events": self.events,
            "final_error": getattr(self, "final_error", None)}


def note_for(r, reason, messages, seen=None, kind=None):
    note = _note(r, reason, messages)
    if r.get("end") in IN_SOURCE_ENDS and seen == "empty":
        note = (note + " " if note else "") + "The camera does not see it in its own slot at the end: check it."
    if kind is not None:                               # step 8: an item job
        if reason == "on_table":
            note = (note + " " if note else "") + "Taken off the table by the operator."
        note = itemize(note, kind)
    return note


def _note(r, reason, messages):
    by_id = {m["id"]: m for m in messages}
    ms = [by_id[i] for i in r["messages"] if i in by_id]
    if reason == "not_attempted":
        return "Job stopped before this tube."
    if reason == "precheck":
        return "Left in place: the pre-start check found a problem and the operator chose Start anyway."
    if reason == "skipped_by_operator":
        return "Skipped by the operator after " + ", ".join(m["id"] for m in ms) + "."
    if reason == "removed_by_operator":
        return "Taken out of the gripper by the operator after " + ", ".join(m["id"] for m in ms) + "."
    if not ms:
        return ""
    return " ".join(m["title"] + "." for m in ms)
