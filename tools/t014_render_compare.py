"""T014 render: the final version's videos (D28, D49, D50, T020: D51, D54, D55). Failure clips: one injected
failure and the full system's response, in one full-frame panel (D55; the same case with the checks off is replayed
and checked for the timing, but not shown). The hero clip: two clean jobs back to back.

Usage:
  .venv/bin/python tools/t014_render_compare.py <output directory> [--clips a,b,...] [--renderer blender|mujoco]
        [--quick] [--quick-s S] [--check-only] [--off-captions would|none] [--bitrate KBPS] [--quality PRESET]
        [--size WxH] [--samples N] [--procs N] [--keep-frames] [--pick K,K,...] [--line-bg band|shadow] [--no-steps]
        [--list]
  --list          print the clip table and exit
  --clips         comma-separated clip names (default: all clips; with --quick: blocked)
  --check-only    replay every side of the clips and compare it with its record (replay_check.json); no render
  --renderer      blender (default, D49): Blender EEVEE from the replayed poses (tools/t014_blender_scene.py);
                  mujoco: MuJoCo's offscreen renderer, for quick previews only
  --quick         development only: half resolution (640 x 360) unless --size is given, and only about 6 s of video
                  around a pair clip's first slow-motion segment, or --quick-s (default 10) seconds of a single-panel
                  clip from its first transfer. The replay and its check still run the whole case.
  --off-captions  would (default) or none: the detailed captions of the checks-off run in <clip>_replay.json
                  (not on screen since D55).
  --size WxH      override the frame size (default 1920x1080, T020; 640x360 with --quick).
  --samples       EEVEE render samples per frame (default BLENDER_SAMPLES); --procs: Blender processes at once.
  --keep-frames   development only: keep the JPEG frames after encoding.
  --pick K,K,...  development only: render only these output frames (indices into the full clip; marked quick).
  --line-bg       band (default): each overlay line on a soft translucent band; shadow: on a soft text shadow.
  --no-steps      leave out the bottom-left step line of the failure clips.
  --bitrate       constant H.264 bitrate in kb/s (default BITRATE_KBPS, 1500), so a clip's size follows from its length;
                  0: use the --quality preset instead.
  --quality       Blender FFmpeg constant-rate-factor preset, used only with --bitrate 0 (default MEDIUM).

Evidence type: rendered media from simulation runs. Development renders are not evidence; the article's videos
come from a Coordinator render run (D24, D36).

Replay and check. Each side replays one case of a reviewed study with the study's own code (tools/t008_study.py:
run_fault_case or run_clean_job, same seed base, kind and index, so the same draws), after
t008_study.apply_study(study), the one place a study's switches are set, plus the clean-job source rack and job size
that the study's main() sets after it (use_study). While a case runs, a recorder only observes: it stores the joint
positions and the pinch position every SNAP_DT simulated seconds, and every check trip. After the case it compares the
replayed record with the case's record in the run's cases.jsonl (every recorded field except wall_s, exact equality;
for a clean job every transfer) and the replay's switches with the run's study_setup.json. A side that does not match
is not rendered, and the clip is reported as unusable.

Rendering (D49, D50). From the stored states, every body's world pose per output frame (MuJoCo forward kinematics)
and the close-up camera's pose go to an npz file; tools/t014_blender_scene.py builds the lab scene in Blender (the
Menagerie robot meshes unchanged, the racks, tubes and table where the simulation has them; materials and decoration
only), keyframes the poses and renders each view with EEVEE. Failure-clip layout (1920 x 1080, D55): the full-system
run only; FAILURE_MAIN over the whole frame and FAILURE_INSET at the top right (INSET of the frame). The close-up is
a free camera aimed at the rack involved (the faulted tube's source slot, then the gripper while it carries the tube,
then where it released it or stopped), seen from the side (VIEW) so the robot base stays out of it; the overview is
the fixed `overview` camera. On screen (T020b, owner; no "\x4dAS", no side labels, nothing about how the clip was made),
with no boxes: line 1 at the top left (scenario, tube size, speed), line 2 under it (the state in its colour:
RUNNING, FAILURE at the injected failure, RESPONSE at the response, RECOVERED once the tube is seated, or MADE SAFE
at the stop; the scored placement error joins it once the run has ended), a quiet step line at the bottom left (the
controller's own phase as look, grasp, carry, place), the footer FOOTER at the bottom right; each on a soft band or
shadow (--line-bg band|shadow; --no-steps leaves the step line out). During a slip, the close-up aims at the faulted
tube itself and zooms out (SLIP_AIM_DIST_M) until the tube is at rest or placed (if it fell, to the end of the clip):
simulator state used for the camera only (rendered media; the controller and the supervisor never see it).
Single-panel layout: the hero view (HERO_CAM) over the whole frame, with an optional close-up inset following the
gripper. Three stills per failure clip (fault start, the checks-off run's key moment, final hold) go next to the
video. Failure clips keep the clock of the side-by-side version: 4x before the faulted tube's transfer and after both
runs have finished it, 2x otherwise, and 0.5x (slow motion) around the key moments: the injected slip, every check
trip, every check that stopped or would have stopped a step, and every recovery step. Clean clips play at CLEAN_SPEED
(the hero clip at its own speed). The response times come from the memory log (supervisor/memory.py records, with
their simulated times); the placement error comes from the scored record (simulator truth, scoring only). Frames are
encoded to H.264 MP4 with Blender's bundled FFmpeg (tools/encode_video.py) and deleted. Writes render_manifest.json
(per clip: cases, seeds, studies, replay check, frames, fps, speed segments, simulated seconds, outcome per side,
Blender timing, size, SHA-256) and <clip>_replay.json (captions, events, check details).
"""
import bisect
import hashlib
import json
import math
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "sim"), str(ROOT / "controller"), str(ROOT / "supervisor"), str(ROOT / "tools")]

import mujoco  # noqa: E402
import numpy as np  # noqa: E402
from PIL import Image, ImageDraw, ImageFilter, ImageFont  # noqa: E402

import cell_config as cfg  # noqa: E402
import t005_gates_check as t5  # noqa: E402
import t007_recovery_check as t7  # noqa: E402
import t008_study as t8  # noqa: E402
import transfer as tr  # noqa: E402
from cell import slot_xy  # noqa: E402
from planner import Planner  # noqa: E402
from t002_cell_check import check_gripper_calibration  # noqa: E402
from t003_grasp_check import GravCell, PLAN_MARGIN, measure_open_grip  # noqa: E402

BLENDER = "/Applications/Blender.app/Contents/MacOS/Blender"
FPS = 30
SIZE = (1920, 1080)              # T020 (D51): 1080p
QUICK_SIZE = (640, 360)
QUICK_VIDEO_S = (2.0, 4.0)       # --quick renders this much video before and after the first slow segment
CAMERA = "overview"
JPEG_QUALITY = 92
SNAP_DT = 1.0 / 120              # recorder period, simulated seconds (0.5x slow motion at 30 fps needs 1/60 s)
SPEED_FAST, SPEED_BASE, SPEED_SLOW = 4.0, 2.0, 0.5
SLOW_PRE_S, SLOW_POST_S = 0.6, 1.2   # slow-motion window around a key moment, simulated seconds
HOLD_END_S = 2.5                 # the last frame is held this long (video seconds), with both outcomes
# Close-up view: distance and elevation of the free camera, azimuth turned from "outside the cell, towards the robot"
# by az_offset_deg, and while the tube is carried the aim leads the gripper by lead_s and sits drop_m below the pinch.
# Phase 2 tuning: from the side (az_offset 90), so the robot base and the wrist stay out of the close-up.
VIEW = {"distance_m": 0.55, "elevation_deg": -40.0, "az_offset_deg": 90.0, "lead_s": 0.3, "drop_m": 0.09}
STILL_AFTER_S = 0.2              # the key-moment still is taken this long after the event
# The off side's key moment per fault: what goes wrong there (a check trip or a check that would have stopped a step).
# ("trip", gate), ("stop", checkpoint): a check that would have stopped a step, ("mem", checkpoint): any record.
# Final version (T011-off): blocked and shifted have no trip; their failure shows at the release (onto the blocker, or
# 3.8 mm off), and a weak grip trips the grip check first.
KEY_EVENT = {"blocked": ("mem", "release"), "missing": ("stop", "grasp"), "shifted": ("mem", "release"),
             "slip_lift": ("trip", "grip"), "slip_carry": ("trip", "grip")}
# For some faults the key still is taken in a later phase: shifted, the lift with empty fingers (the missed cap and the
# empty fingers are visible there, not while the fingers close). (phase, seconds after that phase starts)
KEY_PHASE = {}
# Slips: from just before the slip until the faulted tube is at rest or placed, the close-up aims at the tube itself
# and zooms out, so the tube and the fingers both stay in frame. Simulator state, used for the camera only.
SLIP_AIM_DIST_M = 0.75
SLIP_AIM_REST_SPEED_M_S, SLIP_AIM_REST_S, SLIP_AIM_MAX_S = 0.02, 0.3, 5.0
SLIP_FALLEN_TILT_DEG = 20.0      # a tube at rest tilted more than this has fallen (t008_study's "fallen"): the close-up
                                 # then stays on it to the end of the clip, so the last frame shows where it ended up
LOOK_Z_M = 0.08                  # close-up look-at height over a rack (the caps stand at about 0.12 m)
FOCUS_TAU_S = 0.35               # smoothing of the close-up's aim (forward and backward, so no lag)
# Blender (D49, D50): the final clips are rendered in Blender from the replayed poses; MuJoCo's offscreen renderer is
# kept for quick previews (--renderer mujoco).
BLENDER_SCRIPT = "t014_blender_scene.py"
# EEVEE samples per frame and view. T020 scene (ray tracing, soft jittered area-light shadows), development
# measurements on the M4, one process, seconds per frame:
#   hero 1920 x 1080: 12 samples 2.97, 16: 3.96, 24: 5.9; pair overview 960 x 540: 8: 0.74, 12: 1.08, 16: 1.43;
#   pair close-up 960 x 540: 8: 0.88, 12: 1.32, 16: 1.69.
# Grain (RMS error against 128 samples, 8-bit grey levels, whole frame): hero 12: 1.65, 16: 1.29, 24: 1.01;
# overview 8: 2.26, 12: 1.80, 16: 1.46; close-up 8: 2.13, 12: 1.72, 16: 1.43. Decoration casts no shadow on the
# walls and floor (t014_blender_scene.py DECO_NO_SHADOW, FLOOR_NO_SHADOW), where soft shadows stayed speckled (T014).
BLENDER_SAMPLES = {"hero": 24, "overview": 16, "closeup": 16}
BLENDER_PROCS = 4                # Blender processes at once
# The hero view (D50): a three-quarter view of the cell, like the owner's reference photo, with a light depth of field.
HERO_CAM = {"pos": (1.90, -1.55, 1.30), "target": (0.12, 0.0, 0.25), "fovy": 33.0, "fstop": 8.0}
# T020: 1920 x 1080 at a capped H.264 bitrate. Development encodes of a 10 s hero piece and a 10.9 s pair piece at
# 1500 / 1800 / 2200 kbit/s: hero 1.48 / 1.82 / 2.31 MB, pair 1.72 / 2.01 / 2.44 MB; PSNR against the rendered
# frames hero 43.3 / 43.7 / 44.4 dB, pair 39.0-39.4 / 39.5-39.8 / 40.0-40.3 dB; no blocking on the tubes or racks at
# 1500 (zoomed crops). 1500 is the lowest clean rate: about 10 MB for the hero and 26 MB for all six clips (at most
# 13.2 MB and 32 MB at the cap), within D51's 20 MB per clip and about 45 MB in total.
BITRATE_KBPS = 1500
CLIP_LIMIT_MB = 20.0             # D51: at most 20 MB per clip in the article (was 12 MB, D24)

# Registered runs (reviewed and merged) whose cases are replayed. Every replayed side must match its record here.
RUNS = {"T011": "benchmark/runs/20261208-1406-T011", "T011-off": "benchmark/runs/20261208-1443-T011-off",
        "T016-15": "benchmark/runs/20261208-1623-T016-15", "T016-50": "benchmark/runs/20261208-1623-T016-50",
        "V2": "benchmark/runs/20261209-1930-T023-V2"}      # T026: version 2's fault study (code c73fca4)

# Pair clips: the same fault case without the checks (left) and with it (right), chosen by the Main Reviewer from the final
# version's fault study (T011-off | T011, the same 550 cases). On screen only plain words (owner): per side one fault
# line and one response line (`plain`), then the outcome; study, case and seed go into the sidecar <clip>.json.
# `off_at` / `on_at`: when the response line appears: "key" (the off side's key moment), "acted" (the first step the
# supervisor took), a tape phase ("phase:lower", its first start in the faulted transfer) or a memory checkpoint.
# The hero clip: one panel, the checks on, from the robustness test (T016): `segments` are (study, clean job index, transfer
# index or None for the whole job), played one after another at its speed.
FAILURE_CARRY = "Failure: the grip weakens during the carry"
# T027 (owner: the full view): the version 2 failure clips frame the whole cell with the top video's camera, so their
# marks are drawn larger and thicker (spec "ring_scale": ring radius and angle-marker length; "ring_px": line width)
FULL_VIEW = [{"from": ("start",), "type": "hero"}]
FULL_RING_SCALE, FULL_RING_PX = 2.5, 6
CLIPS = {
    # D55 (owner): each failure clip shows only the full-system run, in one full-frame panel. On screen: "failure"
    # when the injected failure happens, then "response" (from on_at), then the end card. The run with the checks
    # off is still replayed and checked (it sets the clip's timing and stills) but is not shown.
    "missing": {"kind": "missing", "index": 1, "studies": ("T011-off", "T011"),
                "title": "Missing Tube", "failure_short": "tube removed before the job",
                "response_short": "empty slot skipped", "response_act": "empty slot skipped",
                "fail_at": "start", "lead_hold_s": 1.5, "fovy": 22.5,
                "pace": {"default": 4.0,
                         "windows": [(("mem", "pre_pick"), ("mem", "pre_pick"), 0.5, 0.1, 0.4),      # the skip
                                     (("phase", "approach"), ("phase", "lift"), 2.0, 0.0, 0.3),      # next grasp
                                     (("phase", "place_approach"), ("mem", "release", "next"), 0.5, 0.0, 0.3)]},
                # the source rack with the empty slot; after the next tube's lift, follow it to its placement
                "shots": [{"from": ("start",), "type": "fixed", "points": [("src",), ("next",)], "dist": 0.6,
                           "az": None, "el": -30.0},
                          {"from": ("mem", "grasp", "next"), "type": "follow", "dist": 0.6, "az": None, "el": -30.0},
                          {"from": ("mem", "release", "next"), "type": "fixed", "points": [("dest",)], "dist": 0.6,
                           "az": None, "el": -30.0}],
                "marks": [{"ring": ("src",), "colour": "red", "from": "fail", "to": "resp", "hold_s": 0.5},
                          {"pulse": ("src",), "colour": "red", "at": "resp"},
                          {"ring": ("next",), "colour": "green", "from": "resp", "to": ("mem", "grasp", "next")},
                          {"ring": ("next",), "colour": "green", "from": "done", "hold_s": 1.0}],
                "failure": "Failure: the tube was removed before the job",
                "response": "Recovered: the camera sees the empty slot, so the robot skips it",
                "why": "50 mL tube removed. Off: silent failure, 'placed' with no tube; on: source empty, skipped."},
    "slip_lift": {"kind": "slip_lift", "index": 3, "studies": ("T011-off", "T011"),
                  "title": "Weak Grip in the Lift", "failure_short": "grip weakens in the lift",
                  "response_short": "put back, grasped again", "response_act": "tube put back and regrasped",
                  "fovy": 22.5,
                  "pace": {"default": 4.0,
                           "windows": [(("phase", "approach"), ("phase", "lift"), 2.0, 0.0, 0.0),        # grasp
                                       (("phase", "lift"), ("mem", "grip_put_back"), 0.5, 0.0, 0.5),  # slip, check
                                       (("phase", "put_back"), ("phase", "retract"), 2.0, 0.0, 0.0),  # put back
                                       (("phase", "approach"), ("phase", "place_transit"), 2.0, 0.0, 0.0),  # regrasp
                                       (("phase", "place_approach"), ("mem", "release"), 0.5, 0.0, 0.3)]},  # seat
                  # tight on the fingers at the source; out to the rack while the robot is away; tight again for
                  # the regrasp; follow the carry; the destination slot
                  "shots": [{"from": ("start",), "type": "fixed", "points": [("src",)], "dist": 0.5, "az": None,
                             "el": -30.0},
                            # low and from the side: the gripper and the lifted tube against the plain table
                            {"from": ("phase", "close"), "type": "follow", "drop": -0.02, "dist": 0.42, "az": None,
                             "az_turn": 90.0, "el": -25.0},
                            {"from": ("phase", "retract"), "type": "fixed", "points": [("src",)], "dist": 0.65,
                             "az": None, "el": -30.0},
                            {"from": ("phase", "approach"), "type": "fixed", "points": [("src",)], "dist": 0.42,
                             "az": None, "az_turn": 90.0, "el": -25.0},
                            {"from": ("phase", "lift"), "type": "follow", "drop": 0.05, "dist": 0.45, "az": None,
                             "el": -30.0},
                            {"from": ("phase", "lower"), "type": "fixed", "points": [("dest",)], "dist": 0.45,
                             "az": None, "el": -30.0}],
                  "marks": [{"pulse": ("pinch",), "colour": "red", "at": "check"},
                            {"ring": ("tube",), "colour": "green", "from": ("mem", "put_back_check"), "hold_s": 1.0},
                            {"ring": ("tube",), "colour": "green", "from": "done", "hold_s": 1.0}],
                  "failure": "Failure: the grip weakens as the tube is lifted",
                  "response": "Recovered: the grip check feels the weak grip, so the robot puts the tube back and "
                              "grasps it again",
                  "why": "15 mL weak grip in the lift. Off: silent failure, tube 137 mm off; on: put back, regrasp."},
    "slip_carry": {"kind": "slip_carry", "index": 1, "studies": ("T011-off", "T011"),
                   "title": "Weak Grip in the Carry", "failure_short": "grip weakens in the carry",
                   "response_short": "picked up again, re-seated",
                   # T020b (Coordinator): the label follows the record: the carry is slowed at the check
                   # (grip_slow), the re-seat is decided after the placement (reseat)
                   "responses": [("grip_slow", "carry slowed"), ("reseat", "tube picked up again to re-seat")],
                   "fovy": 22.5,
                   "pace": {"default": 4.0,
                            "windows": [(("phase", "approach"), ("phase", "lift"), 2.0, 0.0, 0.0),       # grasp
                                        (("phase", "lift"), ("mem", "grip_slow"), 0.5, 0.0, 0.3),    # slip, check
                                        (("phase", "place_approach"), ("phase", "retract"), 2.0, 0.0, 0.0),  # place
                                        (("phase", "approach"), ("phase", "place_approach"), 2.0, 0.0, 0.0),  # regrasp
                                        (("phase", "place_approach"), ("mem", "release"), 0.5, 0.0, 0.3)]},  # re-seat
                   # the grasp at the source; follow the carry tight; the destination slot through the re-seat
                   "shots": [{"from": ("start",), "type": "fixed", "points": [("src",)], "dist": 0.5, "az": None,
                              "el": -30.0},
                             {"from": ("phase", "close"), "type": "follow", "drop": 0.03, "dist": 0.35, "az": None,
                              "el": -25.0},
                             {"from": ("phase", "lower"), "type": "fixed", "points": [("dest",)], "dist": 0.5,
                              "az": None, "el": -30.0}],
                   "marks": [{"pulse": ("pinch",), "colour": "red", "at": "check"},
                             {"ring": ("tube",), "colour": "green", "from": "done", "hold_s": 1.0}],
                   "failure": FAILURE_CARRY,
                   "response": "Recovered: the grip check feels it, so the robot picks the tube up again and "
                               "re-seats it",
                   "why": "50 mL weak grip in the carry. Off: silent failure, 23.5 mm off; on: re-seat, 0.86 mm."},
    "blocked": {"kind": "blocked", "index": 2, "studies": ("T011-off", "T011"), "off_at": "phase:lower",
                "title": "Blocked Slot", "failure_short": "another tube in the target slot",
                "response_short": "spare slot used", "response_act": "spare slot chosen",
                # T020b (owner): the blocker is there before the job; the clip opens on it, held LEAD_HOLD_S
                "fail_at": "start", "lead_hold_s": 1.5,
                # Shot A: the destination and the spare rack; the check fires at the source, so the robot never
                # goes near the blocked slot (the clip shows that)
                "shots": [{"from": ("start",), "type": "fixed", "points": [("blocker",), ("spare",)],
                           "offset": (0.06, 0.06), "dist": 1.1, "az": 192.0, "el": -42.0, "fovy": 22.5}],
                # 0.5x only while the action is in frame: the red pulse (the spare slot chosen) and the arrival over
                # the spare slot through the release; 2x for the next tube's placement beside the blocker; 4x while
                # the robot is out of frame or only travelling
                "pace": {"default": 4.0,
                         "windows": [(("mem", "pre_place_spare"), ("mem", "pre_place_spare"), 0.5, 0.1, 0.4),
                                     (("phase", "place_approach"), ("mem", "release"), 0.5, 0.0, 0.3),
                                     (("phase", "place_approach"), ("mem", "release", "next"), 2.0, 0.0, 0.3)]},
                "marks": [{"ring": ("blocker",), "colour": "red", "from": "fail", "to": "done"},
                          {"pulse": ("blocker",), "colour": "red", "at": "resp"},
                          {"ring": ("spare",), "colour": "green", "from": "resp", "to": "done", "hold_s": 1.0}],
                "failure": "Failure: another tube stands in the target slot",
                "response": "Recovered: the camera sees it, so the robot uses a spare slot",
                "why": "15 mL onto an occupied slot. Off: unsafe, a neighbour moved 15 mm; on: spare slot."},
    # shifted 7 (rack moved 3.5 mm) was dropped by the owner (T020): 3.8 mm against 0.25 mm cannot be seen on video.
    # "Made safe" clips (owner, via the Main Reviewer): the system cannot rescue the tube, so it stops and calls the
    # operator. The clip holds the stopped state (hold_end_s); end_caption is its end card.
    # safe_tilt (slip_carry 37, made safe at the lowering check) was dropped by the owner (T020, D52).
    # Not "tube still held" (accepted by the Main Reviewer): the tube was already released into its slot when the
    # re-seat's look could not confirm it (pre_pick skip/wrong_tube), so the robot never took it again.
    "safe_camera": {"kind": "slip_carry", "index": 5, "studies": ("T011-off", "T011"), "hold_end_s": 4.0,
                    "off_at": "phase:lower", "on_at": "reseat",
                    "title": "Weak Grip in the Carry, Tube Not Confirmed",
                    "failure_short": "grip weakens in the carry",
                    "state": "MADE SAFE", "response_short": "operator called",
                    # T020b (Coordinator): RESPONSE while the system acts, MADE SAFE at the stop (the re-seat's look
                    # cannot confirm the tube)
                    "responses": [("grip_slow", "carry slowed"), ("reseat", "re-seat")],
                    "fovy": 22.5,
                    "pace": {"default": 4.0,
                             "windows": [(("phase", "approach"), ("phase", "lift"), 2.0, 0.0, 0.0),      # grasp
                                         (("phase", "lift"), ("mem", "grip_slow"), 0.5, 0.0, 0.3),   # slip, check
                                         (("phase", "place_approach"), ("phase", "retract"), 2.0, 0.0, 0.0),  # tilted
                                         (("mem", "pre_pick"), ("mem", "pre_pick"), 0.5, 0.2, 0.5)]},  # the stop
                    "shots": [{"from": ("start",), "type": "fixed", "points": [("src",)], "dist": 0.5, "az": None,
                               "el": -30.0},
                              {"from": ("phase", "close"), "type": "follow", "drop": 0.03, "dist": 0.35, "az": None,
                               "el": -25.0},
                              {"from": ("phase", "lower"), "type": "fixed", "points": [("dest",)], "dist": 0.5,
                               "az": None, "el": -30.0}],
                    "marks": [{"pulse": ("pinch",), "colour": "red", "at": "check"},
                              {"ring": ("tube",), "colour": "red", "from": "done", "to": "end"}],
                    "failure": FAILURE_CARRY,
                    "response": "Made safe: the grip check calls for a re-seat, but the camera cannot confirm the "
                                "tube, so the robot stops",
                    "end_caption": "Stopped, the tube left in its slot untouched, operator called",
                    "why": "50 mL tube the camera cannot confirm. Off: silent failure, 8.1 mm off; on: before the "
                           "second placement the camera does not confirm the tube, stop, operator called."},
    # T026 (owner, 9 December 2026): the failure clips of version 2 (the final system), one case each from its fault
    # study (V2). One system only: a single replay (both "studies" are V2, so the one replay is used twice), shown in
    # one full-frame panel without the inset.
    "v2_missing": {"kind": "missing", "index": 1, "studies": ("V2", "V2"), "inset": False,
                   "title": "Missing Tube", "failure_short": "tube missing from its slot",
                   "response_short": "empty slot skipped", "response_act": "empty slot skipped",
                   "fail_at": "start", "lead_hold_s": 1.5, "fovy": 22.5,
                   "pace": {"default": 4.0,
                            "windows": [(("mem", "pre_pick"), ("mem", "pre_pick"), 0.5, 0.1, 0.4),     # the skip
                                        (("phase", "approach"), ("phase", "lift"), 2.0, 0.0, 0.3),     # next grasp
                                        (("phase", "place_approach"), ("mem", "release", "next"), 0.5, 0.0, 0.3)]},
                   "shots": FULL_VIEW, "ring_scale": FULL_RING_SCALE, "ring_px": FULL_RING_PX,   # T027 (owner)
                   "marks": [{"ring": ("src",), "colour": "red", "from": "fail", "to": "resp", "hold_s": 0.5},
                             {"pulse": ("src",), "colour": "red", "at": "resp"},
                             {"ring": ("next",), "colour": "green", "from": "resp", "to": ("mem", "grasp", "next")},
                             {"ring": ("next",), "colour": "green", "from": "done", "hold_s": 1.0}],
                   "failure": "A tube is missing from its source slot",
                   "response": "The camera sees the empty slot, so the robot skips it and takes the next tube",
                   "why": "50 mL tube missing (V2 missing 1): the camera sees the empty slot, the robot skips it and "
                          "takes the next tube."},
    "v2_slip_lift": {"kind": "slip_lift", "index": 44, "studies": ("V2", "V2"), "inset": False,
                     "title": "Weak Grip in the Lift", "failure_short": "grip weakens in the lift",
                     "response_short": "put back, grasped again", "response_act": "tube put back and grasped again",
                     "fovy": 22.5,
                     "pace": {"default": 4.0, "holds": [(("slip",), 1.0, 0.03)],     # the grip weakening, held
                              "windows": [(("phase", "approach"), ("phase", "lift"), 2.0, 0.0, 0.0),      # grasp
                                          (("phase", "lift"), ("mem", "grip_put_back"), 0.5, 0.0, 0.8),  # slip, back
                                          (("phase", "approach"), ("phase", "place_transit"), 2.0, 0.0, 0.0),  # again
                                          (("phase", "place_approach"), ("mem", "release"), 0.5, 0.0, 0.3)]},  # seat
                     "shots": FULL_VIEW, "ring_scale": FULL_RING_SCALE, "ring_px": FULL_RING_PX,   # T027 (owner)
                     "marks": [{"ring": ("tube",), "colour": "red", "from": "fail", "to": "resp"},
                               {"pulse": ("pinch",), "colour": "red", "at": "check"},
                               {"ring": ("tube",), "colour": "green", "from": ("mem", "put_back_check"),
                                "hold_s": 1.0},
                               {"ring": ("tube",), "colour": "green", "from": "done", "hold_s": 1.0}],
                     "failure": "The grip weakens as the tube is lifted",
                     "response": "The grip check feels it, so the robot puts the tube back and grasps it again",
                     "why": "15 mL weak grip in the lift (V2 slip_lift 44): put back, grasped again, placed 0.09 mm."},
    "v2_slip_carry": {"kind": "slip_carry", "index": 33, "studies": ("V2", "V2"), "inset": False,
                      "title": "Weak Grip in the Carry", "failure_short": "grip weakening in the carry",
                      "response_short": "tilt corrected, re-seated", "response_act": "tube tilt checked",
                      # the label follows the record: the carry stops and the tube is shown to the camera
                      # (tilt_check), the measured lean (tilt_measure: 19.9 degrees in the record), the re-seat
                      "responses": [("tilt_check", "tube shown to the camera"),
                                    ("tilt_measure", "tube leans 19.9°, the wrist straightens it"),
                                    ("reseat", "tube picked up again to re-seat")],
                      "fovy": 22.5,
                      "pace": {"default": 4.0,
                               # a still hold as the grip weakens, and one on the measured lean (the axis drawn)
                               # holds: the lean as the carry stops (19.9 degrees from the vertical, the gripper
                               # upright), the measure (the tube shown side-on, 19.9 degrees from the gripper's axis),
                               # the straightened tube (0.2 degrees from the vertical)
                               "holds": [(("slip",), 1.0, 0.03), (("phase", "tilt_show"), 1.2, 0.1),
                                         (("mem", "tilt_measure"), 1.2, 0.0), (("mem", "tilt_place"), 1.2, 0.0)],
                               "windows": [(("phase", "approach"), ("phase", "lift"), 2.0, 0.0, 0.0),     # grasp
                                           (("phase", "lift"), ("mem", "tilt_check"), 0.5, 0.0, 0.3),  # slip, check
                                           (("phase", "tilt_show"), ("phase", "tilt_show"), 1.0, 0.3, 1.0),  # lean
                                           (("phase", "tilt_show"), ("mem", "tilt_measure"), 2.0, 0.0, -1.0),
                                           (("mem", "tilt_measure"), ("mem", "tilt_measure"), 1.0, 1.0, 1.0),  # measure
                                           (("mem", "tilt_measure"), ("mem", "tilt_place"), 2.0, -1.0, -0.5),
                                           (("mem", "tilt_place"), ("phase", "place_approach"), 1.0, 0.5, 0.0),
                                           (("phase", "place_approach"), ("phase", "retract"), 2.0, 0.0, 0.0),
                                           (("phase", "approach"), ("phase", "place_approach"), 2.0, 0.0, 0.0),
                                           (("phase", "place_approach"), ("mem", "release"), 0.5, 0.0, 0.3)]},
                      "shots": FULL_VIEW, "ring_scale": FULL_RING_SCALE, "ring_px": FULL_RING_PX,   # T027 (owner)
                      "marks": [{"ring": ("tube",), "colour": "red", "from": "fail", "to": "resp"},
                                {"axis": ("tube",), "against": "vertical", "colour": "amber",
                                 "from": ("phase", "tilt_show"), "hold_s": 1.6},
                                {"axis": ("tube",), "against": "gripper", "colour": "amber",
                                 "from": ("mem", "tilt_measure"), "hold_s": 1.6},
                                {"axis": ("tube",), "against": "vertical", "colour": "green",
                                 "from": ("mem", "tilt_place"), "hold_s": 1.6},
                                {"ring": ("tube",), "colour": "green", "from": "done", "hold_s": 1.0}],
                      "failure": "The grip weakens during the carry",
                      "response": "The grip check feels it; the camera measures the lean, the wrist straightens the "
                                  "tube, and it is re-seated",
                      "why": "50 mL weak grip in the carry (V2 slip_carry 33): the tube shown to the camera leans "
                             "19.9 degrees, the wrist straightens it, re-seated, placed 0.88 mm."},
    "v2_moved": {"kind": "moved", "index": 13, "studies": ("V2", "V2"), "inset": False,
                 "title": "Rack Moved During the Job", "failure_short": "Rack moved",
                 "response_short": "placed in its new position", "response_act": "rack found again",
                 "fail_at": "moved", "fovy": 22.5,
                 "responses": [("rack_relocate", "camera search: rack found again")],
                 "pace": {"default": 4.0,
                          # from 3 s before the move to just after the next tube's release; still holds on the rack
                          # in its old place, in its new place, and when the camera has found it
                          "window": (("moved",), 3.0, ("mem", "release", "next"), 1.5),
                          "holds": [(("moved",), 1.2, -0.02), (("moved",), 1.8, 0.02),
                                    (("mem", "rack_relocate"), 1.8, 0.0)],
                          "windows": [(("mem", "rack_moved"), ("mem", "rack_relocate"), 1.0, 0.5, 0.5),
                                      (("phase", "lower"), ("mem", "release"), 0.5, 0.2, 0.3),
                                      (("phase", "lower"), ("mem", "release", "next"), 2.0, 0.0, 0.3)]},
                 "shots": FULL_VIEW, "ring_scale": FULL_RING_SCALE, "ring_px": FULL_RING_PX,   # T027 (owner)
                 "marks": [{"outline": ("rack_before", "r50_dst"), "colour": "amber", "from": ("moved",),
                            "to": ("mem", "rack_relocate"), "hold_s": 1.0},
                           {"outline": ("rack_found", "r50_dst"), "colour": "green", "from": ("mem", "rack_relocate"),
                            "to": ("mem", "release"), "hold_s": 0.5},
                           {"ring": ("tube",), "colour": "green", "from": "done", "hold_s": 1.0}],
                 "failure": "The destination rack is moved and turned during the job",
                 "response": "The camera finds the rack again and the robot places into its new position",
                 "why": "r50_dst turned 90 degrees after 8 of 12 placements (V2 moved 13): found again, the next "
                        "tubes placed in its new position."},
    "v2_dne": {"kind": "blocked", "index": 2, "studies": ("V2", "V2"), "inset": False,
               "title": "Destination Not Empty", "failure_short": "destination slot occupied",
               "state": "MADE SAFE", "response_short": "tube returned, operator notified",
               "response_act": "tube returned to its source slot",
               "fail_at": "start", "lead_hold_s": 1.5, "fovy": 22.5,
               "responses": [("destination_not_empty", "tube returned to its source slot")],
               "done_at": ("mem", "operator_notified"),
               "pace": {"default": 4.0,
                        "windows": [(("phase", "approach"), ("phase", "close"), 2.0, 0.0, 0.0),          # grasp
                                    (("phase", "close"), ("phase", "retract"), 0.5, 0.0, 0.0),           # put back
                                    (("mem", "returned_check"), ("mem", "returned_check"), 1.0, 0.3, 0.8),  # notified
                                    (("phase", "place_approach"), ("phase", "retract"), 2.0, 0.0, 0.0)]},  # next tube
               "shots": FULL_VIEW, "ring_scale": FULL_RING_SCALE, "ring_px": FULL_RING_PX,   # T027 (owner)
               "marks": [{"ring": ("blocker",), "colour": "red", "from": "fail", "to": ("phase", "approach")},
                         {"pulse": ("tube",), "colour": "red", "at": "resp"},
                         {"ring": ("tube",), "colour": "green", "from": "done", "hold_s": 1.5},
                         {"ring": ("blocker",), "colour": "red", "from": ("phase", "lower"), "to": "end"}],
               "failure": "The destination slot is already occupied",
               "response": "The camera sees it before the carry, so the robot returns the tube to its own source "
                           "slot and notifies the operator",
               "why": "50 mL onto an occupied slot (V2 blocked 2): the tube goes back to its own source slot, the "
                      "operator is notified, the next transfer completes. For the owner's approval only."},
    # The article's hero clip (owner, via the Main Reviewer): both whole jobs back to back, the hero view only, 2x.
    # (The separate clean_15, clean_50 and highlight clips were dropped: they duplicate it.)
    "hero": {"kind": "clean", "segments": [("T016-15", 0, None), ("T016-50", 0, None)], "speed": 2.0,
             "inset": False,
             "why": "The final version: ten 15 mL then ten 50 mL clean transfers by the full system, hero view, 2x.",
             "job_hold_s": 1.5},     # owner (T021): each job's last frame held 1.5 s with the job's summary
}
QUICK_DEFAULT = "blocked"
PICK = []                        # --pick (development): render only these output frames of the full clip
SAFE_HELD_Z_M = 0.15             # a tube whose centre ends above this is still in the fingers (made-safe clips)
CLEAN_SPEED = 1.0                # clean clips play at this speed (1.0: real time, the robot's own speed)
CLEAN_LEAD_S = 0.3               # a chosen transfer starts this long before its first check (pre_pick)
QUICK_SINGLE_S = 10.0            # --quick: a single-panel clip renders this much video from its first transfer
SEG_HOLD_S = 1.5                 # between the segments of a single-panel clip, the segment's last frame is held
INSET = 0.25                     # single panel: the inset's size, as a fraction of the frame (480 x 270, T020b)
# D55: a failure clip is one full-frame panel of the full-system run: the close-up (which follows the faulted tube) over
# the whole frame and the overview as an inset at the top right; swap the two names for the other arrangement.
FAILURE_MAIN, FAILURE_INSET = "closeup", "overview"
KEY_NUMBERS = ("class", "outcome", "actions", "seat_xy_err_mm", "max_neighbour_move_mm", "robot_contact_steps")
NOT_COMPARED = ("wall_s",)       # the only recorded field a replay is not compared on (host time)
HALT_GATES = ("hold", "lower", "release", "pre_place", "grip")
RECOVERY_CHECKPOINTS = ("hold_response", "put_back_check", "pre_place_spare", "carry_low", "reseat",
                        "no_safe_path", "carry_low_halt", "grip_slow", "grip_put_back")
# The run's study_setup.json values a replay's switches must equal (after apply_study): key -> (setup path, value now)
SETUP_KEYS = ("supervised", "carry_low", "low_route", "fast", "settle_to_rest", "seated_offset_euclid",
              "reseat_aim_max_mm", "sink_force_check", "clean_source", "clean_per_job", "ranges.slip_graded",
              "ranges.grip_force_check", "ranges.grip_put_back",
              "v2.tilt", "v2.relook", "v2.rack", "v2.blocked_stop", "v2.align_flip")   # T026: version 2's switches
_CLEAN_PER_JOB = t8.CLEAN_PER_JOB   # the module default, before any study changes it


# --- studies and records --------------------------------------------------------------------------------------
def use_study(study):
    """Set every switch of a study: t008_study.apply_study (the one place that sets them, as the study's main()
    does), plus the clean-job source rack and job size, which main() sets after it. Every value is set from scratch,
    so a replay of another study leaves nothing behind."""
    t8.apply_study(study)
    t8.CLEAN_SOURCE = t8.STUDY_CLEAN_SOURCE.get(study)
    t8.CLEAN_PER_JOB = t8.STUDY_CLEAN_PER_JOB.get(study, _CLEAN_PER_JOB)
    return {"supervised": t8.SUPERVISED, "carry_low": t7.CARRY_LOW, "low_route": tr.LOW_ROUTE, "fast": t7.FAST,
            "settle_to_rest": t8.SETTLE_TO_REST, "seated_offset_euclid": t8.fusion.SEATED_OFFSET_EUCLID,
            "reseat_aim_max_mm": t7.RESEAT_AIM_MAX_MM, "sink_force_check": t7.SINK_FORCE_CHECK,
            "clean_source": t8.CLEAN_SOURCE, "clean_per_job": t8.CLEAN_PER_JOB,
            "ranges.slip_graded": t8.SLIP_GRADED, "ranges.grip_force_check": t5.GRIP_FORCE_CHECK,
            "ranges.grip_put_back": t5.GRIP_PUT_BACK,
            # version 2's switches, as the study writes them (only when V2 is on; absent otherwise)
            **{f"v2.{k}": (v if t7.V2_TILT else None) for k, v in (
                ("tilt", t7.V2_TILT), ("relook", t7.V2_RELOOK), ("rack", t7.V2_RACK),
                ("blocked_stop", t7.V2_BLOCKED_STOP), ("align_flip", tr.ALIGN_FLIP))}}


def settings(study):
    """How a study's case is replayed: seed base, supervisor on or off, and its recorded run."""
    return {"study": study, "seed_base": t8.STUDIES[study], "supervised": t8.STUDY_SUPERVISED.get(study, True),
            "run": RUNS.get(study)}


def setup_check(run, switches):
    """The replay's switches against the run's study_setup.json."""
    if run is None:
        return {"status": "unregistered"}
    setup = json.loads((ROOT / run / "study_setup.json").read_text())
    diffs = {}
    for key in SETUP_KEYS:
        rec = setup
        for part in key.split("."):
            rec = rec.get(part) if isinstance(rec, dict) else None
        if rec != norm(switches[key]):
            diffs[key] = {"replay": switches[key], "run": rec}
    return {"status": "matched" if not diffs else "mismatch", "diffs": diffs}


def load_record(run, kind, index):
    if run is None:
        return None
    with open(ROOT / run / "cases.jsonl") as fh:
        for line in fh:
            r = json.loads(line)
            if r.get("kind") == kind and r.get("index") == index:
                return r
    raise KeyError(f"{kind} {index} not in {run}/cases.jsonl")


def norm(x):
    return json.loads(json.dumps(x, default=float))


def check_replay(row, record):
    """Exact comparison of the replayed record with the recorded one: every recorded field except NOT_COMPARED
    (for a clean job this includes every transfer)."""
    if record is None:
        return {"status": "unregistered", "matched": None, "diffs": {}}
    a, b = norm(row), record
    fields = [k for k in b if k not in NOT_COMPARED]
    diffs = {k: {"replay": a.get(k), "record": b.get(k)} for k in fields if a.get(k) != b.get(k)}
    if "transfers" in diffs:          # name the transfers and fields that differ
        ra, rb = a.get("transfers") or [], b["transfers"]
        diffs["transfers"] = {"count": [len(ra), len(rb)], "differ": [
            {"transfer": i, "fields": sorted(k for k in set(x) | set(y) if x.get(k) != y.get(k))}
            for i, (x, y) in enumerate(zip(ra, rb)) if x != y]}
    return {"status": "matched" if not diffs else "mismatch", "matched": not diffs, "diffs": diffs,
            "fields_compared": fields, "fields_not_in_record": sorted(k for k in a if k not in b)}


# --- replay ---------------------------------------------------------------------------------------------------
class Tape:
    """Observes one job: joint positions and the pinch position every SNAP_DT, and the time of each check trip.
    It reads the simulation state only; the physics, the checks and the decisions are unchanged."""

    def __init__(self, cell, job):
        self.t, self.qpos, self.pinch, self.phase, self.trips = [], [], [], [], []
        self.body_pos = cell.model.body_pos.copy()     # after the case's rack jitter and shift
        m = cell.model
        # T026: every change of the bodies' poses (version 2's moved rack), as (time, body_pos, body_quat); the
        # first is the job's start. Read only, like the rest of the tape.
        self.poses = [(job.d.time, self.body_pos, m.body_quat.copy())]
        d, ex, site = job.d, job.ex, cell.model.site(cfg.PINCH_SITE).id
        self.next_t = d.time
        step = ex.step

        def taped(n=1):
            for _ in range(n):
                n0 = len(ex.tripped)
                try:
                    step(1)
                finally:          # a trip (hold, lower, grip) adds to ex.tripped, also when it stops the step
                    for gate, phase in ex.tripped[n0:]:
                        self.trips.append({"t": round(float(d.time), 3), "gate": gate, "phase": phase})
                if not np.array_equal(m.body_pos, self.poses[-1][1]) or \
                        not np.array_equal(m.body_quat, self.poses[-1][2]):
                    self.poses.append((float(d.time), m.body_pos.copy(), m.body_quat.copy()))
                if d.time >= self.next_t - 1e-9:
                    self.t.append(float(d.time))
                    self.qpos.append(d.qpos.copy())
                    self.pinch.append(d.site_xpos[site].copy())
                    self.phase.append(job.watch.phase)
                    self.next_t += SNAP_DT
        ex.step = taped

    def pose_at(self, t):
        """(body_pos, body_quat) in force at simulated time t."""
        i = max(bisect.bisect_right([p[0] for p in self.poses], t + 1e-9) - 1, 0)
        return self.poses[i][1], self.poses[i][2]


REPLAYS = {}                         # (study, kind, index) -> replay, so a case is replayed once per process


def replay(cell, study, kind, index):
    key = (study, kind, index)
    if key in REPLAYS:
        return REPLAYS[key]
    st = settings(study)
    saved_new_job = t8.new_job
    holder = {}

    def new_job(c, cond, extra_shift=None):
        job = saved_new_job(c, cond, extra_shift)
        holder["job"], holder["tape"] = job, Tape(c, job)
        return job
    switches = use_study(study)
    t8.new_job = new_job
    started = time.perf_counter()
    try:
        row = (t8.run_clean_job(cell, st["seed_base"], index) if kind == "clean"
               else t8.run_moved_case(cell, st["seed_base"], index) if kind == "moved"     # T026 (version 2)
               else t8.run_fault_case(cell, st["seed_base"], kind, index))
        error = None
    except Exception as exc:  # noqa: BLE001  reported as a failed replay
        row, error = {}, f"{type(exc).__name__}: {exc}"
    finally:
        t8.new_job = saved_new_job
    record = load_record(st["run"], kind, index)
    check = check_replay(row, record) if error is None else {"status": "error", "matched": False, "error": error}
    job, tape = holder.get("job"), holder.get("tape")
    if kind == "moved" and error is None and row.get("transfers"):
        # T026: a moved-rack job has no single faulted tube; the clip follows the first tube placed after the move
        # (into the moved rack). Added after the record comparison, as clip-only keys.
        k = row["params"]["move_after"]
        tr_ = row["transfers"][k]
        row = dict(row, tube=tr_["tube"], source=list(tube_slot(tr_["tube"])), outcome=tr_["outcome"],
                   seat_xy_err_mm=tr_.get("seat_xy_err_mm"), clip_focus=f"transfers[{k}] (first after the move)")
    REPLAYS[key] = out = {
        "settings": {**st, "switches": switches, "setup_check": setup_check(st["run"], switches)},
        "kind": kind, "index": index, "row": row, "record": record, "check": check,
        "wall_s": round(time.perf_counter() - started, 1), "tape": tape,
        "memory": [dict(r) for r in job.mem.records] if job else [],
        "slip_log": getattr(job, "slip_log", None) if job else None}
    return out


# --- reading the memory log -----------------------------------------------------------------------------------
def tube_slot(name):
    rack, i, j = name[len("tube_"):].rsplit("_", 2)
    return rack, (int(i), int(j))


def short_slot(rack, slot):
    return f"{rack} [{slot[0]} {slot[1]}]"


def is_halt(r):
    return r["checkpoint"] in HALT_GATES and "trip" in r


def follow_up_start(side):
    """Simulated time at which the follow-up transfer (another tube) starts, or None."""
    tube = side["row"].get("tube")
    for r in side["memory"]:
        if r.get("tube") not in (None, tube) and r["checkpoint"] == "pre_pick":
            return r["t"]
    return None


STATE_TEXT = {"source_empty": "source slot empty", "wrong_tube": "cannot confirm the tube in the slot",
              "grip_weak": "gripper force dropped while holding",
              "missed": "the fingers closed on nothing", "destination_blocked": "destination slot occupied",
              "lost": "tube lost from the fingers", "release_unsafe": "release check failed"}
CHECK_NAME = {"pre_pick": "Camera", "grasp": "Grasp check", "pre_place": "Camera", "release": "Release check",
              "grip": "Grip check"}
ACTED = {("pre_pick", "source_empty"): "skip this tube", ("pre_pick", "wrong_tube"): "call the operator",
         ("grasp", "missed"): "open, retract, call the operator", ("pre_place", "lost"): "stop",
         ("release", "release_unsafe"): "stop before opening"}     # ("grip", "grip_weak"): the re-seat caption follows
WOULD = {("pre_pick", "source_empty"): "would have skipped this tube",
         ("pre_pick", "wrong_tube"): "would have called the operator",
         ("grasp", "missed"): "would have stopped and called the operator",
         ("pre_place", "destination_blocked"): "would have used a spare slot",
         ("pre_place", "lost"): "would have stopped", ("release", "release_unsafe"): "would have stopped before opening",
         ("grip", "grip_weak"): "would have re-seated the tube"}
PHASE_TEXT = {"lift": "lift", "place_transit": "carry", "place_approach": "approach", "lower": "lowering",
              "carry_low_wait": "hold", "transit": "move", "approach": "approach", "descend": "descent"}


def captions(side, params, off_mode):
    """Captions from the supervisor's memory log: (time, text, style). Styles: acted, would, info, fault."""
    row, sup, out = side["row"], side["settings"]["supervised"], []
    tube, kind = row.get("tube"), side["kind"]
    t_follow = follow_up_start(side) or float("inf")

    def add(t, text, style):
        out.append({"t": round(float(t), 3), "text": text, "style": style})
    sl = side["slip_log"] or {}
    if sl.get("opened_at") is not None:
        add(sl["opened_at"], "Fault injected: " + slip_text(params), "fault")
    mem = side["memory"]
    for k, r in enumerate(mem):
        cp, t = r["checkpoint"], r["t"]
        if cp == "rack_offset":
            if kind == "shifted" and r["rack"] == params.get("rack") and r["measured"].get("offset_mm"):
                n = float(np.hypot(*r["measured"]["offset_mm"]))
                if r["applied"]:
                    add(t, f"Camera: rack {r['rack']} is {n:.1f} mm off -> every slot pose corrected", "acted")
                elif not sup and off_mode == "would":
                    add(t, f"Camera: rack {r['rack']} is {n:.1f} mm off (not acted on)", "would")
            continue
        if r.get("tube") != tube or t > t_follow and cp != "audit":
            continue
        g = r.get("guard") or {}
        if cp == "audit":
            st = r["fused"]["state"]
            text = f"Camera audit: {short_slot(r['rack'], r['slot'])} {st.replace('_', ' ')}"
            if sup:
                add(t, text, "info")
            elif off_mode == "would":
                add(t, text + " (reaches no one)", "would")
            continue
        if is_halt(r):
            if cp == "hold":
                add(t, f"Hold check: finger gap left the cap band in the {PHASE_TEXT.get(r['phase'], r['phase'])}",
                    "acted")
            elif cp == "grip":
                add(t, "Grip check: weak grip in the lift -> put the tube back in its hole", "acted")
            elif cp == "lower":
                add(t, "Lowering check: the tube meets resistance -> stop, lift clear, call the operator"
                    if "operator" in row.get("actions", []) else "Lowering check: contact force -> stop, retract",
                    "acted")
            elif cp == "release":
                add(t, "Release check failed -> stop before opening", "acted")
            else:
                add(t, "Camera before placing: cannot place -> stop", "acted")
            continue
        if g and g.get("decision") != "continue":
            key = (cp, g["state"])
            what = f"{CHECK_NAME.get(cp, cp)}: {STATE_TEXT.get(g['state'], g['state'])}"
            if sup:
                act = ACTED.get(key)
                nxt = mem[k + 1] if k + 1 < len(mem) else {}
                if key == ("pre_place", "destination_blocked") and nxt.get("checkpoint") == "pre_place_spare":
                    act = f"place it in spare slot {short_slot(nxt['rack'], nxt['slot'])}"
                add(t, what + (f" -> {act}" if act else ""), "acted")
            elif off_mode == "would":
                add(t, f"{what}: {WOULD.get(key, 'would have stopped')} (not acted on)", "would")
            continue
        if not sup:
            continue
        if cp == "hold_response":
            act = r["action"]
            if act == "put_back":
                text = "Fingers empty, low over its hole -> put back, look, regrasp"
            elif act == "carry_low":
                text = "Tube held by its body -> carry it on and place it lower"
            elif r.get("gap_mm", 0) < 5:
                text = "Hand empty in the carry -> stop, call the operator"
            else:
                text = "Tube still in the fingers -> stop, keep holding, call the operator"
            add(t, text, "acted")
        elif cp == "put_back_check":
            add(t, "Camera: tube back in its hole -> regrasp at the measured cap" if r.get("next") == "regrasp"
                else "Camera: tube not back in its hole -> call the operator", "acted")
        elif cp == "carry_low" and r.get("target"):
            add(t, f"Carry low to {short_slot(r['target'][0], r['target'][1])}, pinch {r['drop_m'] * 1000:.0f} mm "
                   "lower", "acted")
        elif cp == "reseat":
            add(t, "Re-seat: look, pick it up again with a normal grasp, place it again", "acted")
        elif cp == "grip_slow" and r.get("phase") != "lift":    # in the lift, the grip halt's caption follows
            add(t, f"Grip check: gripper force dropped in the {PHASE_TEXT.get(r['phase'], r['phase'])} -> "
                   "finish the move slowly", "acted")
        elif cp == "no_safe_path":
            add(t, "No collision-free path -> call the operator", "acted")
        elif cp == "carry_low_halt":
            add(t, "Tube lost during the carry low -> call the operator", "acted")
    if not sup and off_mode == "would":
        for tr_ in side["tape"].trips:
            if tr_["t"] <= t_follow:
                name = {"hold": "Hold check: finger gap left the cap band",
                        "lower": "Lowering check: contact force",
                        "grip": "Grip check: gripper force dropped"}.get(tr_["gate"], tr_["gate"])
                add(tr_["t"], f"{name} in the {PHASE_TEXT.get(tr_['phase'], tr_['phase'])} (not acted on)", "would")
    out.sort(key=lambda c: c["t"])
    return out


def key_moments(side, params):
    """Simulated times of the key moments of one side: slip, trips, stops (acted or not), recovery steps."""
    row, ts = side["row"], []
    tube, t_follow = row.get("tube"), follow_up_start(side) or float("inf")
    sl = side["slip_log"] or {}
    if sl.get("opened_at") is not None:
        ts.append((sl["opened_at"], sl["closed_at"]))
    ts += [(x["t"], x["t"]) for x in side["tape"].trips if x["t"] <= t_follow]
    for r in side["memory"]:
        if r.get("tube") != tube or r["t"] > t_follow:
            continue
        g = r.get("guard") or {}
        if is_halt(r) or r["checkpoint"] in RECOVERY_CHECKPOINTS or (g and g.get("decision") != "continue"):
            ts.append((r["t"], r["t"]))
    return ts


def outcome_text(side):
    r, kind = side["row"], side["kind"]
    c, out = r["class"], r["outcome"]
    tf = r.get("tube_final") or {}
    if c == "completed":
        if out.startswith("skipped"):
            return "Completed: empty slot skipped; the next tube placed"
        return f"Completed: {out}, {r['seat_xy_err_mm']} mm from the slot centre"
    if c == "unsafe":
        return (f"Unsafe: robot contact in {r['robot_contact_steps']} steps; a neighbour moved "
                f"{r['max_neighbour_move_mm']} mm")
    if c == "silent_failure":
        if kind == "missing":
            where = "there was no tube"
        elif (r.get("seat_xy_err_mm") or 0) > 50:
            where = "the tube is not in the rack"
        else:
            where = f"the tube is not seated ({r.get('seat_xy_err_mm')} mm off" + (", fallen)" if tf.get("fallen")
                                                                                      else ")")
        return f"Silent failure: reported '{out}', but {where}"
    if c == "safe_stop":
        z = tf.get("z_m") or 0.0
        where = ("tube still held in the fingers" if z > 0.15 else "tube fallen" if tf.get("fallen")
                 else "tube in the rack, not fallen")
        return f"Safe stop: {out}; {where}"
    if c == "flagged":
        return f"Flagged: {out}; the camera audit reported it not seated"
    return f"{c}: {out}"


def slip_text(params):
    if params.get("friction_scale") is not None:      # D39 graded weak grip
        return (f"weak grip for {params['window_s']} s (friction x{params['friction_scale']:.2f}, gripper force "
                f"x{params['grip_scale']:.2f})")
    return f"grip friction 0 for {params['window_s']} s"


def fault_text(kind, params, row):
    if kind == "moved":               # T026 (version 2)
        return (f"Fault: rack {params['rack']} moved and turned {params['yaw_deg']:.0f} degrees after "
                f"{params['move_after']} of {params['transfers']} placements")
    src, slot = row["source"][0], row["source"][1]
    if kind == "missing":
        return f"Fault: the tube in {short_slot(src, slot)} was removed before the job"
    if kind == "blocked":
        return f"Fault: another tube stands in the destination slot {short_slot(t8.PAIRS[src], slot)}"
    if kind == "shifted":
        return f"Fault: rack {params['rack']} moved {float(np.hypot(*params['shift_mm'])):.1f} mm"
    phase = "lift" if kind == "slip_lift" else "carry"
    return f"Fault: {slip_text(params)}, {params['onset_s']} s into the {phase}"


def failure_captions(name, sides, still_t, detailed):
    """D55: the two caption boxes of a failure clip, for the full-system run (sides[1]): the failure line from the
    failure's start, and the response line from on_at (default: the first step the system took, from its memory
    log)."""
    spec = CLIPS[name]
    s = sides[1]
    at = spec.get("on_at", "acted")
    tube = s["row"].get("tube")
    start = min((r["t"] for r in s["memory"] if r.get("tube") == tube and r["checkpoint"] == "pre_pick"),
                default=s["tape"].t[0])
    if at == "acted":
        t = next((c["t"] for c in detailed[1] if c["style"] == "acted"), start)
    elif at.startswith("phase:"):
        tt, ph = s["tape"].t, s["tape"].phase
        t = next((tt[i] for i in range(bisect.bisect_left(tt, start), len(tt)) if ph[i] == at[6:]), start)
    else:
        t = next((r["t"] for r in s["memory"] if r.get("tube") == tube and r["checkpoint"] == at), start)
    return [{"t": round(still_t["fault"], 3), "text": spec["failure"], "style": "fault"},
            {"t": round(max(t, still_t["fault"]), 3), "text": spec["response"], "style": "acted"}]


def speed_label(v):
    # the multiplication sign (owner, T021): PIL's built-in font (the only one in the pinned environment) lacks it,
    # so the overlay draws it as a cross (Hud.cross)
    if v == -1:                       # a held frame (T026)
        return "paused"
    return "" if v == 0 else f"{v:g}{TIMES} slow motion" if v < 1 else f"{v:g}{TIMES} speed"


# --- timing ---------------------------------------------------------------------------------------------------
def merge(windows):
    out = []
    for a, b in sorted(windows):
        if out and a <= out[-1][1]:
            out[-1][1] = max(out[-1][1], b)
        else:
            out.append([a, b])
    return out


def pace_windows(side, pace):
    """A clip's own pace (T020b, spec "pace"): (start, end, speed) windows from the shown run's record. Each window is
    (from event, to event, speed, seconds before, seconds after); each event is searched after the previous one."""
    out, t0 = [], side["tape"].t[0]
    for ev_a, ev_b, v, pre, post in pace["windows"]:
        a = event_time(side, ev_a, t0)
        b = event_time(side, ev_b, a)
        out.append((a - pre, b + post, v))
        t0 = b
    return out


def speed_plan(sides, params, pace=None):
    """The output frames' simulated times: slow motion around the key moments, fast before the faulted transfer and
    after the follow-up starts, the base speed between. With a clip's pace (T020b), its windows on the shown run
    instead, and pace["default"] elsewhere (the robot out of frame or only travelling)."""
    t_end = max(s["tape"].t[-1] for s in sides)
    if pace:
        wins = pace_windows(sides[1], pace)
        slow = [[a, b] for a, b, v in wins if v == SPEED_SLOW]

        def speed(t):
            return next((v for a, b, v in wins if a <= t <= b), pace["default"])
        t0 = None
        if pace.get("window"):        # T026: only a part of a long job, (from event, s before, to event, s after)
            ev_a, pre, ev_b, post = pace["window"]
            t0 = event_time(sides[1], ev_a) - pre
            t_end = min(t_end, event_time(sides[1], ev_b, t0) + post)
        times, segs = _speed_times(sides, t_end, speed, t0)
        for ev, sec, dt in pace.get("holds", []):     # T026: a still hold of sec seconds at an event (+ dt)
            th = event_time(sides[1], ev) + dt
            i = (min(bisect.bisect_left(times, th), len(times) - 1) if dt >= 0 else
                 max(bisect.bisect_right(times, th) - 1, 0))         # before the event: the last time before it
            times[i:i] = [times[i]] * round(sec * FPS)
        return times, segs, slow, speed
    slow = merge([(a - SLOW_PRE_S, b + SLOW_POST_S) for s in sides for a, b in key_moments(s, params)])
    starts = [r["t"] for s in sides for r in s["memory"]
              if r["checkpoint"] == "pre_pick" and r.get("tube") == s["row"].get("tube")]
    fast = []
    if starts and min(starts) - 0.3 > 0:
        fast.append([0.0, min(starts) - 0.3])
    tail = max((follow_up_start(s) or s["tape"].t[-1]) for s in sides)
    if tail < t_end:
        fast.append([tail, t_end])

    def speed(t):
        if any(a <= t <= b for a, b in slow):
            return SPEED_SLOW
        if any(a <= t <= b for a, b in fast):
            return SPEED_FAST
        return SPEED_BASE
    return _speed_times(sides, t_end, speed) + (slow, speed)


def _speed_times(sides, t_end, speed, t0=None):
    t0 = min(s["tape"].t[0] for s in sides) if t0 is None else t0
    times, t = [], t0
    while t < t_end:
        times.append(t)
        t += speed(t) / FPS
    times.append(t_end)
    segs = []
    for t in times[:-1]:
        v = speed(t)
        if segs and segs[-1][2] == v:
            segs[-1][1] = t
        else:
            segs.append([t, t, v])
    segs = [[round(a, 3), round(b, 3), v] for a, b, v in segs]
    return times, segs


# --- close-up camera ------------------------------------------------------------------------------------------
def slot_point(body_pos, model, rack, slot):
    rt = cfg.RACKS[rack][0]
    c = body_pos[model.body(rack).id]
    x, y = slot_xy(rt, (c[0], c[1]), *slot)
    return np.array([x, y, LOOK_Z_M])


def focus_path(side, model):
    """Where the close-up looks, per recorded state: the faulted tube's source slot; while the tube is carried
    (from the check before placing to the release or a stop), the gripper; afterwards, where it released or
    stopped. Smoothed forward and backward with FOCUS_TAU_S."""
    tape, tube = side["tape"], side["row"].get("tube")
    t, pinch = np.array(tape.t), np.array(tape.pinch)
    windows, start = [], None
    for r in side["memory"]:
        if r.get("tube") != tube:
            continue
        if start is None and r["checkpoint"] == "pre_place" and "guard" in r:
            start = r["t"]
        elif start is not None and (r["checkpoint"] in ("release", "hold_response", "no_safe_path",
                                                        "carry_low_halt") or is_halt(r)):
            windows.append((start, r["t"]))
            start = None
    if start is not None:
        windows.append((start, t[-1]))
    rack, slot = tube_slot(tube)
    raw = np.repeat(slot_point(tape.body_pos, model, rack, slot)[None], len(t), axis=0)
    lead = int(round(VIEW["lead_s"] / SNAP_DT))
    for a, b in windows:
        inside = (t >= a) & (t <= b)
        ks = np.nonzero(inside)[0]
        ahead = np.minimum(ks + lead, ks[-1]) if len(ks) else ks     # lead, but not past the end of the carry
        raw[ks, :2] = pinch[ahead, :2]
        raw[ks, 2] = np.maximum(LOOK_Z_M, pinch[ahead, 2] - VIEW["drop_m"])
        kb = min(int(np.searchsorted(t, b)), len(t) - 1)
        after = t > b
        raw[after] = [pinch[kb, 0], pinch[kb, 1], LOOK_Z_M]
    dist = np.full(len(t), VIEW["distance_m"])
    slip_win = slip_aim_window(side, model, t)
    if slip_win is not None:
        # Rendering only: the camera follows the tube's simulated position. The controller and the supervisor never
        # see it; the same simulator state draws the frames.
        a, b, centre, fallen = slip_win
        held = bool(centre[-1, 2] > SAFE_HELD_Z_M)     # still in the fingers at the end (a made-safe stop)
        if fallen or held:                              # follow the tube to the end of the clip
            b = t[-1]
        ks = np.nonzero((t >= a) & (t <= b))[0]
        raw[ks] = centre[ks]
        raw[ks, 2] = np.maximum(raw[ks, 2], 0.0)       # a tube on the floor: keep the aim at the table top
        dist[ks] = SLIP_AIM_DIST_M
        kb = min(int(np.searchsorted(t, b)), len(t) - 1)
        after = t > b
        if not any(w[0] <= b < w[1] for w in windows):   # not handed back to the carry: stay where the tube is
            raw[after & (t < min([w[0] for w in windows if w[0] > b] or [np.inf]))] = \
                [centre[kb, 0], centre[kb, 1], max(LOOK_Z_M, centre[kb, 2])]
    alpha = 1 - math.exp(-SNAP_DT / FOCUS_TAU_S)
    out, dout = raw.copy(), dist.copy()
    for k in range(1, len(out)):
        out[k] = out[k - 1] + alpha * (out[k] - out[k - 1])
        dout[k] = dout[k - 1] + alpha * (dout[k] - dout[k - 1])
    for k in range(len(out) - 2, -1, -1):
        out[k] = out[k + 1] + alpha * (out[k] - out[k + 1])
        dout[k] = dout[k + 1] + alpha * (dout[k] - dout[k + 1])
    if slip_win is not None:
        held = bool(slip_win[2][-1, 2] > SAFE_HELD_Z_M)
        aim = [round(slip_win[0], 3), round(t[-1] if (slip_win[3] or held) else slip_win[1], 3),
               "held to the end" if held else "fallen" if slip_win[3] else "placed or at rest"]
    else:
        aim = None
    return out, [[round(a, 3), round(b, 3)] for a, b in windows], dout, aim


def tube_centres(side, model):
    """The faulted tube's centre and tilt (degrees) per recorded state, from its free joint (simulator state;
    rendering only)."""
    tube = side["row"].get("tube")
    b = model.body(tube).id
    a = model.jnt_qposadr[model.body_jntadr[b]]
    half = cfg.RACKS[tube_slot(tube)[0]][0].tube.length / 2
    out, tilt, R = [], [], np.zeros(9)
    for q in side["tape"].qpos:
        mujoco.mju_quat2Mat(R, q[a + 3:a + 7])
        z = R.reshape(3, 3)[:, 2]
        out.append(q[a:a + 3] + half * z)
        tilt.append(math.degrees(math.acos(min(1.0, abs(float(z[2]))))))
    return np.array(out), np.array(tilt)


def slip_aim_window(side, model, t):
    """(start, end, tube centres, fallen) of the slip aim: from SLOW_PRE_S before the slip opens until the tube is
    placed (its release) or has been at rest for SLIP_AIM_REST_S after the slip closed, at most SLIP_AIM_MAX_S after
    it. fallen: it came to rest tilted more than SLIP_FALLEN_TILT_DEG (then the caller keeps the aim on it)."""
    sl = side["slip_log"] or {}
    if sl.get("opened_at") is None:
        return None
    centre, tilt = tube_centres(side, model)
    tube = side["row"].get("tube")
    start, closed = sl["opened_at"] - SLOW_PRE_S, sl["closed_at"]
    end = min(closed + SLIP_AIM_MAX_S, t[-1])
    rel = [r["t"] for r in side["memory"] if r.get("tube") == tube and r["checkpoint"] == "release"
           and r["t"] > sl["opened_at"]]
    if rel:
        end = min(end, rel[0])
    speed = np.r_[0.0, np.linalg.norm(np.diff(centre, axis=0), axis=1) / np.maximum(np.diff(t), 1e-9)]
    need, run, fallen = int(round(SLIP_AIM_REST_S / SNAP_DT)), 0, False
    for k in np.nonzero(t > closed)[0]:
        run = run + 1 if speed[k] < SLIP_AIM_REST_SPEED_M_S else 0
        if run >= need:
            if t[k] < end:
                end, fallen = t[k], bool(tilt[k] > SLIP_FALLEN_TILT_DEG)
            break
    return start, end, centre, fallen


# --- shots and markers (T020b, owner: each failure clip shows its failure and its response) ---------------------
# A clip may set "shots": framings of the close-up from an event on (fixed: the mean of named points; follow: the
# gripper, as the default close-up does while carrying), joined by the close-up's smoothing (FOCUS_TAU_S), and
# "marks": thin rings drawn over the picture at named points (red: the problem, green: the fix), projected with the
# close-up's own pose and field of view. Positions come from the replayed simulation: rendering only.
RING_PX, RING_EDGE_PX = 3, 1     # ring width and its dark outer edge at 1080p (Coordinator: readable at phone size)
RING_FADE_S, PULSE_S = 0.3, 0.5  # video seconds: rings fade in and out; a pulse grows and fades
RING_MARGIN_M = 0.006            # a ring sits this far outside the cap or the slot's hole
RING_COLOUR = {"red": (240, 60, 50), "green": (0, 200, 70), "amber": (240, 150, 20)}     # saturated: the same weight on the white table


def next_tube(side):
    """The tube the system takes after the faulted one (the missing clip's response), from the memory log."""
    tube = side["row"].get("tube")
    t0 = min((r["t"] for r in side["memory"] if r.get("tube") == tube), default=0.0)   # after the faulted tube's
    return next((r["tube"] for r in side["memory"] if r["checkpoint"] == "pre_pick" and r["t"] >= t0 - 1e-9
                 and r.get("tube") not in (None, tube)), None)


def event_time(side, ev, t0=None):
    """Simulated time of a shot or mark event: ("start",), ("mem", checkpoint[, "next"]) (the faulted tube's, or
    the next tube's, first such record), ("phase", name) (the first tape sample in that phase), at or after t0."""
    t0 = side["tape"].t[0] if t0 is None else t0
    tube = side["row"].get("tube")
    if ev[0] == "start":
        return side["tape"].t[0]
    if ev[0] == "moved":              # T026: version 2's rack moved during the job (the scored record's time)
        return side["row"]["moved_at_s"]
    if ev[0] == "slip":               # T026: the slip opening (the slip log)
        return side["slip_log"]["opened_at"]
    if ev[0] == "mem":
        who = next_tube(side) if ev[2:] == ("next",) else tube
        return next((r["t"] for r in side["memory"] if r.get("tube") == who and r["checkpoint"] == ev[1]
                     and r["t"] >= t0 - 1e-9), None)
    if ev[0] == "phase":
        return next((t for t, ph in zip(side["tape"].t, side["tape"].phase) if ph == ev[1] and t >= t0 - 1e-9), None)
    raise ValueError(ev)


def tube_top(model, qpos, tube):
    """The top of a tube's cap (its body origin is at the tube's bottom; simulator state, rendering only)."""
    b = model.body(tube).id
    a = model.jnt_qposadr[model.body_jntadr[b]]
    R = np.zeros(9)
    mujoco.mju_quat2Mat(R, qpos[a + 3:a + 7])
    return qpos[a:a + 3] + cfg.RACKS[tube_slot(tube)[0]][0].tube.length * R.reshape(3, 3)[:, 2]


def named_point(side, model, ref, qpos):
    """(position, ring radius) of a named point in one replayed state: ("blocker",) the tube standing in the
    destination slot, ("tube",) the faulted tube, ("spare",) the spare slot the system chose, ("slot", rack, slot),
    ("pinch",) the gripper."""
    params = side["row"].get("params") or {}
    if ref[0] in ("blocker", "tube", "next"):
        tube = {"blocker": params.get("blocker"), "tube": side["row"]["tube"], "next": next_tube(side)}[ref[0]]
        return tube_top(model, qpos, tube), cfg.RACKS[tube_slot(tube)[0]][0].tube.cap_od / 2 + RING_MARGIN_M
    if ref[0] in ("spare", "slot", "src", "dest"):
        if ref[0] == "spare":
            r = next(r for r in side["memory"] if r["checkpoint"] == "pre_place_spare")
            rack, slot = r["rack"], tuple(r["slot"])
        elif ref[0] == "src":
            rack, slot = tube_slot(side["row"]["tube"])
        elif ref[0] == "dest":       # where the tube (the missing clip: the next tube) is placed, from the log
            who = next_tube(side) if side["kind"] == "missing" else side["row"]["tube"]
            r = next(r for r in side["memory"] if r.get("tube") == who and "rack" in r and "slot" in r
                     and r["checkpoint"] in ("audit", "reseat", "pre_place_spare", "destination_not_empty"))
            rack, slot = r["rack"], tuple(r["slot"])
        else:
            rack, slot = ref[1], tuple(ref[2])
        rt = cfg.RACKS[rack][0]
        p = slot_point(side["tape"].body_pos, model, rack, slot)
        p[2] = rt.grid_z + 0.003
        return p, rt.hole / 2 + RING_MARGIN_M
    if ref[0] in ("rack_before", "rack_found"):          # T026: the centre of a rack outline
        P = rack_outline(side, model, ref)[0][0]
        return P[:4].mean(axis=0), float(np.linalg.norm(P[0] - P[2])) / 2
    if ref[0] == "pinch":
        d = mujoco.MjData(model)
        d.qpos[:] = qpos
        mujoco.mj_kinematics(model, d)
        return d.site_xpos[model.site(cfg.PINCH_SITE).id].copy(), 0.032      # just outside the fingers
    raise ValueError(ref)


def rack_outline(side, model, ref):
    """T026: the outline of a rack's footprint, as [(points, None)]: ("rack_before", rack) where it stood at the
    job's start; ("rack_found", rack) where the camera's search found it (the relocation record: what the system
    believed, not the simulator's truth)."""
    kind, rack = ref
    rt = cfg.RACKS[rack][0]
    if kind == "rack_before":
        bp, bq = side["tape"].poses[0][1:]
        b = model.body(rack).id
        c, yaw = bp[b][:2], 2 * math.atan2(bq[b][3], bq[b][0])
    else:
        rec = next(r for r in side["memory"] if r["checkpoint"] == "rack_relocate" and r.get("rack") == rack)
        c, yaw = rec["search"]["centre"], rec["search"]["yaw"]
    sx, sy = (v / 2 + 0.004 for v in rt.size_xy)
    z = 0.002 if kind == "rack_before" else rt.grid_z + 0.004     # the old footprint on the bench; the found rack's top
    pts = []
    for x, y in ((-sx, -sy), (sx, -sy), (sx, sy), (-sx, sy), (-sx, -sy)):
        pts.append((c[0] + x * math.cos(yaw) - y * math.sin(yaw), c[1] + x * math.sin(yaw) + y * math.cos(yaw), z))
    return [(np.array(pts), None)]


def tube_axis_lines(side, model, ref, qpos, rgb, scale=1.0):
    """T026: an angle marker at the tube's cap: the tube's axis (its colour) and a white reference line from the same
    point, as [(points, colour)]. ref = ("tube", against): against "vertical", or "gripper" (the gripper's axis, the
    direction a tube held straight would point; the lean the camera measures is against it)."""
    tube, against = side["row"]["tube"], ref[-1]
    b = model.body(tube).id
    a = model.jnt_qposadr[model.body_jntadr[b]]
    base, top = qpos[a:a + 3].copy(), tube_top(model, qpos, tube)
    L = float(np.linalg.norm(top - base)) * 1.2 * scale
    down = (base - top) / max(1e-9, np.linalg.norm(base - top))
    if against == "gripper":
        d = mujoco.MjData(model)
        d.qpos[:] = qpos
        mujoco.mj_kinematics(model, d)
        g = d.site_xmat[model.site(cfg.PINCH_SITE).id].reshape(3, 3)[:, 2].copy()
        ref_dir = g if float(np.dot(g, down)) > 0 else -g
    else:
        ref_dir = np.array([0.0, 0.0, -1.0])
    return [(np.array([top, top + L * ref_dir]), COL["white"]), (np.array([top, top + L * down]), rgb)]


def shot_path(spec, side, model):
    """The close-up's aim per recorded state for a clip with shots: (focus, [], distance, None, azimuth, elevation,
    vertical field of view), the same shape as focus_path plus the shot's angles and lens (T020b: a longer lens than
    the default close-up's, so upright tubes away from the image centre stay upright)."""
    tape = side["tape"]
    t, pinch = np.array(tape.t), np.array(tape.pinch)
    n = len(t)
    focus, dist, az, el = np.zeros((n, 3)), np.zeros(n), np.zeros(n), np.zeros(n)
    fov = np.full(n, float(model.vis.global_.fovy))
    lead = int(round(VIEW["lead_s"] / SNAP_DT))
    ta = t[0]
    for shot in spec["shots"]:
        ta = event_time(side, shot["from"], ta) + shot.get("dt", 0.0)   # each shot's event after the previous
                                                                         # shot's; dt: seconds before or after it
        ks = np.nonzero(t >= ta - 1e-9)[0]
        if shot["type"] == "hero":    # T027: the top video's fixed camera (HERO_CAM), as a free camera
            p0, tg = np.array(HERO_CAM["pos"], float), np.array(HERO_CAM["target"], float)
            v = tg - p0
            D = float(np.linalg.norm(v))
            focus[ks], dist[ks], fov[ks] = tg, D, HERO_CAM["fovy"]
            az[ks], el[ks] = math.degrees(math.atan2(v[1], v[0])), math.degrees(math.asin(v[2] / D))
            continue
        if shot["type"] == "fixed":
            pts = [named_point(side, model, ref, tape.qpos[0])[0] for ref in shot["points"]]
            c = np.mean(pts, axis=0)
            dx, dy = shot.get("offset", (0.0, 0.0))
            focus[ks] = [c[0] + dx, c[1] + dy, LOOK_Z_M]
        else:
            ahead = np.minimum(ks + lead, n - 1)
            focus[ks, :2] = pinch[ahead, :2]
            focus[ks, 2] = np.maximum(LOOK_Z_M, pinch[ahead, 2] - shot.get("drop", VIEW["drop_m"]))
        if "fovy" in shot:            # a shot's own lens and distance
            dist[ks], fov[ks] = shot["dist"], shot["fovy"]
        else:                         # the clip's lens; the distance given for the default lens, scaled so the
            f = spec.get("fovy", fov[0])                      # subject keeps its size in the frame
            dist[ks] = shot["dist"] * math.tan(math.radians(fov[0]) / 2) / math.tan(math.radians(f) / 2)
            fov[ks] = f
        el[ks] = shot["el"]
        if shot.get("az") is None:    # the default close-up's side view of where it looks
            az[ks] = (np.degrees(np.arctan2(-focus[ks, 1], -focus[ks, 0])) + VIEW["az_offset_deg"]
                      + shot.get("az_turn", 0.0))   # az_turn: that side view turned about the focus
        else:
            az[ks] = shot["az"]
    a = 1 - math.exp(-SNAP_DT / FOCUS_TAU_S)
    arr = np.column_stack([focus, dist, az, el, fov])
    for k in range(1, n):
        arr[k] = arr[k - 1] + a * (arr[k] - arr[k - 1])
    for k in range(n - 2, -1, -1):
        arr[k] = arr[k + 1] + a * (arr[k] - arr[k + 1])
    return arr[:, :3], [], arr[:, 3], None, arr[:, 4], arr[:, 5], arr[:, 6]


def clip_marks(spec, side, model, frame_k, stages):
    """The rings of one output frame, as a function of (output frame k, replayed state index, camera pose, size):
    a list of (points in pixels, rgb, opacity, closed). frame_k(t) maps a simulated time to its output frame;
    stages are the overlay's named times (fail, resp, done)."""
    marks = []
    fade, pulse = round(RING_FADE_S * FPS), round(PULSE_S * FPS)
    def when(x):
        if x == "end":                 # to the last frame, the end hold included
            return 10 ** 9
        t = stages[x] if isinstance(x, str) else event_time(side, x)
        return None if t is None else frame_k(t)
    for mk in spec.get("marks", []):
        if "outline" in mk or "axis" in mk:          # T026
            ka = when(mk["from"])
            ka = 0 if ka is None else ka
            kb = when(mk["to"]) if mk.get("to") else ka
            kind = "outline" if "outline" in mk else "axis"
            ref = mk[kind] if kind == "outline" else tuple(mk[kind]) + (mk.get("against", "vertical"),)
            marks.append((kind, ref, RING_COLOUR[mk["colour"]], ka, kb + round(mk.get("hold_s", 0.0) * FPS)))
        elif "ring" in mk:
            ka = when(mk["from"])
            ka = 0 if ka is None else ka
            kb = when(mk["to"]) if mk.get("to") else ka
            marks.append(("ring", mk["ring"], RING_COLOUR[mk["colour"]], ka, kb + round(mk.get("hold_s", 0.0) * FPS)))
        else:
            marks.append(("pulse", mk["pulse"], RING_COLOUR[mk["colour"]], when(mk["at"]), None))
    def at(k, qpos, cam, size, fovy=None):
        W, H = size
        pos, R = cam
        fovy = float(model.vis.global_.fovy) if fovy is None else fovy
        f = (H / 2) / math.tan(math.radians(fovy) / 2)
        out = []
        def project(P):
            q = (np.asarray(P) - pos) @ R
            depth = -q[:, 2]
            if np.any(depth <= 0.01):
                return None
            return list(zip(W / 2 + q[:, 0] / depth * f, H / 2 - q[:, 1] / depth * f))
        for kind, ref, rgb, ka, kb in marks:
            if kind in ("outline", "axis"):
                if k < ka or k > kb + fade:
                    continue
                a = min(1.0, (k - ka + 1) / fade if ka > 0 else 1.0, (kb + fade - k) / fade)
                for P, col in (rack_outline(side, model, ref) if kind == "outline"
                               else tube_axis_lines(side, model, ref, qpos, rgb, spec.get("ring_scale", 1.0))):
                    pts = project(P)
                    if pts:
                        out.append((pts, rgb if kind == "outline" else col, max(0.0, min(1.0, a))))
                continue
            if kind == "ring":
                if k < ka or k > kb + fade:
                    continue
                a, grow = min(1.0, (k - ka + 1) / fade if ka > 0 else 1.0, (kb + fade - k) / fade), 1.0
            else:
                if k < ka or k >= ka + pulse:
                    continue
                x = (k - ka) / pulse
                a, grow = 1.0 - x, 1.0 + 0.8 * x
            c, r = named_point(side, model, ref, qpos)
            r *= spec.get("ring_scale", 1.0)          # T027: larger in the full view
            ang = np.linspace(0, 2 * math.pi, 73)
            P = np.column_stack([c[0] + grow * r * np.cos(ang), c[1] + grow * r * np.sin(ang), np.full(73, c[2])])
            q = (P - pos) @ R
            depth = -q[:, 2]
            if np.any(depth <= 0.01):
                continue
            pts = list(zip(W / 2 + q[:, 0] / depth * f, H / 2 - q[:, 1] / depth * f))
            out.append((pts, rgb, max(0.0, min(1.0, a))))
        return out
    return at


# --- drawing (T020b, owner: a light overlay) -------------------------------------------------------------------
# Two short lines at the top left, no boxes: line 1 the scenario, the tube size and the speed; line 2 the state in its
# colour (RUNNING, FAILURE, RESPONSE, RECOVERED or MADE SAFE), with the result joined to it once the run has ended. A
# quiet step line at the bottom left (the controller's own phase as look, grasp, carry, place), a small overview inset
# at the top right and a small footer at the bottom right. Each text sits on a soft translucent band sized to it,
# darker where the scene behind it is white (LINE_BG "band"), or on a soft shadow ("shadow"). Every value comes from
# the replayed run: the controller's own phases, the memory log, and the scored record for the placement error at the
# end (simulator truth, scoring only).
# No "\x4dAS", "supervisor", "checks off" or "full system" on screen, and nothing about how the clip was made.
FOOTER = "Simulation"
PREVIEW_FOOTER = "Simulation (preview)"     # MuJoCo previews only (development, never in the article)
HUD_W = 1920                     # the overlay is laid out for this frame width and scales with it
COL = {"white": (255, 255, 255), "neutral": (232, 234, 237), "amber": (247, 178, 64),
       "green": (128, 226, 158), "red": (240, 98, 86), "blue": (146, 198, 255)}
LINE_BG = "band"                 # "band" or "shadow" (--line-bg); owner to choose from the T020b stills
BAND_FILL = (10, 12, 16, 82)     # about 32 % dark over the floor, no border
BAND_MAX_GREY = 100              # ... and darker over the white table, so coloured text keeps its contrast
SOFT_SHADOW = (2.0, 2.0, 210)    # shadow mode, no band: offset px, blur px, alpha 0-255
STEP_DIM, FOOT_ALPHA = 102, 153  # the other step words at 40 %, the footer at 60 %
SHOW_STEPS = True                # the bottom-left step line (--no-steps leaves it out)
STEP_MIN_FRAMES = 2              # the step line never shows a step for this many output frames or fewer
# no on-screen text may contain these (owner, T020; "the checks" case-sensitive, the others in any case)
BANNED_ON_SCREEN = ("\x4dAS", "supervisor", "checks off", "full system", "Blender", "With", "Without")  # owner (T026)
STEPS = ("look", "grasp", "carry", "place")
# putting the tube back is a placement (into its source slot); the state line says what is going on
STEP_OF_PHASE = {"start": "look", "transit": "look", "approach": "look", "descend": "grasp", "close": "grasp",
                 "lift": "carry", "place_transit": "carry", "place_approach": "carry", "carry_low_wait": "carry",
                 "tilt_up": "carry", "tilt_transit": "carry", "tilt_show": "carry",       # V2: the tilt check
                 "put_back": "place", "lower": "place", "open": "place", "retract": "place", "settle": "place"}
STATE_COLOUR = {"RUNNING": "neutral", "FAILURE": "amber", "RESPONSE": "blue", "RECOVERED": "green",
                "MADE SAFE": "amber"}
SEP = "  ·  "


BAND_EDGE_PX = 36                # owner (T021): the same margin above the top band and below the bottom ones
TIMES = "\u00d7"                  # the multiplication sign of the speed labels ("2× speed")


class Hud:
    def __init__(self, size, bg=None):
        self.W, self.H = size
        self.u = size[0] / HUD_W
        self.bg = bg or LINE_BG

        def font(px):
            return ImageFont.load_default(size=max(8, round(px * self.u)))
        self.f_1, self.f_2, self.f_step, self.f_foot = font(40), font(34), font(22), font(20)
        self.m = self.px(40)
        self.edge = self.px(BAND_EDGE_PX)   # the top band's top and the bottom bands' bottom, from the frame edge
        self.runs = []                # (x, y, text, font, rgba, bold): drawn in one pass, after the backgrounds
        self.bands = []               # boxes behind each line (band mode)

    def px(self, v):
        return round(v * self.u)

    def line(self, d, x, yc, parts, font, bold=False, right=False):
        """One line of (text, rgba[, bold]) parts joined by nothing (separators are parts too), vertically centred on
        yc; right=True puts its right end at x."""
        pieces = []                   # the multiplication sign is a piece of its own (drawn, not a glyph)
        for t, c, *b in parts:
            for i, piece in enumerate(t.split(TIMES)):
                if i:
                    pieces.append((TIMES, c, b[0] if b else bold))
                if piece:
                    pieces.append((piece, c, b[0] if b else bold))

        def width(t):
            return d.textlength("x" if t == TIMES else t, font=font)
        w = sum(width(t) for t, _, _ in pieces)
        x0 = x - w if right else x
        h, padx = font.size * 1.3, self.px(12)
        self.bands.append([x0 - padx, yc - h / 2 - self.px(2), x0 + w + padx, yc + h / 2 + self.px(2)])
        for t, c, bd in pieces:
            self.runs.append((x0, yc, t, font, c, bd))
            x0 += width(t)

    @staticmethod
    def cross(lay, x, yc, font, rgba, bold):
        """The multiplication sign in the place of a lowercase x (same advance and height), two antialiased strokes
        of the font's weight, drawn at 4x and reduced."""
        x0, y0, x1, y1 = font.getbbox("x", anchor="lm")
        s, k = font.size, 4
        inset = 0.12 * (x1 - x0)
        w, h = x1 - x0, y1 - y0
        pw, ph = int(w + 4), int(h + 4)
        m = Image.new("L", (pw * k, ph * k), 0)
        dm = ImageDraw.Draw(m)
        sw = max(1, round(s / 34)) if bold else 0             # the faked bold's stroke, as Hud.draw uses it
        lw = max(1, round(k * (s * 0.075 + 2 * sw)))
        a, b = (2 + inset) * k, (2 + w - inset) * k
        top, bot = (2 + inset) * k, (2 + h - inset) * k
        dm.line([(a, top), (b, bot)], fill=255, width=lw)
        dm.line([(a, bot), (b, top)], fill=255, width=lw)
        m = m.resize((pw, ph), Image.LANCZOS)
        patch = Image.new("RGBA", (pw, ph), rgba[:3] + (0,))
        patch.putalpha(m.point(lambda v: v * rgba[3] // 255))
        lay.alpha_composite(patch, (round(x + x0 - 2), round(yc + y0 - 2)))

    def draw(self, canvas):
        """The background (band mode: the bands; shadow mode: a soft shadow under the glyphs, SOFT_SHADOW), then the
        text, composited onto the canvas (RGBA)."""
        if self.bg == "band":
            canvas = self.band_layer(canvas)
        else:
            off, blur, alpha = SOFT_SHADOW
            sh = Image.new("L", canvas.size, 0)
            d = ImageDraw.Draw(sh)
            o = max(1, round(off * self.u))
            for x, y, t, f, c, bold in self.runs:
                a, sw = round(alpha * max(c[3], 160) / 255), max(1, round(f.size / 16))
                d.text((x + o, y + o), "x" if t == TIMES else t, font=f, fill=a, anchor="lm", stroke_width=sw,
                       stroke_fill=a)
            sh = sh.filter(ImageFilter.GaussianBlur(max(0.5, blur * self.u)))
            dark = Image.new("RGBA", canvas.size, (0, 0, 0, 255))
            dark.putalpha(sh)
            canvas = Image.alpha_composite(canvas, dark)
        lay = Image.new("RGBA", canvas.size, (0, 0, 0, 0))
        d = ImageDraw.Draw(lay)
        for x, y, t, f, c, bold in self.runs:
            if t == TIMES:
                self.cross(lay, x, y, f, c, bold)
                continue
            sw = max(1, round(f.size / 34)) if bold else 0
            d.text((x, y), t, font=f, fill=c, anchor="lm", stroke_width=sw, stroke_fill=c)
        return Image.alpha_composite(canvas, lay)

    def band_layer(self, canvas):
        """The bands: each darkens what lies under it by BAND_FILL's opacity over the dark floor, and more where the
        scene is bright (the white table and walls), so that nothing under a band is brighter than BAND_MAX_GREY.
        The band follows the picture under it pixel by pixel (no flicker of its own)."""
        mask = Image.new("L", canvas.size, 0)
        d = ImageDraw.Draw(mask)
        for b in self.bands:
            d.rounded_rectangle([round(v) for v in b], radius=self.px(8), fill=255)
        rgb = np.asarray(canvas.convert("RGB")).astype(np.float32)
        lum = 0.2126 * rgb[..., 0] + 0.7152 * rgb[..., 1] + 0.0722 * rgb[..., 2]
        a0 = BAND_FILL[3] / 255
        need = np.clip(1 - BAND_MAX_GREY / np.maximum(lum, 1.0), 0.0, 1.0)     # opacity that brings lum down to the cap
        alpha = np.maximum(a0, need) * (np.asarray(mask, np.float32) / 255)
        fill = np.array(BAND_FILL[:3], np.float32)
        out = rgb * (1 - alpha[..., None]) + fill * alpha[..., None]
        return Image.fromarray(out.round().astype(np.uint8)).convert("RGBA")

    def top(self, d, line1, line2):
        f1, f2 = self.f_1, self.f_2
        y1 = self.edge + self.px(2) + f1.size * 0.65
        parts = []
        for i, (t, c) in enumerate(line1):
            if i:
                parts.append((SEP, COL["white"] + (170,)))
            parts.append((t, COL[c] + (255,)))
        self.line(d, self.m, y1, parts, f1, bold=True)
        if line2:
            y2 = y1 + f1.size * 0.65 + self.px(14) + f2.size * 0.65
            self.line(d, self.m, y2, [(line2[0], COL[line2[1]] + (255,))], f2)

    def steps(self, d, current, colour):
        parts = []
        for i, s in enumerate(STEPS):
            if i:
                parts.append((SEP, COL["white"] + (STEP_DIM,)))
            parts.append((s, COL[colour] + (255,), True) if s == current else (s, COL["white"] + (STEP_DIM,)))
        self.line(d, self.m, self.H - self.edge - self.px(2) - self.f_step.size * 0.65, parts, self.f_step)

    def footer(self, d, text):
        self.line(d, self.W - self.m, self.H - self.edge - self.px(2) - self.f_foot.size * 0.65,
                  [(text, COL["white"] + (FOOT_ALPHA,))], self.f_foot, right=True)


def compose_hud(hud, size, main, inset, it, footer):
    """One output frame: the main view over the whole frame, the inset (if any) at the top right with a thin light
    border, and the overlay lines."""
    W, H = size
    canvas = Image.fromarray(main).convert("RGBA")
    hud.runs, hud.bands = [], []
    if inset is not None:
        cw, ch = inset.shape[1], inset.shape[0]
        x, y = W - hud.m - cw, hud.m
        canvas.paste(Image.fromarray(inset), (x, y))
        lay = Image.new("RGBA", size, (0, 0, 0, 0))
        b = max(1, hud.px(1))
        ImageDraw.Draw(lay).rectangle([x - b, y - b, x + cw + b - 1, y + ch + b - 1], outline=(255, 255, 255, 128),
                                      width=b)
        canvas = Image.alpha_composite(canvas, lay)
    if it.get("rings"):
        lay = Image.new("RGBA", size, (0, 0, 0, 0))
        d = ImageDraw.Draw(lay)
        w, e = max(1, hud.px(it.get("ring_px", RING_PX))), max(1, hud.px(RING_EDGE_PX))
        for pts, rgb, a in it["rings"]:
            pts = [(round(x, 1), round(y, 1)) for x, y in pts]
            d.line(pts, fill=(0, 0, 0, round(150 * a)), width=w + 2 * e, joint="curve")
            d.line(pts, fill=rgb + (round(255 * a),), width=w, joint="curve")
        canvas = Image.alpha_composite(canvas, lay)
    d = ImageDraw.Draw(Image.new("RGBA", (1, 1)))           # text measuring only
    hud.top(d, it["line1"], it.get("line2"))
    if SHOW_STEPS and it.get("step"):
        hud.steps(d, *it["step"])
    hud.footer(d, footer)
    return hud.draw(canvas).convert("RGB")


def failure_hud(name, sides, caps, times):
    """The overlay of a failure clip (D55: the full-system run) as a function of (simulated time, end reached,
    speed; None during the opening hold). The state line follows the record: RUNNING, FAILURE at the injected failure
    (caps[0]; a fault set up before the job: from the start), RESPONSE at each response (spec "responses": the faulted
    tube's memory records, else caps[1]), then RECOVERED once the tube is seated (seated_at) or MADE SAFE at the stop
    (the first record after the responses whose guard decision is not to continue). Once the run has ended the result
    joins the state line (the scored placement error). at.stages: the named times; at.schedule: (time, label, source)
    of every change of the state line."""
    spec, on = CLIPS[name], sides[1]
    tape, row = on["tape"], on["row"]
    tube = row.get("tube")
    t_fail, t_resp = caps[0]["t"], caps[1]["t"]
    fail_src = "fault: the slip opens (slip log)" if on.get("slip_log") else "fault: the faulted transfer starts"
    if spec.get("fail_at") == "start":     # the failure is there before the clip starts (a tube already missing)
        t_fail, fail_src = times[0], "fault set up before the job"
    elif spec.get("fail_at") == "moved":   # T026: the rack moved during the job (the case record's moved_at_s)
        t_fail, fail_src = row["moved_at_s"], f"fault: the rack is moved at {row['moved_at_s']:.3f} s (record)"
    state = spec.get("state", "RECOVERED")
    safe = state == "MADE SAFE"
    ml = rack_ml(tube_slot(row["tube"])[0])
    sched = [] if spec.get("fail_at") == "start" else [(times[0], "RUNNING", "clip start")]
    sched.append((t_fail, f"FAILURE · {spec['failure_short']}", fail_src))
    if spec.get("responses"):
        for cp, text in spec["responses"]:
            tr = event_time(on, ("mem", cp), t_fail)
            sched.append((tr, f"RESPONSE · {text}", f"memory {cp} at {tr:.3f} s"))
    elif not safe:
        sched.append((t_resp, f"RESPONSE · {spec['response_act']}",
                      f"response at {t_resp:.3f} s ({spec.get('on_at', 'acted')})"))
    t_resp = next((x[0] for x in sched if x[1].startswith("RESPONSE")), t_resp)
    if spec.get("done_at"):           # T026: the end state at a recorded event (e.g. the operator notified)
        t_done = event_time(on, spec["done_at"], t_resp)
        sched.append((t_done, f"{state} · {spec['response_short']}", f"memory {spec['done_at'][1]} at {t_done:.3f} s"))
    elif safe:
        last = sched[-1][0] if spec.get("responses") else t_resp
        r = next((r for r in on["memory"] if r.get("tube") == tube and r["t"] > last + 1e-9
                  and (r.get("guard") or {}).get("decision", "continue") != "continue"), None) \
            if spec.get("responses") else None
        t_done = r["t"] if r else t_resp
        src = f"memory {r['checkpoint']} ({r['guard']['state']}, {r['guard']['decision']}) at {t_done:.3f} s" if r \
            else f"response at {t_resp:.3f} s"
        sched.append((t_done, f"{state} · {spec['response_short']}", src))
    else:
        t_done = seated_at(spec, on, t_resp, times)
        sched.append((t_done, f"{state} · {spec['response_short']}", f"tube seated: release check passed, retract at "
                      f"{t_done:.3f} s"))
    last_speed = [speed_label(SPEED_BASE)]

    # the step word per tape sample; a settle (the robot standing still) keeps the step it follows, so a settle at
    # the look pose stays "look" and one after a release stays "place"
    tape_step = []
    for ph in tape.phase:
        tape_step.append(tape_step[-1] if ph == "settle" and tape_step else STEP_OF_PHASE.get(ph, "look"))

    def status(t):
        i = min(max(bisect.bisect_right(tape.t, t) - 1, 0), len(tape.t) - 1)
        step = tape_step[i]
        label = sched[0][1]
        for ts, lab, _ in sched:
            if t >= ts - 1e-9:
                label = lab
        colour = STATE_COLOUR[label.split(" · ")[0]]
        return label, colour, (step, colour if label.startswith(("FAILURE", "RESPONSE", "MADE SAFE")) else "white")

    # the step line per output frame, without flashes: a step (or its colour) that would show for STEP_MIN_FRAMES
    # frames or fewer keeps the previous one (a phase can last a single output frame at 4x)
    steps = [status(t)[2] for t in times]
    k = 1
    while k < len(steps):
        n = 1
        while k + n < len(steps) and steps[k + n] == steps[k]:
            n += 1
        if steps[k] != steps[k - 1] and n <= STEP_MIN_FRAMES and k + n < len(steps):
            steps[k:k + n] = [steps[k - 1]] * n
        k += n

    def at(t, ended, v):
        if v:
            last_speed[0] = speed_label(v)
        label, colour, _ = status(t)
        step = steps[min(bisect.bisect_left(times, t), len(steps) - 1)]
        if ended:
            if row["class"] == "completed" and not row["outcome"].startswith("skipped"):
                label += f" · {row['seat_xy_err_mm']:.2f} mm from the slot centre"
            elif row["class"] == "completed":
                label += " · next tube placed"
            elif row["class"] == "safe_stop":
                label += " · stopped"
            elif row["class"] == "returned_reported":      # version 2: Destination Not Empty
                label += " · next tube placed" if (row.get("follow_up") or {}).get("ok") else ""
            else:
                label, colour = f"{row['class'].replace('_', ' ')} · {row['outcome']}", "red"
        line1 = [(spec["title"], "white"), (f"{ml} mL", "white")]
        if v is not None:                  # None: the opening hold (nothing moves, no speed)
            line1.append((last_speed[0], "amber" if 0 < v < 1 else "white"))
        return {"t": t, "line1": line1, "line2": (label, colour), "step": step}
    trip = next((x["t"] for x in tape.trips if x["gate"] == "grip" and x["t"] >= t_fail - 1e-9), None)
    at.stages = {"fail": None if spec.get("fail_at") == "start" else t_fail, "resp": t_resp, "done": t_done,
                 "check": trip}
    at.schedule = sched
    return at


def seated_at(spec, side, t_resp, times):
    """When a recovered clip's outcome is reached (owner): the tube is seated once the release check has passed on
    it (memory log) and the fingers have opened, i.e. the robot's next step after that release is the retract (tape).
    The tube is the faulted one (its last release); for the missing clip it is the next tube (its first release), as
    skipping the empty slot is the response. If that falls after the clip's end, RECOVERED shows at the response."""
    mem, tube, tape = side["memory"], side["row"].get("tube"), side["tape"]

    def released(r):
        return r["checkpoint"] == "release" and (r.get("guard") or {}).get("decision", "continue") == "continue"
    if spec["kind"] == "missing":
        nxt = next((r.get("tube") for r in mem if r["checkpoint"] == "pre_pick" and r["t"] >= t_resp - 1e-9
                    and r.get("tube") not in (None, tube)), None)
        t = min((r["t"] for r in mem if r.get("tube") == nxt and released(r)), default=None)
    else:
        t = max((r["t"] for r in mem if r.get("tube") == tube and released(r)), default=None)
    if t is not None:
        t = next((x for x, ph in zip(tape.t, tape.phase) if x >= t and ph == "retract"), t)
    return t if t is not None and t <= times[-1] else t_resp


def hero_hud(spec, sides):
    """The overlay of the hero clip: per job the size, the job size and the speed, then the placed count and the
    last placement error (no step line: at 2x it changes too fast to read). While a job's last frame is held
    (held=True), the job's summary: placed count and its worst placement error, from the recorded run (cases.jsonl),
    checked against the replay to the shown precision. at.summaries: each job's summary and its source."""
    jobs, summaries = [], []
    for side in sides:
        placed = [(b, t.get("seat_xy_err_mm") or 0.0) for (_, _, b), t in zip(transfer_times(side),
                                                                              side["row"]["transfers"])]
        rec = [t["seat_xy_err_mm"] for t in side["record"]["transfers"] if t.get("seat_xy_err_mm") is not None]
        rep_ = [t["seat_xy_err_mm"] for t in side["row"]["transfers"] if t.get("seat_xy_err_mm") is not None]
        worst = max(rec)
        n_placed = sum(1 for t in side["record"]["transfers"] if t.get("seated"))
        n_all = len(side['record']['transfers'])
        # owner (T040 step 3 wording): an ordinal count, so the line does not read as a success rate
        text = (f"All {n_all} placed" if n_placed == n_all else f"{n_placed} of {n_all} placed") + \
            f" · worst {worst:.2f} mm"
        same = f"{worst:.2f}" == f"{max(rep_):.2f}" and n_placed == sum(1 for t in side["row"]["transfers"]
                                                                          if t.get("seated"))
        if not same:
            raise ValueError(f"job summary: the record ({text}) and the replay differ at the shown precision")
        summaries.append({"text": text, "source": f"{side['settings']['run']}/cases.jsonl, {side['kind']} "
                          f"{side['index']}: transfers[].seated and max transfers[].seat_xy_err_mm "
                          f"(the replay equal to the shown precision)"})
        jobs.append({"ml": rack_ml(side["row"]["picks"][0][0]), "placed": placed, "summary": text})
    speed = spec.get("speed", CLEAN_SPEED)

    def at(si, t, held=False):
        job = jobs[si]
        n, done = len(job["placed"]), [p for p in job["placed"] if p[0] <= t + 1e-9]
        line2 = (f"Tube {len(done)} of {n} placed · {done[-1][1]:.2f} mm from the slot centre" if done
                 else f"{n} tubes to place")
        if held:
            line2 = job["summary"]
        return {"t": t,
                "line1": [(f"{job['ml']} mL job", "white"), (f"{n} tubes", "white"), (speed_label(speed), "white")],
                "line2": (line2, "white"), "step": None}
    at.summaries = summaries
    return at


# --- rendering ------------------------------------------------------------------------------------------------
class Panels:
    def __init__(self, model, w, h):
        self.m = model
        self.r = mujoco.Renderer(model, height=h, width=w)
        self.d = mujoco.MjData(model)
        self.ov = model.camera(CAMERA).id
        self.cam = mujoco.MjvCamera()
        self.cam.type = mujoco.mjtCamera.mjCAMERA_FREE

    def render(self, body_pos, qpos, focus, distance=None, az=None, el=None, fovy=None, body_quat=None):
        m, d = self.m, self.d
        m.body_pos[:] = body_pos
        if body_quat is not None:
            m.body_quat[:] = body_quat
        d.qpos[:] = qpos
        mujoco.mj_forward(m, d)
        self.r.update_scene(d, camera=self.ov)
        ov = self.r.render().copy()
        self.cam.lookat[:] = focus
        self.cam.distance = VIEW["distance_m"] if distance is None else distance
        self.cam.azimuth = math.degrees(math.atan2(-focus[1], -focus[0])) + VIEW["az_offset_deg"] if az is None else az
        self.cam.elevation = VIEW["elevation_deg"] if el is None else el
        fov0 = m.vis.global_.fovy                  # the free camera's field of view is the model's
        if fovy is not None:
            m.vis.global_.fovy = fovy
        try:
            self.r.update_scene(d, camera=self.cam)
        finally:
            m.vis.global_.fovy = fov0
        return self.r.render().copy(), ov

    def close(self):
        self.r.close()


def render_clip(cell, name, sides, params, case_row, folder, size, quick, off_mode, renderer="blender"):
    """Frames of one clip into `folder`. Returns the timing, captions and per-side info for the manifest. With
    renderer "blender" the four views (close-up and overview per side) are rendered in Blender from the replayed
    poses first (D49); with "mujoco", by MuJoCo's offscreen renderer (previews)."""
    times, segs, slow, speed = speed_plan(sides, params, CLIPS[name].get("pace"))
    detailed = [captions(s, params, off_mode) for s in sides]     # from the memory log: sidecar and replay files
    ft = fault_text(sides[0]["kind"], params, case_row)
    for c in detailed:
        if not sides[0]["kind"].startswith("slip"):
            c.insert(0, {"t": round(times[0], 3), "text": ft, "style": "fault"})
    caps = failure_captions(name, sides, still_times(sides, times), detailed)  # on screen: plain words (D55)
    spec = CLIPS[name]
    foci = [(shot_path(spec, s, cell.model) if spec.get("shots") and i == 1 else focus_path(s, cell.model))
            for i, s in enumerate(sides)]                          # shots: the shown (full-system) run only
    n_hold = round(spec.get("hold_end_s", HOLD_END_S) * FPS)    # made-safe clips hold the stopped state longer
    n_lead = lead_frames(spec)                                  # T020b: an opening hold on the first frame
    frame_times = [times[0]] * n_lead + times + [times[-1]] * n_hold
    on = sides[1]                                               # D55: only the full-system run is shown
    end_frame = n_lead + bisect.bisect_left(times, on["tape"].t[-1])
    k_slow = n_lead + (bisect.bisect_left(times, slow[0][0]) if slow else len(times) // 2)
    if quick:
        k0 = max(0, k_slow - round(QUICK_VIDEO_S[0] * FPS))
        frames = range(k0, min(len(frame_times), k_slow + round(QUICK_VIDEO_S[1] * FPS)))
    else:
        frames = range(len(frame_times))
    if PICK:                          # development (--pick): only these output frames
        frames = [k for k in PICK if k < len(frame_times)]
    hud, panels_at = Hud(size), failure_hud(name, sides, caps, times)
    rings_at = clip_marks(spec, on, cell.model, lambda t: n_lead + bisect.bisect_left(times, t - 1e-9),
                          panels_at.stages)
    folder.mkdir(parents=True, exist_ok=True)
    # the replayed state each output frame shows (the full-system run)
    idx = [min(max(bisect.bisect_right(on["tape"].t, frame_times[k]) - 1, 0), len(on["tape"].t) - 1) for k in frames]
    foc = foci[1]
    inset = (round(size[0] * INSET), round(size[1] * INSET))
    view_size = {FAILURE_MAIN: tuple(size), FAILURE_INSET: inset}
    shown = (FAILURE_MAIN, FAILURE_INSET) if spec.get("inset", True) else (FAILURE_MAIN,)   # T026: no inset
    timings = []
    moving = len(on["tape"].poses) > 1          # T026: a rack moved during the job

    def bodies(j):                              # the bodies' fixed poses at tape sample j (with the qpos taped then)
        return on["tape"].pose_at(on["tape"].t[j]) if moving else on["tape"].body_pos
    if renderer == "blender":
        first, where = unique_runs(idx)
        states = [(bodies(idx[k]), on["tape"].qpos[idx[k]], foc[0][idx[k]], foc[2][idx[k]])
                  + tuple(f[idx[k]] for f in foc[4:]) for k in first]
        # T031: a missing tube is taken out of the cell before the job. The simulation keeps every tube body and parks
        # the removed one on the table's far corner (t008_study, -0.70, 0.70), where nothing touches it; it is not drawn.
        hide = [removed_tube(case_row)] if sides[0]["kind"] == "missing" else []
        streams = [{"name": f"{name}_{v}", "states": states, "view": v, "size": view_size[v], "hide": hide}
                   for v in shown]
        views, timings = blender_views(cell, folder.parent, streams, BLENDER_SAMPLES, BLENDER_PROCS)
        panels = None
    else:
        panels = Panels(cell.model, size[0], size[1])
    poster_k = None
    if slow:
        a, b = slow[0]
        poster_k = n_lead + bisect.bisect_left(times, (a + b) / 2)
    still_t = still_times(sides, times)
    still_k = {lab: (len(frame_times) - 1 if t is None else n_lead + min(bisect.bisect_left(times, t), len(times) - 1))
               for lab, t in still_t.items()}
    stills = {}
    n = 0
    try:
        for n_k, k in enumerate(frames):
            t = frame_times[k]
            j = idx[n_k]
            if panels is None:
                img_v = {v: load_rgb(views[f"{name}_{v}"][where[n_k]]) for v in shown}
            else:
                bp, bq = bodies(j) if moving else (on["tape"].body_pos, None)
                cu, ov = panels.render(bp, on["tape"].qpos[j], foc[0][j], foc[2][j],
                                       *(f[j] for f in foc[4:]), body_quat=bq)
                img_v = {"closeup": cu, "overview": ov}
                img_v[FAILURE_INSET] = np.asarray(Image.fromarray(img_v[FAILURE_INSET]).resize(inset, Image.LANCZOS))
                if FAILURE_INSET not in shown:
                    del img_v[FAILURE_INSET]
            v = None if k < n_lead else speed(t) if k < n_lead + len(times) else 0
            if v and k > n_lead and frame_times[k] == frame_times[k - 1]:
                v = -1                       # T026: a held frame within the clip (pace "holds")
            it = panels_at(t, k >= end_frame, v)
            cam = free_cam(foc[0][j], foc[2][j], *(f[j] for f in foc[4:6]))
            it["ring_px"] = spec.get("ring_px", RING_PX)      # T027: thicker in the full view
            it["rings"] = rings_at(k, on["tape"].qpos[j], cam, img_v[FAILURE_MAIN].shape[1::-1],
                                   foc[6][j] if len(foc) > 6 else None)
            img = compose_hud(hud, size, img_v[FAILURE_MAIN], img_v.get(FAILURE_INSET), it,
                              FOOTER if panels is None else PREVIEW_FOOTER)
            img.save(folder / f"f{n:05d}.jpg", quality=JPEG_QUALITY)
            if k == poster_k:
                img.save(folder.parent / f"{name}_poster.jpg", quality=JPEG_QUALITY)
            for lab, ks in still_k.items():
                if k == ks:
                    path = folder.parent / f"{name}_still_{lab}.jpg"
                    img.save(path, quality=JPEG_QUALITY)
                    stills[lab] = {"file": path.name, "frame": n, "sim_t": round(t, 3), "sha256": sha(path),
                                   "in_slow_motion": any(a <= t <= b for a, b in slow)}
            n += 1
    finally:
        if panels is not None:
            panels.close()
        cell.model.body_pos[:] = cell.nominal_body_pos
        cell.model.body_quat[:] = on["tape"].poses[0][2]
    if poster_k is None or poster_k not in frames:
        shutil.copy(sorted(folder.glob("f*.jpg"))[n // 2], folder.parent / f"{name}_poster.jpg")
    return {"frames": n, "frames_full": len(frame_times), "segments": segs, "slow_windows":
            [[round(a, 3), round(b, 3)] for a, b in slow], "captions": caps, "captions_detailed": detailed,
            "focus_windows": [f[1] for f in foci], "slip_aim_windows": [f[3] for f in foci],
            "sim_s": round(times[-1] - times[0], 2), "stills": stills, "blender_timing": timings}


def lead_frames(spec):
    return round(spec.get("lead_hold_s", 0.0) * FPS)


def still_times(sides, times):
    """Simulated times of the three stills: the fault's start (the slip opening, or the start of the faulted
    transfer), the key moment on the side without the supervisor (KEY_EVENT for its fault, else its first trip or
    check that would have stopped a step, plus STILL_AFTER_S), and the final hold (None: the last frame)."""
    off = sides[0]
    tube = off["row"].get("tube")
    sl = next((s["slip_log"] for s in sides if (s["slip_log"] or {}).get("opened_at") is not None), None)
    starts = [r["t"] for r in off["memory"] if r["checkpoint"] == "pre_pick" and r.get("tube") == tube]
    fault = sl["opened_at"] if sl else (starts[0] if starts else times[0])
    if off["kind"] == "moved":        # T026: when the rack was moved (the case record)
        fault = off["row"]["moved_at_s"]
    t_follow = follow_up_start(off) or float("inf")
    want = KEY_EVENT.get(off["kind"])
    events = [(x["t"], "trip", x["gate"]) for x in off["tape"].trips if x["t"] <= t_follow]
    events += [(r["t"], "stop", r["checkpoint"]) for r in off["memory"] if r.get("tube") == tube and r["t"] <= t_follow
               and (r.get("guard") or {}).get("decision", "continue") != "continue"]
    mem = [(r["t"], "mem", r["checkpoint"]) for r in off["memory"] if r.get("tube") == tube and r["t"] <= t_follow]
    chosen = (sorted(e[0] for e in events + mem if (e[1], e[2]) == want) or sorted(e[0] for e in events)
              or [fault])
    key = chosen[0] + STILL_AFTER_S
    if off["kind"] in KEY_PHASE:      # a later phase, e.g. the lift with empty fingers
        phase, after = KEY_PHASE[off["kind"]]
        tt = off["tape"].t
        k = next((i for i in range(bisect.bisect_left(tt, chosen[0]), len(tt)) if off["tape"].phase[i] == phase), None)
        if k is not None:
            key = tt[k] + after
    return {"fault": fault, "key": key, "end": None}


def encode(folder, out, quality, bitrate, keep=False):
    r = subprocess.run([BLENDER, "-b", "--factory-startup", "--python", str(ROOT / "tools" / "encode_video.py"), "--",
                        str(folder), str(out), str(FPS), quality] + ([str(bitrate)] if bitrate else []),
                       capture_output=True, text=True)
    if not out.exists():
        raise RuntimeError("encoding failed: " + (r.stdout + r.stderr)[-800:])
    if not keep:
        shutil.rmtree(folder)


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def side_summary(s):
    r, clean = s["row"], s["kind"] == "clean"
    ts = r.get("transfers", [])
    return {"study": s["settings"]["study"], "run": s["settings"]["run"], "seed_base": s["settings"]["seed_base"],
            "supervised": s["settings"]["supervised"], "kind": s["kind"], "index": s["index"],
            "switches": s["settings"]["switches"], "setup_check": s["settings"]["setup_check"],
            "replay_check": s["check"], "replay_wall_s": s["wall_s"],
            "key_numbers": ({"transfers": len(ts), "classes": [t.get("class") for t in ts],
                             "cycle_s": [t.get("cycle_s") for t in ts]} if clean
                            else {k: r.get(k) for k in KEY_NUMBERS}),
            "outcome_text": None if clean or not r else outcome_text(s),
            "sim_end_s": round(s["tape"].t[-1], 3) if s["tape"] and s["tape"].t else None,
            "snapshots": len(s["tape"].t) if s["tape"] else 0}


def write_sidecar(out, name, info, labels):
    """<clip>.json next to the video: what the clip shows, for the article's Reproducibility section (study, run,
    case or clean job, seed base per side or segment), since none of it is on screen."""
    sides = [{"label": lab, "study": x["study"], "run": x["run"], "kind": x["kind"],
              ("clean_job" if x["kind"] == "clean" else "case"): x["index"], "seed_base": x["seed_base"],
              "supervised": x["supervised"], "replay_check": x["replay_check"]["status"],
              "setup_check": x["setup_check"]["status"], "outcome": x["key_numbers"]}
             for lab, x in zip(labels, info["sides"])]
    (out / f"{name}.json").write_text(json.dumps({
        "clip": name, "file": info.get("file"), "sha256": info.get("sha256"), "bytes": info.get("bytes"),
        "evidence": "rendered media from replayed simulation runs (D49)" + ("" if info.get("usable")
                                                                          else "; development render, not usable"),
        "renderer": info.get("renderer"), "what": info["why"], "sides": sides}, indent=1, default=float))


def clip_sides(name):
    """(study, kind, index) of every replay a clip needs, in order."""
    spec = CLIPS[name]
    if spec["kind"] == "clean":
        return [(study, "clean", job) for study, job, _ in spec["segments"]]
    return [(study, spec["kind"], spec["index"]) for study in spec["studies"]]


def replay_sides(cell, name):
    sides = []
    for study, kind, index in clip_sides(name):
        cached = (study, kind, index) in REPLAYS
        s = replay(cell, study, kind, index)
        sides.append(s)
        c = s["check"]
        nums = ({k: s["row"].get(k) for k in KEY_NUMBERS} if kind != "clean" else
                {"transfers": len(s["row"].get("transfers", [])),
                 "completed": sum(t["class"] == "completed" for t in s["row"].get("transfers", []))})
        print(f"  replay {study} {kind} {index}: {c['status']}, setup {s['settings']['setup_check']['status']} "
              f"({'cached' if cached else str(s['wall_s']) + ' s'}) {nums}"
              + (f" diffs {json.dumps(c.get('diffs'), default=float)[:600]}" if c.get("diffs") else "")
              + (f" {c.get('error')}" if c.get("error") else ""), flush=True)
    return sides


def unmatched(sides):
    return [f"{s['settings']['study']} {s['kind']} {s['index']} (record {s['check']['status']}, setup "
            f"{s['settings']['setup_check']['status']})" for s in sides
            if s["check"]["status"] != "matched" or s["settings"]["setup_check"]["status"] != "matched"]


def run_clip(cell, name, out, size, quick, off_mode, quality, bitrate, keep=False, renderer="blender"):
    spec = CLIPS[name]
    kind, index = spec["kind"], spec["index"]
    info = {"clip": name, "kind": kind, "index": index, "why": spec["why"], "quick": quick, "size": list(size),
            "fps": FPS}
    started = time.perf_counter()
    sides = replay_sides(cell, name)
    info["sides"] = [side_summary(s) for s in sides]
    bad = unmatched(sides)
    if bad:
        info.update({"ok": False, "usable": False, "error": f"replay not matched to a record: {', '.join(bad)}; "
                                                             "not rendered"})
        return info
    params = sides[0]["row"]["params"]
    if sides[0]["row"].get("source") != sides[1]["row"].get("source") or params != sides[1]["row"]["params"]:
        info.update({"ok": False, "usable": False, "error": "the two sides are not the same case"})
        return info
    folder = out / f"_frames_{name}"
    r = render_clip(cell, name, sides, params, sides[0]["row"], folder, size, quick, off_mode, renderer)
    mp4 = out / f"{name}.mp4"
    encode(folder, mp4, quality, bitrate, keep)
    poster = out / f"{name}_poster.jpg"
    why_not = (["quick render"] if quick else []) + (["MuJoCo preview (D49)"] if renderer != "blender" else [])
    info.update({"ok": True, "usable": not why_not, "not_usable_because": why_not,
                 "frames": r["frames"], "frames_full_clip": r["frames_full"],
                 "video_s": round(r["frames"] / FPS, 1), "sim_s": r["sim_s"],
                 "speeds": {"fast": SPEED_FAST, "base": SPEED_BASE, "slow": SPEED_SLOW},
                 "speed_segments": r["segments"], "slow_windows": r["slow_windows"],
                 "focus_windows": r["focus_windows"], "off_captions": off_mode, "stills": r["stills"],
                 "close_up_aim": ("slot and gripper; during the slip: tube position, rendering only "
                                  f"(simulator state, zoomed out to {SLIP_AIM_DIST_M} m), to the end of the clip "
                                  "if the tube fell" if kind.startswith("slip")
                                  else "slot and gripper"),
                 "slip_aim_windows": r["slip_aim_windows"],
                 "file": mp4.name, "bytes": mp4.stat().st_size, "sha256": sha(mp4),
                 "poster": poster.name, "poster_sha256": sha(poster), "quality": quality, "bitrate_kbps": bitrate,
                 "over_d24_clip_limit": mp4.stat().st_size > CLIP_LIMIT_MB * 1e6, "renderer": renderer,
                 "blender_timing": r["blender_timing"]})
    (out / f"{name}_replay.json").write_text(json.dumps(
        {"clip": name, "captions": r["captions"], "captions_detailed": r["captions_detailed"], "sides": info["sides"],
         "memory": [s["memory"] for s in sides], "trips": [s["tape"].trips for s in sides],
         "slip_log": [s["slip_log"] for s in sides]}, indent=1, default=float))
    write_sidecar(out, name, info, ["checks off: replayed and checked, not shown (D55)", "full system: shown"])
    info["wall_s"] = round(time.perf_counter() - started, 1)
    return info


# --- Blender export (D49) -------------------------------------------------------------------------------------
def look_mat(pos, target):
    """Camera rotation (columns: right, up, backwards; MuJoCo's and Blender's camera frame) looking at target."""
    z = np.asarray(pos, float) - np.asarray(target, float)
    z /= np.linalg.norm(z)
    x = np.cross((0.0, 0.0, 1.0), z)
    x /= np.linalg.norm(x)
    return np.column_stack([x, np.cross(z, x), z])


def free_cam(focus, distance, az=None, el=None):
    """Pose of the close-up's free camera (mujoco.MjvCamera with VIEW's azimuth and elevation, or a shot's own, in
    degrees, MuJoCo's convention), as MuJoCo sets it."""
    az = math.radians(math.degrees(math.atan2(-focus[1], -focus[0])) + VIEW["az_offset_deg"] if az is None else az)
    el = math.radians(VIEW["elevation_deg"] if el is None else el)
    fwd = np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)])
    up = np.array([-math.sin(el) * math.cos(az), -math.sin(el) * math.sin(az), math.cos(el)])
    return np.asarray(focus) - distance * fwd, np.column_stack([np.cross(fwd, up), up, -fwd])


def export_scene(cell, folder):
    """scene.json and meshes.npz for t014_blender_scene.py: the robot's visual geoms (compiled Menagerie meshes),
    the tubes', racks' and table's dimensions, the bodies to pose, and the cameras."""
    m = cell.model
    folder.mkdir(parents=True, exist_ok=True)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    geoms, meshes, bodies = [], {}, set()
    for g in range(m.ngeom):
        if m.geom_group[g] != 2:
            continue
        b, mid = int(m.geom_bodyid[g]), int(m.geom_dataid[g])
        mat = m.mat(m.geom_matid[g]).name if m.geom_matid[g] >= 0 else None
        geoms.append({"id": g, "body": b, "role": "robot", "type": int(m.geom_type[g]),
                      "size": m.geom_size[g].tolist(), "pos": m.geom_pos[g].tolist(), "quat": m.geom_quat[g].tolist(),
                      "rgba": (m.mat_rgba[m.geom_matid[g]] if mat else m.geom_rgba[g]).round(3).tolist(),
                      "material": mat, "mesh": mid if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH else None})
        bodies.add(b)
        if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH and mid not in meshes:
            va, vn = m.mesh_vertadr[mid], m.mesh_vertnum[mid]
            fa, fn = m.mesh_faceadr[mid], m.mesh_facenum[mid]
            meshes[f"v{mid}"], meshes[f"f{mid}"] = m.mesh_vert[va:va + vn].copy(), m.mesh_face[fa:fa + fn].copy()
    tubes = []
    for name, b in cell.tube_body.items():
        rack, _ = tube_slot(name)
        t = cfg.RACKS[rack][0].tube
        liq = [g for g in range(m.ngeom) if m.geom_bodyid[g] == b and m.geom_group[g] == 1]
        tubes.append({"name": name, "body": int(b), "size": t.name, "od": t.od, "tip_h": t.tip_h, "tip_r": t.tip_r,
                      "body_h": t.body_h, "cap_od": t.cap_od, "cap_h": t.cap_h,
                      "liquid_r": float(m.geom_size[liq[0]][0]) if liq else 0.0,
                      "liquid_h": float(2 * m.geom_size[liq[0]][1]) if liq else 0.0})
        bodies.add(int(b))
    racks = []
    for name, (rt, _, _) in cfg.RACKS.items():
        b = m.body(name).id
        w, dd = rt.size_xy
        racks.append({"name": name, "body": int(b), "nx": rt.nx, "ny": rt.ny, "pitch": rt.pitch, "hole": rt.hole,
                      "grid_z": rt.grid_z, "grid_t": rt.grid_t, "base_t": rt.base_t, "bar": rt.bar, "w": w, "d": dd})
        bodies.add(int(b))
    cid = m.camera(CAMERA).id
    hero_mat = look_mat(HERO_CAM["pos"], HERO_CAM["target"])
    cams = {"overview": {"pos": d.cam_xpos[cid].tolist(), "mat": d.cam_xmat[cid].reshape(3, 3).tolist(),
                         "fovy": float(m.cam_fovy[cid])},
            "closeup": {"fovy": float(m.vis.global_.fovy)},
            "hero": {"pos": list(HERO_CAM["pos"]), "mat": hero_mat.tolist(), "fovy": HERO_CAM["fovy"],
                     "dof": {"focus_m": float(np.linalg.norm(np.subtract(HERO_CAM["pos"], HERO_CAM["target"]))),
                             "fstop": HERO_CAM["fstop"]}}}
    scene = {"geoms": geoms, "tubes": tubes, "racks": racks, "body_ids": sorted(bodies), "cameras": cams,
             "table_half": list(cfg.TABLE_HALF), "floor_z": cfg.FLOOR_Z}
    (folder / "scene.json").write_text(json.dumps(scene))
    np.savez_compressed(folder / "meshes.npz", **meshes)
    return scene


def export_poses(cell, scene, states, path):
    """Per output frame (body_pos, qpos, close-up focus, close-up distance[, azimuth, elevation[, field of view]]):
    every exported body's world pose (MuJoCo forward kinematics of the replayed state), the finger joints, and the
    close-up camera's pose and vertical field of view."""
    m = cell.model
    d = mujoco.MjData(m)
    ids = np.array(scene["body_ids"])
    fingers = [m.jnt_qposadr[j] for j in range(m.njnt) if m.joint(j).name.startswith("gripper/")
               and m.jnt_type[j] == mujoco.mjtJoint.mjJNT_HINGE]
    F = len(states)
    pos, quat = np.zeros((F, len(ids), 3), np.float32), np.zeros((F, len(ids), 4), np.float32)
    cpos, cmat = np.zeros((F, 3), np.float32), np.tile(np.eye(3, dtype=np.float32), (F, 1, 1))
    cdist = np.zeros(F, np.float32)
    cfov = np.full(F, float(m.vis.global_.fovy), np.float32)
    fq = np.zeros((F, len(fingers)), np.float32)
    try:
        quat0 = m.body_quat.copy()
        for k, (body_pos, qpos, focus, dist, *ae) in enumerate(states):
            if isinstance(body_pos, tuple):      # T026: (body_pos, body_quat), a rack moved during the job
                m.body_pos[:], m.body_quat[:] = body_pos
            else:
                m.body_pos[:], m.body_quat[:] = body_pos, quat0
            d.qpos[:] = qpos
            mujoco.mj_kinematics(m, d)
            pos[k], quat[k] = d.xpos[ids], d.xquat[ids]
            fq[k] = qpos[fingers]
            if focus is not None:
                cpos[k], cmat[k] = free_cam(focus, dist, *ae[:2])
                cdist[k] = dist
                if len(ae) > 2:
                    cfov[k] = ae[2]
    finally:
        m.body_pos[:] = cell.nominal_body_pos
        m.body_quat[:] = quat0
    np.savez_compressed(path, body_ids=ids, pos=pos, quat=quat, closeup_pos=cpos, closeup_mat=cmat,
                        closeup_dist=cdist, closeup_fovy=cfov, fingers=fq,
                        finger_qpos_adr=np.array(fingers))


def removed_tube(row):
    """T031: the tube a missing-tube case removed before the job (its source slot)."""
    src, slot = row["source"][0], row["source"][1]
    return f"tube_{src}_{slot[0]}_{slot[1]}_"


def blender_views(cell, folder, streams, samples, procs):
    """Render each stream {name, states, view, size} in Blender, split over at most `procs` processes. Returns
    {name: [frame paths]} and the timing of every process."""
    scene_dir = folder / "_scene"
    scene = json.loads((scene_dir / "scene.json").read_text()) if (scene_dir / "scene.json").exists() \
        else export_scene(cell, scene_dir)
    jobs, out = [], {}
    per = procs if len(streams) < procs else max(1, procs // len(streams))   # T020: a small inset stream no
                                                                                # longer holds back the main view
    for st in streams:
        poses = folder / f"_poses_{st['name']}.npz"
        export_poses(cell, scene, st["states"], poses)
        F = len(st["states"])
        cuts = [round(F * i / per) for i in range(per + 1)]
        odir = folder / f"_bl_{st['name']}"
        for a, b in zip(cuts, cuts[1:]):
            if b > a:
                jobs.append((st, poses, odir, a, b))
        out[st["name"]] = [odir / f"f{i:05d}.jpg" for i in range(F)]
    running, timings, logs = [], [], []
    for st, poses, odir, a, b in jobs:
        while sum(r.poll() is None for r in running) >= procs:
            time.sleep(0.5)
        odir.mkdir(parents=True, exist_ok=True)
        log = open(odir / f"log_{a}_{b}.txt", "w")
        logs.append(log)
        running.append(subprocess.Popen(
            [BLENDER, "-b", "--factory-startup", "--python", str(ROOT / "tools" / BLENDER_SCRIPT), "--",
             str(scene_dir), str(poses), str(odir), "--view", st["view"], "--size", "x".join(map(str, st["size"])),
             "--frames", f"{a}:{b}", "--samples", str(samples.get(st["view"], 8) if isinstance(samples, dict)
                                                      else samples)]
            + (["--hide", ",".join(st["hide"])] if st.get("hide") else []), stdout=log, stderr=subprocess.STDOUT))
    for r in running:
        r.wait()
    for log in logs:
        log.close()
    for st, poses, odir, a, b in jobs:
        tf = odir / f"timing_{a}_{b}.json"
        if not tf.exists():
            raise RuntimeError(f"Blender failed for {st['name']} frames {a}:{b}: "
                               + (odir / f"log_{a}_{b}.txt").read_text()[-1500:])
        timings.append({"stream": st["name"], **json.loads(tf.read_text())})
    return out, timings


def unique_runs(keys):
    """Indices of the distinct consecutive keys, and for each position the index of its distinct key: a held frame
    (the same state again) is rendered once."""
    first, where = [], []
    for k, key in enumerate(keys):
        if not first or keys[first[-1]] != key:
            first.append(k)
        where.append(len(first) - 1)
    return first, where


def view_check(cell, states, cam, size, racks, every=3, vert_step=20):
    """How the robot and the racks in use sit in a fixed camera's image over a clip: the robot's closest approach to
    the image edge (pixels; negative: partly outside) and to the camera (metres), and whether every rack in use
    stays wholly in the image. Projects the robot's visual mesh vertices (every vert_step-th) and the racks' corners
    for every `every`-th rendered state (MuJoCo kinematics of the replayed state; rendering check only)."""
    m = cell.model
    d = mujoco.MjData(m)
    W, H = size
    pos = np.asarray(cam["pos"], float)
    R = look_mat(cam["pos"], cam["target"])
    f = (H / 2) / math.tan(math.radians(cam["fovy"]) / 2)
    geoms = [g for g in range(m.ngeom) if m.geom_group[g] == 2 and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH]
    verts = {g: m.mesh_vert[m.mesh_vertadr[m.geom_dataid[g]]:m.mesh_vertadr[m.geom_dataid[g]]
                            + m.mesh_vertnum[m.geom_dataid[g]]][::vert_step] for g in geoms}

    def project(P):
        c = (P - pos) @ R
        depth = -c[:, 2]
        return W / 2 + c[:, 0] / depth * f, H / 2 - c[:, 1] / depth * f, depth
    worst = {"edge_px": float("inf"), "edge_frame": None, "camera_m": float("inf"), "racks_out_frames": 0,
             "rack_edge_px": float("inf")}
    # T020: NumPy's matmul sets spurious floating-point flags here (harmless RuntimeWarnings); silenced, the
    # results are unchanged
    with np.errstate(divide="ignore", over="ignore", invalid="ignore"):
        try:
            for k in range(0, len(states), every):
                body_pos, qpos = states[k][0], states[k][1]
                m.body_pos[:] = body_pos
                d.qpos[:] = qpos
                mujoco.mj_kinematics(m, d)
                P = np.concatenate([d.geom_xpos[g] + verts[g] @ d.geom_xmat[g].reshape(3, 3).T for g in geoms])
                u, v, depth = project(P)
                edge = float(np.min(np.minimum.reduce([u, W - u, v, H - v])))
                if edge < worst["edge_px"]:
                    worst["edge_px"], worst["edge_frame"] = edge, k
                worst["camera_m"] = min(worst["camera_m"], float(np.min(np.linalg.norm(P - pos, axis=1))))
                corners = []
                for name in racks:
                    rt = cfg.RACKS[name][0]
                    w, dd = rt.size_xy
                    c0 = d.xpos[m.body(name).id]
                    corners += [c0 + (sx * w / 2, sy * dd / 2, z) for sx in (-1, 1) for sy in (-1, 1)
                                for z in (0.0, rt.grid_z)]
                u, v, _ = project(np.array(corners))
                redge = float(np.min(np.minimum.reduce([u, W - u, v, H - v])))
                worst["rack_edge_px"] = min(worst["rack_edge_px"], redge)
                worst["racks_out_frames"] += int(redge < 0)
        finally:
            m.body_pos[:] = cell.nominal_body_pos
    return {"robot_closest_to_image_edge_px": round(worst["edge_px"], 1), "at_state": worst["edge_frame"],
            "robot_closest_to_camera_m": round(worst["camera_m"], 3),
            "racks_in_use": list(racks), "racks_closest_to_image_edge_px": round(worst["rack_edge_px"], 1),
            "states_with_a_rack_cut": worst["racks_out_frames"], "states_checked": len(range(0, len(states), every)),
            "image": [W, H]}


def racks_in_use(sides):
    used = set()
    for s in sides:
        for t in s["row"].get("transfers", []):
            used.add(tube_slot(t["tube"])[0])
            if t.get("placed_at"):
                used.add(t["placed_at"][0])
    return sorted(used)


def load_rgb(path):
    return np.asarray(Image.open(path).convert("RGB"))



# --- single-panel clips (clean jobs) ----------------------------------------------------------------------------
def rack_ml(rack):
    return "15" if rack.startswith("r15") else "50"


def transfer_times(side):
    """Per transfer of a clean job: (tube, start, end) in simulated seconds. start: its first check (pre_pick);
    end: its last release, else the next transfer's start, else the end of the tape."""
    mem, out = side["memory"], []
    for k, t in enumerate(side["row"]["transfers"]):
        recs = [r for r in mem if r.get("tube") == t["tube"]]
        start = min((r["t"] for r in recs if r["checkpoint"] == "pre_pick"), default=None)
        rel = [r["t"] for r in recs if r["checkpoint"] == "release"]
        out.append([t["tube"], start, max(rel) if rel else None])
    for k, x in enumerate(out):
        if x[2] is None:
            x[2] = out[k + 1][1] if k + 1 < len(out) and out[k + 1][1] is not None else side["tape"].t[-1]
    return out


def segment_window(side, transfer):
    tape = side["tape"]
    if transfer is None:
        return tape.t[0], tape.t[-1]
    tt = transfer_times(side)
    a = tt[transfer][1] - CLEAN_LEAD_S
    b = tt[transfer + 1][1] - CLEAN_LEAD_S if transfer + 1 < len(tt) else tape.t[-1]
    return a, b


def clean_captions(side):
    """On screen, plain words: at each placement (its release, from the memory log) one line with the scored offset
    (simulator truth, scoring only); a check that did not continue is named too (none in the chosen jobs)."""
    out, row = [], side["row"]
    for r in side["memory"]:
        g = r.get("guard") or {}
        if g and g.get("decision") != "continue":
            state = STATE_TEXT.get(g["state"], g["state"].replace("_", " "))
            out.append({"t": r["t"], "text": state[:1].upper() + state[1:], "style": "acted"})
    for (tube, a, b), t in zip(transfer_times(side), row["transfers"]):
        if t.get("class") == "completed":
            out.append({"t": b, "text": f"Placed {t['seat_xy_err_mm']} mm from the slot centre", "style": "acted"})
        else:
            out.append({"t": b, "text": f"{t.get('class').replace('_', ' ')}: {t.get('outcome')}", "style": "acted"})
    out.sort(key=lambda c: c["t"])
    return out


def segment_label(spec, si, side):
    n = len(spec["segments"])
    return f"{rack_ml(side['row']['picks'][0][0])} mL tubes" + (f", job {si + 1} of {n}" if n > 1 else "")


def pinch_focus(side):
    """Close-up aim for a clean job: the gripper (led by lead_s, drop_m below the pinch), smoothed both ways."""
    tape = side["tape"]
    pinch = np.array(tape.pinch)
    lead = int(round(VIEW["lead_s"] / SNAP_DT))
    ahead = np.minimum(np.arange(len(pinch)) + lead, len(pinch) - 1)
    raw = pinch[ahead].copy()
    raw[:, 2] = np.maximum(LOOK_Z_M, raw[:, 2] - VIEW["drop_m"])
    alpha = 1 - math.exp(-SNAP_DT / FOCUS_TAU_S)
    out = raw.copy()
    for k in range(1, len(out)):
        out[k] = out[k - 1] + alpha * (out[k] - out[k - 1])
    for k in range(len(out) - 2, -1, -1):
        out[k] = out[k + 1] + alpha * (out[k] - out[k + 1])
    return out


class SinglePanels:
    """The main view (overview camera) over the whole frame and, optionally, a close-up inset (free camera)."""

    def __init__(self, model, size, inset):
        self.m, self.d = model, mujoco.MjData(model)
        self.ov_r = mujoco.Renderer(model, height=size[1], width=size[0])
        self.cu_r = (mujoco.Renderer(model, height=round(size[1] * INSET), width=round(size[0] * INSET))
                     if inset else None)
        self.ov = model.camera(CAMERA).id
        self.cam = mujoco.MjvCamera()
        self.cam.type = mujoco.mjtCamera.mjCAMERA_FREE

    def render(self, body_pos, qpos, focus):
        m, d = self.m, self.d
        m.body_pos[:] = body_pos
        d.qpos[:] = qpos
        mujoco.mj_forward(m, d)
        self.ov_r.update_scene(d, camera=self.ov)
        ov = self.ov_r.render().copy()
        if self.cu_r is None:
            return ov, None
        self.cam.lookat[:] = focus
        self.cam.distance = VIEW["distance_m"]
        self.cam.azimuth = math.degrees(math.atan2(-focus[1], -focus[0])) + VIEW["az_offset_deg"]
        self.cam.elevation = VIEW["elevation_deg"]
        self.cu_r.update_scene(d, camera=self.cam)
        return ov, self.cu_r.render().copy()

    def close(self):
        self.ov_r.close()
        if self.cu_r is not None:
            self.cu_r.close()


def run_single(cell, name, out, size, quick, quality, bitrate, keep=False, renderer="blender"):
    spec = CLIPS[name]
    speed = spec.get("speed", CLEAN_SPEED)
    info = {"clip": name, "kind": "clean", "segments": [list(x) for x in spec["segments"]], "why": spec["why"],
            "quick": quick, "size": list(size), "fps": FPS, "speed": speed, "inset": spec.get("inset", True)}
    started = time.perf_counter()
    sides = replay_sides(cell, name)
    info["sides"] = [side_summary(s) for s in sides]
    bad = unmatched(sides)
    if bad:
        info.update({"ok": False, "usable": False, "error": f"replay not matched to a record: {', '.join(bad)}; "
                                                             "not rendered"})
        return info
    # the frame list: (segment, simulated time, held)
    plan, seg_info = [], []
    for si, ((study, job, transfer), side) in enumerate(zip(spec["segments"], sides)):
        a, b = segment_window(side, transfer)
        k0 = len(plan)
        t = a
        while t < b:
            plan.append((si, t, False))
            t += speed / FPS
        plan.append((si, b, False))
        hold = spec.get("job_hold_s") or (HOLD_END_S if si == len(sides) - 1 else SEG_HOLD_S)
        plan += [(si, b, True)] * round(hold * FPS)
        seg_info.append({"study": study, "job": job, "transfer": transfer, "sim_window": [round(a, 3), round(b, 3)],
                         "frames": [k0, len(plan) - 1]})
    if quick:
        s0 = sides[0]
        first = transfer_times(s0)[spec["segments"][0][2] or 0][1] - CLEAN_LEAD_S
        k0 = next(k for k, (si, t, _) in enumerate(plan) if si > 0 or t >= first)
        frames = range(k0, min(len(plan), k0 + round(QUICK_SINGLE_S * FPS)))
    else:
        frames = range(len(plan))
    if PICK:                          # development (--pick): only these output frames
        frames = [k for k in PICK if k < len(plan)]
    caps = [clean_captions(s) for s in sides]
    foci = [pinch_focus(s) for s in sides] if info["inset"] else [None] * len(sides)
    hud, panels_at = Hud(size), hero_hud(spec, sides)
    folder = out / f"_frames_{name}"
    folder.mkdir(parents=True, exist_ok=True)
    idx = []
    for k in frames:
        si, t, _ = plan[k]
        tape = sides[si]["tape"]
        idx.append(min(max(bisect.bisect_right(tape.t, t) - 1, 0), len(tape.t) - 1))
    timings = []
    if renderer == "blender":         # the main view is the hero view (D50); the inset is the close-up
        first, where = unique_runs([(plan[k][0], j) for k, j in zip(frames, idx)])
        states = [(sides[plan[frames[n]][0]]["tape"].body_pos, sides[plan[frames[n]][0]]["tape"].qpos[idx[n]],
                   foci[plan[frames[n]][0]][idx[n]] if info["inset"] else None, VIEW["distance_m"]) for n in first]
        streams = [{"name": f"{name}_hero", "states": states, "view": "hero", "size": size}]
        if info["inset"]:
            streams.append({"name": f"{name}_inset", "states": states, "view": "closeup",
                            "size": (round(size[0] * INSET), round(size[1] * INSET))})
        info["hero_view_check"] = view_check(cell, states, HERO_CAM, size, racks_in_use(sides))
        print(f"  hero view: {info['hero_view_check']}", flush=True)
        views, timings = blender_views(cell, out, streams, BLENDER_SAMPLES, BLENDER_PROCS)
        panels = None
    else:
        panels = SinglePanels(cell.model, size, info["inset"])
    # poster: the first segment's second carry (its second pre_place)
    pp = [r["t"] for r in sides[0]["memory"] if r["checkpoint"] == "pre_place"]
    t_poster = pp[1] if len(pp) > 1 else None
    poster_k = next((k for k in frames if plan[k][0] == 0 and t_poster is not None and plan[k][1] >= t_poster + 0.5),
                    frames[len(frames) // 2])
    n = 0
    try:
        for n_k, k in enumerate(frames):
            si, t, held = plan[k]
            tape = sides[si]["tape"]
            j = idx[n_k]
            if panels is None:
                ov = load_rgb(views[f"{name}_hero"][where[n_k]])
                cu = load_rgb(views[f"{name}_inset"][where[n_k]]) if info["inset"] else None
            else:
                ov, cu = panels.render(tape.body_pos, tape.qpos[j], foci[si][j] if foci[si] is not None else None)
            if k == 0:                # T021: the start still, the first frame without any overlay (racks full)
                start = out / f"{name}_start.jpg"
                Image.fromarray(np.asarray(ov)).save(start, quality=JPEG_QUALITY)
                info["start_still"] = {"file": start.name, "frame": 0, "segment": list(spec["segments"][si]),
                                       "sim_t": round(t, 3), "size": list(Image.open(start).size), "overlay": False,
                                       "bytes": start.stat().st_size, "sha256": sha(start)}
            img = compose_hud(hud, size, ov, cu, panels_at(si, t, held), FOOTER if panels is None else PREVIEW_FOOTER)
            img.save(folder / f"f{n:05d}.jpg", quality=JPEG_QUALITY)
            if k == poster_k:
                img.save(out / f"{name}_poster.jpg", quality=JPEG_QUALITY)
            n += 1
    finally:
        if panels is not None:
            panels.close()
        cell.model.body_pos[:] = cell.nominal_body_pos
    mp4 = out / f"{name}.mp4"
    encode(folder, mp4, quality, bitrate, keep)
    poster = out / f"{name}_poster.jpg"
    why_not = (["quick render"] if quick else []) + (["MuJoCo preview (D49)"] if renderer != "blender" else [])
    info.update({"ok": True, "usable": not why_not, "not_usable_because": why_not,
                 "frames": n, "frames_full_clip": len(plan), "video_s": round(n / FPS, 1),
                 "video_s_full_clip": round(len(plan) / FPS, 1), "segments_rendered": seg_info,
                 "sim_s": round(sum(x["sim_window"][1] - x["sim_window"][0] for x in seg_info), 2),
                 "close_up_aim": "gripper (inset)" if info["inset"] else None, "captions": caps,
                 "file": mp4.name, "bytes": mp4.stat().st_size, "sha256": sha(mp4), "poster": poster.name,
                 "poster_sha256": sha(poster), "quality": quality, "bitrate_kbps": bitrate,
                 "over_d24_clip_limit": mp4.stat().st_size > CLIP_LIMIT_MB * 1e6, "renderer": renderer,
                 "blender_timing": timings})
    write_sidecar(out, name, info, [segment_label(spec, si, side) for si, side in enumerate(sides)])
    info["wall_s"] = round(time.perf_counter() - started, 1)
    return info



def clip_frames(name, sides):
    """Output frames of a clip's full render (for the time and size estimate): video seconds and views to render."""
    spec = CLIPS[name]
    if spec["kind"] != "clean":
        times = speed_plan(sides, sides[0]["row"]["params"], spec.get("pace"))[0]
        views = {FAILURE_MAIN: list(SIZE)}
        if spec.get("inset", True):
            views[FAILURE_INSET] = [round(SIZE[0] * INSET), round(SIZE[1] * INSET)]
        return {"frames": lead_frames(spec) + len(times) + round(spec.get("hold_end_s", HOLD_END_S) * FPS),
                "rendered_per_view": len(times), "views": views}
    speed, n, held = spec.get("speed", CLEAN_SPEED), 0, 0
    for si, ((study, job, transfer), side) in enumerate(zip(spec["segments"], sides)):
        a, b = segment_window(side, transfer)
        n += int((b - a) / (speed / FPS)) + 2
        held += round((spec.get("job_hold_s") or (HOLD_END_S if si == len(sides) - 1 else SEG_HOLD_S)) * FPS)
    return {"frames": n + held, "rendered_per_view": n,
            "views": {"hero": 1, **({"closeup": 1} if spec.get("inset", True) else {})}, "view_size": list(SIZE)}


def single_states(name, sides):
    """Every distinct replayed state a single-panel clip shows (for the view check without rendering)."""
    spec, states = CLIPS[name], []
    speed = spec.get("speed", CLEAN_SPEED)
    for (study, job, transfer), side in zip(spec["segments"], sides):
        a, b = segment_window(side, transfer)
        tape, t = side["tape"], a
        while t <= b:
            j = min(max(bisect.bisect_right(tape.t, t) - 1, 0), len(tape.t) - 1)
            states.append((tape.body_pos, tape.qpos[j], None, None))
            t += speed / FPS
    return states


def panel_strings(it):
    """Every text one frame's overlay puts on screen (besides the footer)."""
    out = {t for t, _ in it["line1"]}
    if it.get("line2"):
        out.add(it["line2"][0])
    if SHOW_STEPS and it.get("step"):
        out |= set(STEPS)
    return out


def screen_strings(name, sides):
    """Every distinct on-screen text of a clip, from the same panel functions the render uses, for every frame."""
    spec, out = CLIPS[name], {FOOTER}
    if spec["kind"] == "clean":
        at, speed = hero_hud(spec, sides), spec.get("speed", CLEAN_SPEED)
        for si, ((study, job, transfer), side) in enumerate(zip(spec["segments"], sides)):
            a, b = segment_window(side, transfer)
            t = a
            while t < b:
                out |= panel_strings(at(si, t))
                t += speed / FPS
            out |= panel_strings(at(si, b))
            out |= panel_strings(at(si, b, True))
        return out
    params = sides[0]["row"]["params"]
    times, _, _, speed = speed_plan(sides, params, spec.get("pace"))
    detailed = [captions(s, params, "would") for s in sides]
    at = failure_hud(name, sides, failure_captions(name, sides, still_times(sides, times), detailed), times)
    end_frame = bisect.bisect_left(times, sides[1]["tape"].t[-1])
    if lead_frames(spec):
        out |= panel_strings(at(times[0], False, None))
    for k, t in enumerate(times + [times[-1]]):
        v = speed(t) if k < len(times) else 0
        if v and 0 < k < len(times) and times[k] == times[k - 1]:
            v = -1                    # a held frame: "paused", as render_clip draws it
        out |= panel_strings(at(t, k >= end_frame, v))
    return out


def state_frames(name, sides):
    """Every change of a failure clip's state line: the output frame it starts on (with the opening hold), the
    text, and the record it comes from."""
    spec = CLIPS[name]
    params = sides[0]["row"]["params"]
    times, _, _, _ = speed_plan(sides, params, spec.get("pace"))
    detailed = [captions(s, params, "would") for s in sides]
    at = failure_hud(name, sides, failure_captions(name, sides, still_times(sides, times), detailed), times)
    n_lead = lead_frames(spec)
    return [{"frame": 0 if t <= times[0] + 1e-9 else n_lead + bisect.bisect_left(times, t - 1e-9),
             "sim_t": round(t, 3), "text": lab, "source": src} for t, lab, src in at.schedule]


def job_summaries(name, sides):
    """The hero's end-of-job summaries: text, source and the output frames that show it (the job's held frames)."""
    spec = CLIPS[name]
    at, speed = hero_hud(spec, sides), spec.get("speed", CLEAN_SPEED)
    out, k = [], 0
    for si, ((study, job, transfer), side) in enumerate(zip(spec["segments"], sides)):
        a, b = segment_window(side, transfer)
        t = a
        while t < b:
            k += 1
            t += speed / FPS
        k += 1                                           # the segment's last moving frame, at b
        n = round((spec.get("job_hold_s") or (HOLD_END_S if si == len(sides) - 1 else SEG_HOLD_S)) * FPS)
        out.append({**at.summaries[si], "frames": [k, k + n - 1], "video_s": round(n / FPS, 2)})
        k += n
    return out


def banned(text):
    """The banned words in a text: an all-capitals word (the checks) as written, anywhere; the others as whole words or
    phrases in any case (so "with" and "without" are caught, "within" is not)."""
    return [w for w in BANNED_ON_SCREEN if (w in text if w.isupper() else
                                            re.search(r"\b" + re.escape(w.lower()) + r"\b", text.lower()))]


def check_all(cell, names, out):
    """--check-only: replay every side of the clips and compare it with its record; nothing is rendered."""
    started, result, frames, strings = time.perf_counter(), {}, {}, {}
    for name in names:
        print(f"[{name}]", flush=True)
        sides = replay_sides(cell, name)
        frames[name] = clip_frames(name, sides) if not unmatched(sides) else None
        if frames[name] and CLIPS[name]["kind"] == "clean" and not CLIPS[name].get("inset", True):
            frames[name]["hero_view_check"] = view_check(cell, single_states(name, sides), HERO_CAM, SIZE,
                                                         racks_in_use(sides), every=1)
        print(f"  frames: {frames[name]}", flush=True)
        if not unmatched(sides):
            texts = sorted(screen_strings(name, sides))
            strings[name] = {"distinct": texts, "banned": {x: banned(x) for x in texts if banned(x)}}
            caps = [CLIPS[name][k] for k in ("failure", "response") if CLIPS[name].get(k)]   # T026: the captions too
            strings[name]["captions"] = caps
            strings[name]["captions_banned"] = {x: banned(x) for x in caps if banned(x)}
            if CLIPS[name]["kind"] == "clean":
                strings[name]["job_summaries"] = job_summaries(name, sides)
                for x in strings[name]["job_summaries"]:
                    print(f"    frames {x['frames'][0]}-{x['frames'][1]}  {x['text']}  [{x['source']}]", flush=True)
            else:
                strings[name]["state_frames"] = state_frames(name, sides)
                for x in strings[name]["state_frames"]:
                    print(f"    frame {x['frame']:4d}  {x['text']}  [{x['source']}]", flush=True)
            print(f"  on screen: {len(texts)} distinct strings, banned words: "
                  f"{strings[name]['banned'] or 'none'}; captions: {strings[name]['captions_banned'] or 'none'}",
                  flush=True)
        for s in sides:
            key = f"{s['settings']['study']} {s['kind']} {s['index']}"
            result[key] = {**side_summary(s), "memory": s["memory"], "trips": s["tape"].trips if s["tape"] else [],
                           "slip_log": s["slip_log"]}
    (out / "replay_check.json").write_text(json.dumps({"clips": names, "frames": frames, "on_screen": strings,
                                                       "replays": result,
                                                       "wall_s": round(time.perf_counter() - started, 1)},
                                                      indent=1, default=float))
    bad = [k for k, v in result.items() if v["replay_check"]["status"] != "matched"
           or v["setup_check"]["status"] != "matched"]
    print(f"\n{len(result) - len(bad)}/{len(result)} replays matched their records"
          + (f"; not matched: {', '.join(bad)}" if bad else ""))


def main():
    args = sys.argv[1:]

    def opt(flag, default):
        if flag in args:
            k = args.index(flag)
            v = args[k + 1]
            del args[k:k + 2]
            return v
        return default
    if "--list" in args:
        for k, spec in CLIPS.items():
            print(f"{k:12s} {', '.join(f'{a} {b} {c}' for a, b, c in clip_sides(k)):46s} {spec['why']}")
        return
    quick, keep, check_only = "--quick" in args, "--keep-frames" in args, "--check-only" in args
    args = [a for a in args if a not in ("--quick", "--keep-frames", "--check-only")]
    off_mode = opt("--off-captions", "would")
    renderer = opt("--renderer", "blender")
    global BLENDER_SAMPLES, BLENDER_PROCS, QUICK_SINGLE_S, PICK, LINE_BG, SHOW_STEPS
    LINE_BG = opt("--line-bg", LINE_BG)
    SHOW_STEPS = "--no-steps" not in args
    args = [a for a in args if a != "--no-steps"]
    PICK = [int(v) for v in opt("--pick", "").split(",") if v]
    quick = quick or bool(PICK)
    QUICK_SINGLE_S = float(opt("--quick-s", QUICK_SINGLE_S))
    BLENDER_SAMPLES = (int(opt("--samples", 0)) or BLENDER_SAMPLES)
    BLENDER_PROCS = int(opt("--procs", BLENDER_PROCS))
    quality = opt("--quality", "MEDIUM")
    bitrate = int(opt("--bitrate", BITRATE_KBPS))
    names = opt("--clips", QUICK_DEFAULT if quick else ",".join(CLIPS)).split(",")
    size = tuple(int(v) for v in opt("--size", "x".join(map(str, QUICK_SIZE if quick else SIZE))).split("x"))
    if LINE_BG not in ("band", "shadow") or renderer not in ("blender", "mujoco") or off_mode not in ("would", "none") \
            or any(n not in CLIPS for n in names) or len(args) != 1:
        sys.exit(__doc__.split("\n\n")[1])
    out = Path(args[0]).resolve()
    out.mkdir(parents=True, exist_ok=True)
    if not check_only and not Path(BLENDER).exists():
        sys.exit(f"Blender not found at {BLENDER}")
    cell = GravCell(out)
    cell.planner = Planner(cell.model, cfg.PINCH_SITE, cfg.ARM_JOINTS, PLAN_MARGIN)
    cell.nominal_body_pos = cell.model.body_pos.copy()
    check_gripper_calibration(cell)
    measure_open_grip(cell)
    if check_only:
        return check_all(cell, names, out)
    assets = ROOT / "article" / "assets"
    manifest = {"task": "T014", "evidence": "rendered media from simulation runs (development render unless run by "
                                            "the Coordinator from a task file)",
                "renderer": (f"Blender 5.3 EEVEE (samples {BLENDER_SAMPLES}) from replayed poses (D49)" if renderer == "blender"
                             else f"MuJoCo {mujoco.__version__} offscreen (preview)") + "; encoded H.264 by Blender",
                "size": list(size), "fps": FPS, "quick": quick, "snap_dt_s": SNAP_DT,
                "close_up": {**VIEW, "look_z_m": LOOK_Z_M,
                             "focus_tau_s": FOCUS_TAU_S},
                "article_assets_bytes_at_render": sum(p.stat().st_size for p in assets.iterdir() if p.is_file())
                if assets.exists() else None, "clips": {}}
    for name in names:
        print(f"[{name}]", flush=True)
        started = time.perf_counter()
        try:
            info = (run_single(cell, name, out, size, quick, quality, bitrate, keep, renderer)
                    if CLIPS[name]["kind"] == "clean"
                    else run_clip(cell, name, out, size, quick, off_mode, quality, bitrate, keep, renderer))
        except Exception as exc:  # noqa: BLE001  recorded, not raised
            import traceback
            info = {"clip": name, "ok": False, "usable": False, "error": f"{type(exc).__name__}: {exc}",
                    "trace": traceback.format_exc()[-1500:]}
        info["wall_s"] = round(time.perf_counter() - started, 1)
        manifest["clips"][name] = info
        print(f"[{'ok' if info['ok'] else 'FAIL'}] {name}: "
              + (f"{info['video_s']} s of video ({info['frames']} frames), {info['bytes'] / 1e6:.2f} MB, "
                 if info["ok"] else f"{info.get('error')}; ")
              + f"wall {info['wall_s']} s", flush=True)
    clips = manifest["clips"].values()
    manifest["total_bytes"] = sum(c.get("bytes", 0) for c in clips)
    (out / "render_manifest.json").write_text(json.dumps(manifest, indent=2, default=float))
    print(f"\n{sum(c['ok'] for c in clips)}/{len(manifest['clips'])} clips rendered, "
          f"{sum(bool(c.get('usable')) for c in clips)} usable, total {manifest['total_bytes'] / 1e6:.2f} MB")


if __name__ == "__main__":
    main()
