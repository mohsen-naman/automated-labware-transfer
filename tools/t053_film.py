"""T053 film (owner, 19 Dec 2026): a cinematic film of the cell, from replayed reviewed runs. Development renders are
checks, never evidence; the official render is a Coordinator run from a task file (D36).

Usage (one source cell per process; the item cell and the tube cell are different models):
  .venv/bin/python tools/t053_film.py list
  .venv/bin/python tools/t053_film.py probe   <out> <source> <job>           the job's transfers and phases (design)
  .venv/bin/python tools/t053_film.py prepare <out> <shot>[,<shot>...] [--size WxH]
        replay the shots' source job, check it against the run's record and setup, write per shot the scene, the
        replayed poses, the camera path and prep.json (shots of one source only)
  .venv/bin/python tools/t053_film.py render  <out> <shot> [--samples N] [--size WxH] [--frames A:B]
        Blender (tools/t053_blender.py), one process under nice -n 10, with the memory gate (MEM_START, MEM_STOP)
  .venv/bin/python tools/t053_film.py ai-state <out> <shot>
        the camera / AI shot, step 1, on the source run's own code: replay, check, save the shown state
  .venv/bin/python tools/t053_film.py ai      <out> <shot> [--size WxH]
        step 2, on this branch: the item cell with both D455s, the state set, the two D455 frames, agent_id_v5's
        look, its labels drawn on the frame
  .venv/bin/python tools/t053_film.py cut     <out> <name> --shots a,b,... [--bitrate KBPS] [--stills DIR]
        cut the rendered shots into one film, light grade, encode H.264 (Blender's FFmpeg, tools/encode_video.py),
        checks, film_manifest.json

Honesty rules (docs/T053-film.md):
  - robot and item motion only from replayed jobs of reviewed runs, checked as docs/T040-item-renders.md section 3
    (the replayed record must equal the run's record on every field but wall_s, and the replay's setup the run's
    setup); a shot whose replay does not match is not rendered (prepare refuses it, cut refuses it again);
  - play speed: real time or uniformly faster; slower only in a close-up (CLOSE_UP shots); every shot's source run,
    job, simulated time window and speed go to film_manifest.json, since nothing is written on screen;
  - the items and holders are drawn by the approved scene code, unchanged (t014 for tubes, t040 for items);
  - the only text in the film: the AI agent v5's labels in the camera / AI shot, from its real report on that frame.
Simulator state (body poses) is used for the camera's aim and the checks only (rendering), never by a controller.
"""
import bisect
import hashlib
import json
import math
import os
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "sim"), str(ROOT / "controller"), str(ROOT / "supervisor"), str(ROOT / "tools")]
# the runs are read from here (the main checkout); for a replay on a run's own commit the code is an archive of that
# commit (T040 section 3) and T053_RUNS_ROOT points back at the checkout that holds benchmark/runs
RUNS_ROOT = Path(os.environ.get("T053_RUNS_ROOT", ROOT))

import numpy as np  # noqa: E402

BLENDER = "/Applications/Blender.app/Contents/MacOS/Blender"
FPS = 30
SIZE = (1920, 1080)
UPRIGHT_DEG = 10.0            # D75 / T040 section 5: no item shown leaning more than this
LIMIT_MB = 20.0               # owner: the film under 20 MB
BITRATE_KBPS = 2800           # 60 s at 2800 kb/s: 21 MB raw ceiling, in practice under 20 MB (checked at cut)
MEM_START, MEM_STOP = 25, 15  # machine rule: start a render at >= 25 % free memory, stop it under 15 %
MBLUR = 0.15                  # owner (22 Dec): lighter motion blur, so carried items are not smeared (was 0.25)
GRADE = {"vignette": 0.16}    # cut: a soft vignette (darkens the corners by up to 16 %); nothing else is changed
BANNED = ("\x4dAS", "With", "Without", "Blender", "Simulation", "supervisor")

# --- the source jobs (reviewed runs merged into main) -----------------------------------------------------------------
SOURCES = {
    "T016-15": {"cell": "tube", "study": "T016-15", "run": "benchmark/runs/20261208-1623-T016-15", "code": "main",
                "why": "the approved hero source (T047b): ten clean 15 mL transfers"},
    "T016-50": {"cell": "tube", "study": "T016-50", "run": "benchmark/runs/20261208-1623-T016-50", "code": "main",
                "why": "the approved hero source (T047b): ten clean 50 mL transfers"},
    "T039f-cryo2": {"cell": "item", "item": "cryo2", "run": "benchmark/runs/20261214-1432-T039f/clean_cryo2",
                    "code": "14401e4", "why": "cryovials, default layout; replays on its own commit (main has moved "
                                             "on since T040 matched it at 794b362)"},
    "T039d-bottle100": {"cell": "item", "item": "bottle100", "run": "benchmark/runs/20261211-1345-T039d/clean_bottle100",
                        "code": "17d5a56", "why": "100 mL bottles, default layout; replays on its own commit (T040 3)"},
    "T039d-bottle250": {"cell": "item", "item": "bottle250", "run": "benchmark/runs/20261211-1345-T039d/clean_bottle250",
                        "code": "17d5a56", "why": "250 mL bottles, default layout; replays on its own commit (T040 3)"},
}

# --- the shots --------------------------------------------------------------------------------------------------------
# start: ("job", s) the job's first state + s; ("phase", k, name, s) transfer k's first `name` phase + s;
#        ("event", k, checkpoint, s) transfer k's first memory record of that checkpoint + s
# video_s: the shot's length on screen; speed: simulated seconds per video second (1 real time, < 1 close-ups only)
# cam: orbit camera, pos = target + dist (cos el cos az, cos el sin az, sin el); az in degrees (world), or az_rel
#      (degrees from the direction robot base -> target); keys (u in [0, 1], values) interpolated with `ease`;
#      target ("racks", [names], z) | ("cap", k) | ("pinch", lead_s, drop_m) | ("point", (x, y, z)); a key's "tmix"
#      blends from `target` to `target2`; focus on the target unless "focus" names another point
SHOTS = {
    # the three-shot look test (deliverable 2)
    "open_tubes": {
        "source": "T016-15", "job": 0, "start": ("job", 0.0), "video_s": 4.5, "speed": 1.0,
        "cam": {"target": ("racks", ["r15_src", "r15_dst"], 0.10), "ease": "inout",
                "keys": [(0.0, {"dist": 3.30, "az": -62.0, "el": 31.0, "fovy": 30.0}),
                         (1.0, {"dist": 1.70, "az": -40.0, "el": 22.0, "fovy": 30.0})]},
        "fstop": 4.0, "samples": 48,
        "why": "wide opening push-in over the tube table as the job starts"},
    "cap_close": {
        "source": "T016-15", "job": 0, "start": ("phase", 2, "approach", -0.1), "video_s": 3.6, "speed": 0.4,
        "close_up": True,
        "cam": {"target": ("cap", 2), "target2": ("pinch", 0.0, 0.0), "ease": "inout",
                "keys": [(0.0, {"dist": 0.36, "az_out": 48.0, "el": 30.0, "fovy": 22.0, "tmix": 0.0}),
                         (0.55, {"dist": 0.31, "az_out": 56.0, "el": 27.0, "fovy": 22.0, "tmix": 0.0}),
                         (1.0, {"dist": 0.30, "az_out": 62.0, "el": 22.0, "fovy": 22.0, "tmix": 1.0})]},
        "fstop": 2.8, "samples": 64,
        "why": "close-up: the gripper closes on a 15 mL cap (a corner tube of the source rack) and lifts it, 0.4x, "
               "shallow depth of field"},
    "ai_tubes": {
        "kind": "ai", "source": "T016-15", "job": 0, "start": ("job", 0.0), "video_s": 2.0, "camera": "d455_corner",
        "noise_seed": 53000000,
        "why": "the corner D455's view of the tube table with the AI agent v5's item labels (its report on that frame)"},
    "ai_view": {
        "kind": "ai", "source": "T039f-cryo2", "job": 0, "start": ("job", 0.0), "video_s": 3.0, "camera": "d455_corner",
        "noise_seed": 53000000,
        "why": "the corner D455's view of the item table with the AI agent v5's item labels (its report on that frame)"},
}

# --- the film (owner, 22 Dec revision, after the first preview) ---------------------------------------------------------
# One complete transfer per item type (15 mL tube, 50 mL tube, 100 mL bottle, 250 mL bottle, cryovial), each from the
# reach to the item seated, never cut off. The shots of one transfer are chained in simulated time ("chain": the shot
# starts one frame step after the previous shot's last frame; its "start" anchor is then only the planned point), so
# no simulated time is skipped or repeated at a cut. Angles change at every cut (checked by `cut`: consecutive
# rendered shots at least ANGLE_MIN_DEG apart in viewing direction). Real time; slow motion only in two hero
# close-ups (the 15 mL cap meeting the fingers, the cryovial dropping into its slot). No time-lapse.
# Camera moves: push-in (dist falls), pull-back (dist rises), orbit (az sweeps), dolly (the camera slides beside a
# moving target), rack focus (fmix: focus moves from `focus2` to the aim).
ANGLE_MIN_DEG = 40.0


def _shot(source, k, start, end, cam, why, speed=1.0, fstop=4.0, close_up=False, chain=True, kind=None):
    return {"source": source, "job": 0, "transfer": k, "item_type": kind, "start": start, "end": end, "speed": speed,
            "close_up": close_up, "chain": chain, "cam": cam, "fstop": fstop, "samples": 48, "why": why}


def transfer_shots(tag, source, k, kind):
    """The shots of one complete transfer k (kind: t15, t50, b100, b250, cryo), chained in simulated time."""
    P = lambda name, off=0.0: ("phase", k, name, off)        # noqa: E731
    E = lambda name, off=0.0: ("phase_end", k, name, off)    # noqa: E731
    it = lambda mode="start", dz=0.0: ("item", k, mode, dz)   # noqa: E731
    S = lambda *a, **kw: _shot(source, k, *a, kind=kind, **kw)  # noqa: E731
    sh = {}
    if kind == "t15":
        sh[f"{tag}_reach"] = S(P("transit", 0.25), P("close"),
            {"target": it(), "target2": ("pinch", 0.0, 0.0), "ease": "inout",
             "keys": [(0.0, {"dist": 0.60, "az_out": -10, "el": 80, "fovy": 32, "tmix": 0.5}),
                      (1.0, {"dist": 0.44, "az_out": 25, "el": 74, "fovy": 32, "tmix": 0.1})]},
            "top-down push-in with a slow turn: the gripper comes down onto the rack", chain=False)
        sh[f"{tag}_grip"] = S(P("close"), E("lift"),
            {"target": it(), "target2": ("pinch", 0.0, 0.0), "ease": "inout",
             "keys": [(0.0, {"dist": 0.24, "az_out": 75, "el": 5, "fovy": 22, "tmix": 0.0}),
                      (0.5, {"dist": 0.21, "az_out": 80, "el": 6, "fovy": 22, "tmix": 0.0}),
                      (1.0, {"dist": 0.20, "az_out": 86, "el": 9, "fovy": 22, "tmix": 1.0})]},
            "hero, slow motion (0.4x): bench-level macro, the cap meets the fingers and the tube lifts",
            speed=0.4, fstop=2.8, close_up=True)
        sh[f"{tag}_carry"] = S(E("lift"), P("place_approach"),
            {"target": ("pinch", 0.0, 0.04), "ease": "inout",
             "keys": [(0.0, {"dist": 0.62, "az_rel": -110, "el": 24, "fovy": 30}),
                      (1.0, {"dist": 0.52, "az_rel": -80, "el": 20, "fovy": 30})]},
            "behind the gripper: the camera trails the tube as it is carried (a following dolly)", fstop=5.6)
        sh[f"{tag}_place"] = S(P("place_approach"), E("lower", 0.3),
            {"target": it("end", -0.02), "target2": ("pinch", 0.0, 0.0), "focus2": ("pinch", 0.0, 0.05),
             "ease": "inout",
             "keys": [(0.0, {"dist": 0.58, "az_out": 20, "el": 6, "fovy": 28, "fmix": 1.0, "tmix": 0.55}),
                      (0.7, {"dist": 0.50, "az_out": 26, "el": 6, "fovy": 28, "fmix": 1.0, "tmix": 0.25}),
                      (1.0, {"dist": 0.46, "az_out": 30, "el": 7, "fovy": 28, "fmix": 0.0, "tmix": 0.1})]},
            "bench level, rack focus from the tube in the gripper to the slot as it is seated", fstop=4.0)
    elif kind == "t50":
        sh[f"{tag}_reach"] = S(P("transit", 0.1), E("lift"),
            {"target": ("pinch", 0.0, 0.0), "target2": it(), "ease": "inout",
             "keys": [(0.0, {"dist": 0.95, "az_rel": 65, "el": 2, "fovy": 34, "tmix": 0.2}),
                      (0.55, {"dist": 0.55, "az_rel": 45, "el": 3, "fovy": 30, "tmix": 0.6}),
                      (1.0, {"dist": 0.36, "az_rel": 35, "el": 8, "fovy": 26, "tmix": 1.0})]},
            "low, bench level looking up at the arm as it comes down, pushing in as the fingers close and lift",
            chain=False)
        sh[f"{tag}_carry"] = S(E("lift"), P("place_approach"),
            {"target": ("pinch", 0.15, 0.05), "ease": "inout",
             "keys": [(0.0, {"dist": 1.15, "az_rel": -40, "el": 58, "fovy": 34}),
                      (1.0, {"dist": 1.05, "az_rel": -120, "el": 40, "fovy": 34})]},
            "high, wide orbit around the arm as it carries the tube across the table", fstop=5.6)
        sh[f"{tag}_place"] = S(P("place_approach"), E("lower", 0.3),
            {"target": it("end", -0.03), "focus2": ("pinch", 0.0, 0.05), "ease": "inout",
             "keys": [(0.0, {"dist": 0.62, "az_out": -70, "el": 12, "fovy": 28, "fmix": 1.0}),
                      (0.75, {"dist": 0.49, "az_out": -62, "el": 13, "fovy": 28, "fmix": 1.0}),
                      (1.0, {"dist": 0.44, "az_out": -60, "el": 14, "fovy": 28, "fmix": 0.0})]},
            "side push-in onto the destination slot, focus on the tube as it is lowered", fstop=5.6)
    elif kind == "b100":
        sh[f"{tag}_reach"] = S(P("transit", 0.5), E("lift"),
            {"target": it("start", -0.02), "target2": ("pinch", 0.0, 0.0), "ease": "inout",
             "keys": [(0.0, {"dist": 1.10, "az_out": 45, "el": 34, "fovy": 32, "tmix": 0.3}),
                      (0.45, {"dist": 0.60, "az_out": 55, "el": 26, "fovy": 28, "tmix": 0.0}),
                      (1.0, {"dist": 0.40, "az_out": 62, "el": 18, "fovy": 26, "tmix": 0.6})]},
            "high three-quarter push-in from the arm's reach to the fingers on the bottle's cap", chain=False)
        sh[f"{tag}_liquid"] = S(E("lift"), E("lift", 2.6),
            {"target": ("pinch", 0.0, 0.07), "ease": "linear",
             "keys": [(0.0, {"dist": 0.55, "az_rel": -75, "el": 40, "fovy": 28}),
                      (1.0, {"dist": 0.50, "az_rel": -105, "el": 44, "fovy": 28})]},
            "hero: a tracking dolly above the bottle (lower, the source plate's caps filled the foreground), the "
            "coloured medium moving as it is carried", fstop=5.6,
            close_up=True)
        sh[f"{tag}_carry"] = S(E("lift", 2.6), P("place_approach"),
            {"target": ("pinch", 0.1, 0.05), "ease": "inout",
             "keys": [(0.0, {"dist": 1.40, "az_rel": -40, "el": 72, "fovy": 34}),
                      (1.0, {"dist": 1.25, "az_rel": 25, "el": 64, "fovy": 34})]},
            "top-down: a slow orbit over the arm carrying the bottle to the plate", fstop=5.6)
        sh[f"{tag}_place"] = S(P("place_approach"), E("lower", 0.6),
            {"target": it("end", -0.04), "ease": "inout",
             "keys": [(0.0, {"dist": 0.60, "az_out": -70, "el": 14, "fovy": 26}),
                      (1.0, {"dist": 0.48, "az_out": -60, "el": 14, "fovy": 26})]},
            "low push-in as the bottle is set into its pocket", fstop=3.5)
    elif kind == "b250":
        sh[f"{tag}_reach"] = S(P("transit", 1.1), P("close"),
            {"target": it("start", 0.0), "target2": ("pinch", 0.0, 0.0), "ease": "inout",
             "keys": [(0.0, {"dist": 0.85, "az_out": 0, "el": 4, "fovy": 30, "tmix": 0.4}),
                      (1.0, {"dist": 0.62, "az_out": 12, "el": 5, "fovy": 30, "tmix": 0.2})]},
            "bench level from the table's edge: the arm comes towards the camera (push-in)", chain=False)
        sh[f"{tag}_grip"] = S(P("close"), E("lift"),
            {"target": it(), "target2": ("pinch", 0.0, 0.0), "ease": "inout",
             "keys": [(0.0, {"dist": 0.42, "az_out": 80, "el": 34, "fovy": 24, "tmix": 0.0}),
                      (1.0, {"dist": 0.40, "az_out": 95, "el": 28, "fovy": 24, "tmix": 1.0})]},
            "high side macro: the fingers close on the cap and the full bottle lifts", fstop=4.0, close_up=True)
        sh[f"{tag}_carry1"] = S(E("lift"), E("lift", 3.0),
            {"target": ("pinch", 0.0, 0.10), "ease": "linear",
             "keys": [(0.0, {"dist": 1.00, "az_rel": 95, "el": -8, "fovy": 36}),
                      (1.0, {"dist": 0.85, "az_rel": 70, "el": -4, "fovy": 36})]},
            "low, looking up at the arm swinging the bottle overhead (a slow dolly in)", fstop=5.6)
        sh[f"{tag}_carry2"] = S(E("lift", 3.0), P("place_approach"),
            {"target": ("pinch", 0.1, 0.06), "ease": "inout",
             "keys": [(0.0, {"dist": 1.20, "az_rel": -130, "el": 34, "fovy": 34}),
                      (1.0, {"dist": 1.10, "az_rel": -50, "el": 30, "fovy": 34})]},
            "orbit around the arm as it brings the bottle to the plate", fstop=5.6)
        sh[f"{tag}_place"] = S(P("place_approach"), E("lower", 0.2),
            {"target": it("end", -0.04), "focus2": ("pinch", 0.0, 0.08), "ease": "inout",
             "keys": [(0.0, {"dist": 0.60, "az_out": -60, "el": 12, "fovy": 26, "fmix": 1.0}),
                      (0.7, {"dist": 0.52, "az_out": -54, "el": 13, "fovy": 26, "fmix": 1.0}),
                      (1.0, {"dist": 0.48, "az_out": -50, "el": 14, "fovy": 26, "fmix": 0.0})]},
            "side push-in, rack focus from the bottle in the gripper to the plate pocket as it is set down", fstop=4.0)
    elif kind == "cryo":
        sh[f"{tag}_reach"] = S(P("transit", 0.45), E("lift"),
            {"target": it(), "target2": ("pinch", 0.0, 0.0), "ease": "inout",
             "keys": [(0.0, {"dist": 0.85, "az_out": 120, "el": 40, "fovy": 30, "tmix": 0.3}),
                      (0.6, {"dist": 0.40, "az_out": 105, "el": 30, "fovy": 26, "tmix": 0.0}),
                      (1.0, {"dist": 0.30, "az_out": 100, "el": 26, "fovy": 24, "tmix": 0.7})]},
            "high side push-in from the arm's reach to the fingers on the cryovial", chain=False)
        sh[f"{tag}_carry"] = S(E("lift"), P("place_approach"),
            {"target": ("pinch", 0.0, 0.03), "ease": "inout",
             "keys": [(0.0, {"dist": 0.68, "az_rel": -105, "el": 36, "fovy": 30}),
                      (1.0, {"dist": 0.60, "az_rel": -70, "el": 30, "fovy": 30})]},
            "a following orbit from the other side as the gripper carries the vial (top-down, the arm hid it)",
            fstop=5.6)
        sh[f"{tag}_place"] = S(P("place_approach"), E("lower", 0.2),
            {"target": it("end", 0.0), "target2": ("pinch", 0.0, 0.0), "focus2": ("pinch", 0.0, 0.025),
             "ease": "inout",
             "keys": [(0.0, {"dist": 0.26, "az_out": 30, "el": 8, "fovy": 24, "tmix": 0.7, "fmix": 1.0}),
                      (0.5, {"dist": 0.22, "az_out": 34, "el": 9, "fovy": 22, "tmix": 0.3, "fmix": 1.0}),
                      (0.8, {"dist": 0.20, "az_out": 36, "el": 10, "fovy": 22, "tmix": 0.1, "fmix": 1.0}),
                      (1.0, {"dist": 0.19, "az_out": 38, "el": 10, "fovy": 22, "tmix": 0.0, "fmix": 0.0})]},
            "hero, slow motion (0.5x): bench-level macro, the cryovial dropping into its slot", speed=0.5,
            fstop=8.0, close_up=True)
    return sh


FILM = {}
FILM["f_open"] = {"source": "T016-15", "job": 0, "start": ("job", 0.0), "video_s": 3.4, "speed": 1.0, "close_up": True,
                  "cam": {"target": ("pinch", 0.0, 0.0), "target2": ("point", (0.30, 0.0, 0.12)), "ease": "inout",
                          "keys": [(0.0, {"dist": 0.16, "az_rel": 10, "el": 6, "fovy": 30, "tmix": 0.0}),
                                   (0.2, {"dist": 0.24, "az_rel": 6, "el": 8, "fovy": 30, "tmix": 0.0}),
                                   (1.0, {"dist": 2.40, "az_rel": -45, "el": 24, "fovy": 34, "tmix": 1.0})]},
                  "fstop": 2.8, "samples": 48,
                  "why": "opening: tight on the gripper's fingers, then a pull-back revealing the robot and the bench"}
FILM["f_ai"] = "ai_tubes"
FILM.update(transfer_shots("t15", "T016-15", 2, "t15"))
FILM.update(transfer_shots("t50", "T016-50", 0, "t50"))
FILM.update(transfer_shots("b100", "T039d-bottle100", 0, "b100"))
FILM.update(transfer_shots("b250", "T039d-bottle250", 4, "b250"))     # transfer 4: a full bottle (0 is empty)
FILM.update(transfer_shots("c1", "T039f-cryo2", 0, "cryo"))
FILM["e_final"] = {"source": "T039f-cryo2", "job": 0, "start": ("end", -3.4), "video_s": 3.4, "speed": 1.0,
                   "cam": {"target": ("point", (0.0, 0.0, 0.15)), "ease": "inout",
                           "keys": [(0.0, {"dist": 1.10, "az": 30, "el": 28, "fovy": 32}),
                                    (1.0, {"dist": 3.00, "az": 42, "el": 34, "fovy": 32})]},
                   "fstop": 5.6, "samples": 48,
                   "why": "ending: a slow pull-back from the finished bench as the robot returns to rest, fade to black"}
FILM_SAMPLES = 32      # owner (19 Dec): 32 samples, as the 2-frame comparison showed no visible difference (docs §9)
for _k, _v in FILM.items():
    if isinstance(_v, dict):
        _v["samples"] = FILM_SAMPLES
        SHOTS[_k] = _v
FILM_ORDER = list(FILM)
FILM_STILLS = ("f_open", "t15_grip", "b100_liquid", "b250_carry1", "c1_place", "e_final")   # the six key moments


CLASS_TEXT = {"tube15": "15 mL tube", "tube50": "50 mL tube", "bottle100": "100 mL bottle",
              "bottle250": "250 mL bottle", "cryovial": "cryovial"}     # the agent's classes, as the labels read
CLASS_RGB = {"tube15": (255, 140, 60), "tube50": (90, 150, 255), "bottle100": (90, 220, 200),
             "bottle250": (140, 230, 120), "cryovial": (255, 205, 70)}


# --- small helpers ----------------------------------------------------------------------------------------------------
def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def git_head():
    try:
        return subprocess.run(["git", "-C", str(ROOT), "rev-parse", "HEAD"], capture_output=True, text=True,
                              check=True).stdout.strip()
    except Exception:  # noqa: BLE001  an archive of a commit has no .git
        marker = ROOT / "CODE_COMMIT"
        return marker.read_text().strip() if marker.exists() else "unknown (no git)"


def mem_free():
    out = subprocess.run(["memory_pressure"], capture_output=True, text=True).stdout.strip().splitlines()
    m = re.search(r"(\d+)%", out[-1] if out else "")
    return int(m.group(1)) if m else 0


def opt(args, flag, default=None):
    if flag in args:
        k = args.index(flag)
        v = args[k + 1]
        del args[k:k + 2]
        return v
    return default


def smoothstep(u):
    return u * u * (3 - 2 * u)


def ease(u, kind):
    u = min(max(u, 0.0), 1.0)
    return smoothstep(u) if kind == "inout" else u


def interp_keys(keys, u):
    """Values at u from [(u_k, {name: value})]: piecewise, smooth between keys (dist log-linear)."""
    if u <= keys[0][0]:
        return dict(keys[0][1])
    for (u0, a), (u1, b) in zip(keys, keys[1:]):
        if u <= u1:
            w = smoothstep((u - u0) / (u1 - u0)) if u1 > u0 else 1.0
            out = {}
            for k in a:
                if k == "dist":
                    out[k] = math.exp((1 - w) * math.log(a[k]) + w * math.log(b[k]))
                else:
                    out[k] = (1 - w) * a[k] + w * b[k]
            return out
    return dict(keys[-1][1])


def look_mat(pos, target):
    """Camera rotation (columns: right, up, backwards), as t014_render_compare.look_mat."""
    z = np.asarray(pos, float) - np.asarray(target, float)
    z /= np.linalg.norm(z)
    x = np.cross((0.0, 0.0, 1.0), z)
    x /= np.linalg.norm(x)
    return np.column_stack([x, np.cross(z, x), z])


def tilts(cell, qpos):
    """Every item's tilt from the vertical (degrees), as t040_record.item_tilts (rendering check only)."""
    m = cell.model
    out = {}
    for name, b in cell.tube_body.items():
        a = m.jnt_qposadr[m.body_jntadr[b]]
        w, x, y, z = qpos[a + 3:a + 7]
        cz = 1 - 2 * (x * x + y * y)
        out[name] = math.degrees(math.acos(min(1.0, abs(float(cz)))))
    return out


# --- replay (T040 section 3; T016 tube jobs as t014_render_compare replays the hero) ----------------------------------
def replay(source, job, out):
    """Replay one clean job of a source. Returns a uniform record: cell, tape, memory, row, check, matched."""
    src = SOURCES[source]
    run = RUNS_ROOT / src["run"]
    if src["cell"] == "tube":
        import t014_render_compare as R14
        from planner import Planner
        import cell_config as cfg
        from t002_cell_check import check_gripper_calibration
        from t003_grasp_check import GravCell, PLAN_MARGIN, measure_open_grip
        R14.RUNS[src["study"]] = str(run)
        scratch = out / "_cell_tube"
        scratch.mkdir(parents=True, exist_ok=True)
        cell = GravCell(scratch)
        cell.planner = Planner(cell.model, cfg.PINCH_SITE, cfg.ARM_JOINTS, PLAN_MARGIN)
        cell.nominal_body_pos = cell.model.body_pos.copy()
        check_gripper_calibration(cell)
        measure_open_grip(cell)
        side = R14.replay(cell, src["study"], "clean", job)
        setup = side["settings"]["setup_check"]
        rec = {"cell": cell, "tape": side["tape"], "memory": side["memory"], "row": side["row"],
               "record": side["record"], "check": {k: v for k, v in side["check"].items()
                                                   if k in ("status", "diffs", "fields_compared", "error")},
               "setup_check": setup, "seed_base": side["settings"]["seed_base"], "fills": None, "rep": side}
        rec["matched"] = bool(side["check"].get("matched")) and setup.get("status") == "matched"
    else:
        import t040_record as REC
        rep = REC.replay(str(run), src["item"], "clean", job, scratch=str(out / "_cell_item"))
        rec = {"cell": REC.STATE["cell"], "tape": rep["tape"], "memory": rep["memory"], "row": rep["row"],
               "record": rep["record"], "check": {k: v for k, v in rep["check"].items()
                                                  if k in ("status", "diffs", "fields_compared", "error")},
               "setup_check": rep["setup_check"], "seed_base": rep["seed_base"], "fills": rep["fills"],
               "matched": rep["matched"], "rep": rep}
    rec.update(source=source, job=job, run=str(src["run"]), code_expected=src["code"], code_head=git_head())
    return rec


def transfer_windows(rec):
    """Per transfer: (item body name, first pre_pick, last release) from the memory log."""
    out = []
    for t in rec["row"]["transfers"]:
        rs = [r for r in rec["memory"] if r.get("tube") == t["tube"]]
        pre = [r["t"] for r in rs if r["checkpoint"] == "pre_pick"]
        rel = [r["t"] for r in rs if r["checkpoint"] == "release"]
        out.append((t["tube"], min(pre) if pre else None, max(rel) if rel else None))
    return out


def phase_runs(rec, a=None, b=None):
    tape, runs, prev = rec["tape"], [], object()
    for t, p in zip(tape.t, tape.phase):
        if (a is not None and t < a) or (b is not None and t > b):
            continue
        if p != prev:
            runs.append([p, t, t])
        runs[-1][2] = t
        prev = p
    return runs


def resolve_start(rec, start):
    """A time anchor: ("job", s) the tape's first state + s; ("end", s) its last state + s (a hold: the state stays
    the job's end state); ("phase", k, name, s) the first start of phase `name` in transfer k + s; ("phase_end", k,
    name, s) the last end of that phase in transfer k + s; ("event", k, checkpoint, s) transfer k's first memory
    record of that checkpoint + s."""
    tape = rec["tape"]
    if start[0] == "job":
        return tape.t[0] + start[1]
    if start[0] == "end":
        return tape.t[-1] + start[1]
    tw = transfer_windows(rec)
    k = start[1]
    a = tw[k][1]
    b = tw[k + 1][1] if k + 1 < len(tw) and tw[k + 1][1] is not None else tape.t[-1]
    if start[0] in ("phase", "phase_end"):
        runs = [r for r in phase_runs(rec, a, b) if r[0] == start[2]]
        if not runs:
            raise KeyError(f"no phase {start[2]!r} in transfer {k}")
        return (runs[0][1] if start[0] == "phase" else runs[-1][2]) + start[3]
    if start[0] == "event":
        ts = [r["t"] for r in rec["memory"] if r.get("tube") == tw[k][0] and r["checkpoint"] == start[2]]
        return min(ts) + start[3]
    raise ValueError(start)


def state_index(tape, t):
    return min(max(bisect.bisect_right(tape.t, t + 1e-9) - 1, 0), len(tape.t) - 1)


# --- the camera path --------------------------------------------------------------------------------------------------
def body_point(cell, body_pos, body_quat, qpos, body, kind):
    """A point of a body in the replayed state (MuJoCo kinematics): "cap" the centre of its cap geom (or its highest
    geom), else the body's origin."""
    import mujoco
    m = cell.model
    d = mujoco.MjData(m)
    save = m.body_pos.copy(), m.body_quat.copy()
    try:
        m.body_pos[:], m.body_quat[:] = body_pos, body_quat
        d.qpos[:] = qpos
        mujoco.mj_kinematics(m, d)
        if kind != "cap":
            return d.xpos[body].copy()
        gs = [g for g in range(m.ngeom) if m.geom_bodyid[g] == body]
        caps = [g for g in gs if "cap" in (m.geom(g).name or "")]
        g = caps[0] if caps else max(gs, key=lambda g: m.geom_pos[g][2])
        return d.geom_xpos[g].copy()
    finally:
        m.body_pos[:], m.body_quat[:] = save


def target_track(rec, spec, times, idx):
    """The camera's aim point per output frame."""
    cell, tape = rec["cell"], rec["tape"]
    m = cell.model
    kind = spec[0]
    if kind == "point":
        return np.tile(np.asarray(spec[1], float), (len(times), 1))
    if kind == "racks":
        bp, _ = tape.pose_at(times[0])
        c = np.mean([bp[m.body(n).id] for n in spec[1]], axis=0)
        return np.tile([c[0], c[1], spec[2]], (len(times), 1))
    if kind in ("cap", "item"):
        # the cap of transfer k's item: where it stands at the shot's start ("start"), where it is at the end of
        # the transfer's window ("end": seated), or followed frame by frame ("track"); dz added to its height
        name, _, rel = transfer_windows(rec)[spec[1]]
        mode = spec[2] if len(spec) > 2 else "start"
        dz = spec[3] if len(spec) > 3 else 0.0
        b = cell.tube_body[name]
        if mode == "track":
            P = []
            for t, j in zip(times, idx):
                bp, bq = tape.pose_at(t)
                P.append(body_point(cell, bp, bq, tape.qpos[j], b, "cap"))
            P = np.array(P)
            alpha = 1 - math.exp(-(1.0 / FPS) / 0.12)
            for k2 in range(1, len(P)):
                P[k2] = P[k2 - 1] + alpha * (P[k2] - P[k2 - 1])
            for k2 in range(len(P) - 2, -1, -1):
                P[k2] = P[k2 + 1] + alpha * (P[k2] - P[k2 + 1])
        else:
            t = times[0] if mode == "start" else min(rel + 0.5, tape.t[-1])
            bp, bq = tape.pose_at(t)
            P = np.tile(body_point(cell, bp, bq, tape.qpos[state_index(tape, t)], b, "cap"), (len(times), 1))
        P[:, 2] += dz
        return P
    if kind == "pinch":
        lead, drop = spec[1], spec[2]
        P = np.array([tape.pinch[state_index(tape, t + lead)] for t in times], float)
        P[:, 2] -= drop
        alpha = 1 - math.exp(-(1.0 / FPS) / 0.25)        # smoothed both ways, so no lag
        for k in range(1, len(P)):
            P[k] = P[k - 1] + alpha * (P[k] - P[k - 1])
        for k in range(len(P) - 2, -1, -1):
            P[k] = P[k + 1] + alpha * (P[k] - P[k + 1])
        return P
    raise ValueError(spec)


TABLE_XY, CAM_FLOOR_Z = 0.80, 0.035      # the table's half width (cell_config.TABLE_HALF) and the lowest camera height


def camera_path(rec, shot, times, idx):
    cam = shot["cam"]
    N = len(times)
    T1 = target_track(rec, cam["target"], times, idx)
    T2 = target_track(rec, cam["target2"], times, idx) if "target2" in cam else T1
    F2 = target_track(rec, cam["focus2"], times, idx) if "focus2" in cam else None
    pos, mat, fovy, focus = np.zeros((N, 3)), np.zeros((N, 3, 3)), np.zeros(N), np.zeros(N)
    rows, out_from = [], (0.0, 0.0)
    if cam["target"][0] in ("cap", "item"):    # the holder the target item stands in at the shot's start
        name = transfer_windows(rec)[cam["target"][1]][0]
        bp, _ = rec["tape"].pose_at(times[0])
        out_from = bp[rec["cell"].model.body(name[len("tube_"):].rsplit("_", 2)[0]).id][:2]
    for n in range(N):
        u = ease(n / max(N - 1, 1), cam.get("ease", "linear"))
        v = interp_keys(cam["keys"], u)
        w = v.get("tmix", 0.0)
        tgt = (1 - w) * T1[n] + w * T2[n]
        if "az" in v:
            az = v["az"]
        elif "az_out" in v:        # from the holder's centre out through the target: no item between camera and target
            az = math.degrees(math.atan2(T1[0][1] - out_from[1], T1[0][0] - out_from[0])) + v["az_out"]
        else:
            az = math.degrees(math.atan2(T1[0][1], T1[0][0])) + v["az_rel"]
        a, e = math.radians(az), math.radians(v["el"])
        p = tgt + v["dist"] * np.array([math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)])
        if abs(p[0]) < TABLE_XY + 0.05 and abs(p[1]) < TABLE_XY + 0.05:
            p[2] = max(p[2], CAM_FLOOR_Z)      # a bench-level camera stays above the table top (z = 0)
        pos[n], mat[n], fovy[n] = p, look_mat(p, tgt), v["fovy"]
        fm = v.get("fmix", 0.0) if F2 is not None else 0.0   # rack focus: the focus point moves from focus2 to the aim
        focus[n] = float(np.linalg.norm(p - ((1 - fm) * tgt + fm * (F2[n] if F2 is not None else tgt))))
        rows.append(v)
    return pos, mat, fovy, focus


# --- prepare ----------------------------------------------------------------------------------------------------------
def prepare(out, names, size):
    shots = {n: SHOTS[n] for n in names}
    sources = {(s["source"], s["job"]) for s in shots.values()}
    if len(sources) != 1 or any(s.get("kind") == "ai" for s in shots.values()):
        sys.exit("prepare: shots of one source job only, and no AI shot (use `ai`)")
    source, job = sources.pop()
    t0 = time.perf_counter()
    rec = replay(source, job, out)
    print(f"replay {source} job {job}: record {rec['check']['status']}, setup {rec['setup_check']['status']}, "
          f"{time.perf_counter() - t0:.1f} s", flush=True)
    if not rec["matched"]:
        print("replay does not match its record or setup: nothing prepared", json.dumps(rec["check"], default=str)[:800])
        for n in names:
            d = out / "shots" / n
            d.mkdir(parents=True, exist_ok=True)
            (d / "prep.json").write_text(json.dumps({"shot": n, "ok": False, "replay": summary(rec)}, indent=1,
                                                    default=str))
        return 1
    import t014_render_compare as R14
    cell = rec["cell"]
    chain_end = {}        # transfer -> (last simulated time shown, its frame step)
    for n, shot in shots.items():
        d = out / "shots" / n
        d.mkdir(parents=True, exist_ok=True)
        tape = rec["tape"]
        t_start = resolve_start(rec, shot["start"])
        speed = shot["speed"]
        if shot.get("chain"):      # one frame step after the previous shot of the transfer: no simulated time skipped
            if shot.get("transfer") not in chain_end:
                sys.exit(f"{n}: chained to a previous shot of transfer {shot.get('transfer')}; prepare them together")
            last, step = chain_end[shot["transfer"]]
            t_start = last + step
        if "end" in shot:          # the shot runs from its start to this anchor, continuous with the next shot
            N = max(1, round((resolve_start(rec, shot["end"]) - t_start) / speed * FPS))
        else:
            N = round(shot["video_s"] * FPS)
        # owner (19 Dec): no time-lapse; real time, or slower in close-ups only
        if speed > 1.0 or (speed < 1.0 and not shot.get("close_up")):
            sys.exit(f"{n}: speed {speed}: real time, or slower only in a close-up")
        times = [t_start + k * speed / FPS for k in range(N)]
        if shot.get("hold"):       # an end-state shot: the job's last state, held (nothing moves; the camera does)
            times = [min(t, tape.t[-1]) for t in times]
        if times[-1] > tape.t[-1] + 1e-9 or times[0] < tape.t[0] - 1e-9:
            sys.exit(f"{n}: window {times[0]:.3f}-{times[-1]:.3f} s outside the tape {tape.t[0]:.3f}-{tape.t[-1]:.3f}")
        if shot.get("transfer") is not None:
            chain_end[shot["transfer"]] = (times[-1], speed / FPS)
        idx = [state_index(tape, t) for t in times]
        states = [(tape.pose_at(t), tape.qpos[j], None, None) for t, j in zip(times, idx)]
        if src_cell(shot) == "tube":
            scene = R14.export_scene(cell, d / "_scene")
        else:
            import t040_render as R40
            scene = R40.export_item_scene(cell, rec["rep"], d / "_scene")
        poses = d / "poses.npz"
        R14.export_poses(cell, scene, states, poses)
        P = dict(np.load(poses))
        cpos, cmat, cfov, cfoc = camera_path(rec, shot, times, idx)
        P.update(closeup_pos=cpos.astype(np.float32), closeup_mat=cmat.astype(np.float32),
                 closeup_fovy=cfov.astype(np.float32), closeup_dist=cfoc.astype(np.float32))
        np.savez_compressed(poses, **P)
        worst, at = 0.0, None
        for k, j in enumerate(idx):
            for name, tl in tilts(cell, tape.qpos[j]).items():
                if tl > worst:
                    worst, at = tl, [k, name]
        info = {"shot": n, "ok": True, "why": shot["why"], "source": source, "run": rec["run"], "job": job,
                "base": "t014" if src_cell(shot) == "tube" else "t040", "size": list(size),
                "frames": N, "fps": FPS, "video_s": round(N / FPS, 3), "speed": speed,
                "slow_motion": speed < 1.0, "close_up": bool(shot.get("close_up")), "hold": bool(shot.get("hold")),
                "transfer": shot.get("transfer"), "item": shot.get("item_type"),
                "sim_window_s": [round(times[0], 4), round(times[-1], 4)], "start": list(shot["start"]),
                "camera": {"keys": shot["cam"]["keys"], "target": list(map(str, shot["cam"]["target"])),
                           "target2": list(map(str, shot["cam"].get("target2", ()))), "ease": shot["cam"].get("ease"),
                           "first_pos": cpos[0].round(4).tolist(), "last_pos": cpos[-1].round(4).tolist(),
                           "first_dir": (-cmat[0][:, 2]).round(4).tolist(), "last_dir": (-cmat[-1][:, 2]).round(4).tolist(),
                           "lowest_z": round(float(cpos[:, 2].min()), 4),
                           "focus_m": [round(float(cfoc.min()), 4), round(float(cfoc.max()), 4)]},
                "chained": bool(shot.get("chain")), "frame_step_s": round(speed / FPS, 5),
                "fstop": shot["fstop"], "samples": shot["samples"], "motion_blur_shutter_frames": MBLUR,
                "look": "film",
                "upright": {"limit_deg": UPRIGHT_DEG, "worst_tilt_deg": round(worst, 3), "at": at,
                            "ok": worst <= UPRIGHT_DEG},
                "replay": summary(rec), "poses_sha256": sha(poses)}
        (d / "prep.json").write_text(json.dumps(info, indent=1, default=float))
        print(f"  {n}: {N} frames, sim {times[0]:.3f}-{times[-1]:.3f} s at {speed}x, worst tilt {worst:.2f} deg",
              flush=True)
    return 0


def src_cell(shot):
    return SOURCES[shot["source"]]["cell"]


def summary(rec):
    r = rec["record"] or {}
    ts = r.get("transfers", [])
    return {"source": rec["source"], "run": rec["run"], "job": rec["job"], "seed_base": rec["seed_base"],
            "record": rec["check"].get("status"), "setup": rec["setup_check"].get("status"),
            "matched": rec["matched"], "fields_compared": rec["check"].get("fields_compared"),
            "diffs": rec["check"].get("diffs"), "setup_diffs": rec["setup_check"].get("diffs"),
            "transfers": len(ts), "outcomes": sorted({str(t.get("outcome")) for t in ts}),
            "code_expected": rec["code_expected"], "code_head": rec["code_head"]}


# --- render (Blender, one process, memory gate) -----------------------------------------------------------------------
def render(out, name, size, samples=None, frames=None):
    d = out / "shots" / name
    info = json.loads((d / "prep.json").read_text())
    if not info.get("ok") or not info["replay"]["matched"]:
        sys.exit(f"{name}: not prepared or replay not matched: not rendered")
    N = info["frames"]
    a, b = (int(v) for v in frames.split(":")) if frames else (0, N)
    fdir = d / "frames"
    fdir.mkdir(exist_ok=True)
    samples = samples or info["samples"]
    timing = []
    while True:
        todo = [k for k in range(a, b) if not (fdir / f"f{k:05d}.jpg").exists()]
        if not todo:
            break
        a0 = todo[0]
        b0 = next((k for k in range(a0, b) if (fdir / f"f{k:05d}.jpg").exists()), b)
        while mem_free() < MEM_START:
            print(f"  waiting: free memory {mem_free()} % < {MEM_START} %", flush=True)
            time.sleep(30)
        cmd = ["nice", "-n", "10", BLENDER, "-b", "--factory-startup", "--python", str(ROOT / "tools" / "t053_blender.py"),
               "--", str(d / "_scene"), str(d / "poses.npz"), str(fdir), "--base", info["base"], "--view", "closeup",
               "--size", "x".join(map(str, size)), "--frames", f"{a0}:{b0}", "--samples", str(samples),
               "--fstop", str(info["fstop"]), "--mblur", str(MBLUR)]
        log = open(fdir / f"log_{a0}_{b0}.txt", "w")
        started = time.perf_counter()
        p = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT)
        stopped, low = False, 100
        while p.poll() is None:
            time.sleep(5)
            f = mem_free()
            low = min(low, f)
            if f < MEM_STOP:
                print(f"  free memory {f} % < {MEM_STOP} %: stopping my render (pid {p.pid})", flush=True)
                p.terminate()
                try:
                    p.wait(20)
                except subprocess.TimeoutExpired:
                    p.kill()
                stopped = True
        log.close()
        wall = time.perf_counter() - started
        tf = fdir / f"timing_{a0}_{b0}.json"
        timing.append({"frames": [a0, b0], "wall_s": round(wall, 1), "stopped_for_memory": stopped,
                       "lowest_free_memory_pct": low, **(json.loads(tf.read_text()) if tf.exists() else {})})
        print(f"  {name}: frames {a0}:{b0} {'stopped' if stopped else 'done'} in {wall:.0f} s, lowest free memory "
              f"{low} %", flush=True)
        if stopped:
            time.sleep(60)
        elif not tf.exists():
            sys.exit(f"Blender failed: {(fdir / f'log_{a0}_{b0}.txt').read_text()[-1500:]}")
    prev = json.loads((d / "render.json").read_text()) if (d / "render.json").exists() else {"runs": []}
    prev["runs"] += [{"size": list(size), "samples": samples, "timing": timing}]
    (d / "render.json").write_text(json.dumps(prev, indent=1))
    return 0


# --- the camera / AI shot ---------------------------------------------------------------------------------------------
GEOM_KEYS = ("body_parentid", "body_mass", "jnt_type", "geom_type", "geom_size", "geom_pos", "geom_quat", "geom_bodyid",
             "geom_rgba", "geom_group")


def ai_state(out, name):
    """Step 1 of the AI shot, run on the source run's own code (T040 section 3): replay the job, check it, and save the
    shown state (joint positions, body poses) and the replayed model's geometry for step 2's model check."""
    shot = SHOTS[name]
    d = out / "shots" / name
    d.mkdir(parents=True, exist_ok=True)
    rec = replay(shot["source"], shot["job"], out)
    print(f"replay {shot['source']} job {shot['job']}: record {rec['check']['status']}, setup "
          f"{rec['setup_check']['status']}", flush=True)
    info = {"shot": name, "kind": "ai", "why": shot["why"], "source": shot["source"], "run": rec["run"],
            "job": shot["job"], "replay": summary(rec)}
    if not rec["matched"]:
        (d / "state.json").write_text(json.dumps({**info, "ok": False}, indent=1, default=str))
        return 1
    tape = rec["tape"]
    t = resolve_start(rec, shot["start"])
    j = state_index(tape, t)
    bp, bq = tape.pose_at(t)
    m = rec["cell"].model
    np.savez_compressed(d / "state.npz", qpos=tape.qpos[j], body_pos=bp, body_quat=bq,
                        **{f"model_{k}": getattr(m, k) for k in GEOM_KEYS})
    worst = max(tilts(rec["cell"], tape.qpos[j]).values())
    mode = None
    if SOURCES[shot["source"]]["cell"] == "item":
        import t040_record as REC
        mode = REC.STATE.get("mode")
    info.update(ok=True, sim_t=round(t, 4), state_index=j, layout_mode=mode,
                upright={"limit_deg": UPRIGHT_DEG, "worst_tilt_deg": round(worst, 3), "ok": worst <= UPRIGHT_DEG},
                state_sha256=sha(d / "state.npz"))
    (d / "state.json").write_text(json.dumps(info, indent=1, default=float))
    print(f"  {name}: state at {t:.3f} s saved (worst tilt {worst:.2f} deg)", flush=True)
    return 0


def ai_shot(out, name, size):
    """Step 2 of the AI shot, on this branch's code (the agent v5 and the D455 model as on main): the item cell built
    as the run's tool builds it, plus the overhead D455; its geometry must equal the replayed model's (step 1); the
    replayed state set; the two D455 frames; the agent's look; its labels drawn."""
    shot = SHOTS[name]
    d = out / "shots" / name
    info = json.loads((d / "state.json").read_text())
    if not info.get("ok") or not info["replay"]["matched"]:
        sys.exit(f"{name}: replay not matched: no AI shot")
    S = np.load(d / "state.npz")
    import mujoco
    import camera_stream as cs
    import cell_config as cfg
    import agent_id_v5 as A5
    # The cell built as the run's tool builds it (item cell: t040_record.cell_for; tube cell: t014's GravCell), with
    # both D455 cameras on (cell_config.D455_OVERHEAD_ENABLED, D455_CORNER_ENABLED; the item cell has the corner one
    # on already). A camera has no body, mass or contact; the geometry (GEOM_KEYS) must equal the replayed model's,
    # else no frame is made.
    cfg.D455_OVERHEAD_ENABLED = cfg.D455_CORNER_ENABLED = True
    if SOURCES[shot["source"]]["cell"] == "item":
        import t040_record as REC
        cell, _ = REC.cell_for(str(RUNS_ROOT / SOURCES[shot["source"]]["run"]), str(out / "_cell_cam"))
    else:
        from t003_grasp_check import GravCell
        (out / "_cell_cam").mkdir(parents=True, exist_ok=True)
        cell = GravCell(out / "_cell_cam")
    cfg.D455_OVERHEAD_ENABLED = cfg.D455_CORNER_ENABLED = False
    m = cell.model
    same = {k: bool(getattr(m, k).shape == S[f"model_{k}"].shape and np.array_equal(getattr(m, k), S[f"model_{k}"]))
            for k in GEOM_KEYS}
    same.update(nq=bool(m.nq == len(S["qpos"])), nbody=bool(m.nbody == len(S["body_pos"])),
                d455_overhead=mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, "d455_overhead") >= 0,
                d455_corner=mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, "d455_corner") >= 0)
    if not all(same.values()):
        sys.exit(f"the camera model differs from the replayed model: {same}")
    dd = mujoco.MjData(m)
    m.body_pos[:], m.body_quat[:] = S["body_pos"], S["body_quat"]
    dd.qpos[:] = S["qpos"]
    mujoco.mj_forward(m, dd)
    # the two D455 frames, through sim/camera_stream.py (noise "d455"), as T037's scenes take them (latency 0: a
    # frame of this state), and the agent's look on them, as tools/t037_eval.py runs it (views: overhead first)
    specs = [cs.d455_overhead_spec(latency_s=0.0), cs.d455_second_spec(latency_s=0.0)]
    stream = cs.CameraStream(m, specs, seed=shot["noise_seed"])
    try:
        frames = {f.camera: f for f in stream.poll(dd)}
    finally:
        stream.close()
    robot = A5.RobotMask(m)
    q = robot.joint_reading(dd)
    views = []
    for s in specs:
        cal = A5.CameraCalib.from_mount(s.pos, s.target, s.fovy_deg, s.size, s.roll_deg)
        views.append({"name": s.name, "calib": cal, "depth": frames[s.name].depth, "rgb": frames[s.name].rgb,
                      "mask": robot.mask(cal, q)})
    import torch
    torch.set_num_threads(A5.TORCH_THREADS)
    agent = A5.IdentificationAgentV5()
    report = agent.look(views)
    view = next(v for v in views if v["name"] == shot["camera"])
    labels, others = [], []
    for o in report["objects"]:
        c = o["class"]
        ok = c in CLASS_TEXT and o["conf"] >= A5.CONF_MIN and not o.get("out_of_place") and "gate" not in o
        if not ok:
            if c != "none":
                others.append({k: o.get(k) for k in ("kind", "centre", "class", "conf", "out_of_place", "reason",
                                                    "gate", "rack_type", "slot")})
            continue
        rt = A5.RACK_TYPES[o["rack_type"]] if o["kind"] == "slot" else None
        top = A5.expected_top(o, rt)
        u, v = view["calib"].project([o["centre"][0], o["centre"][1], top])
        labels.append({"class": c, "text": CLASS_TEXT[c], "conf": round(o["conf"], 4), "kind": o["kind"],
                       "rack": o.get("rack"), "rack_type": o.get("rack_type"), "slot": o.get("slot"),
                       "centre": [round(float(x), 4) for x in o["centre"][:2]], "top_m": round(top, 4),
                       "px": [round(float(u), 1), round(float(v), 1)]})
    # truth, for this report only (was each label right?): the nearest item's type and distance
    truth = []
    for lab in labels:
        nm, b = min(cell.tube_body.items(), key=lambda kv: np.hypot(*(dd.xpos[kv[1]][:2] - lab["centre"])))
        rack = nm[len("tube_"):].rsplit("_", 2)[0]
        tt = cfg.RACKS[rack][0].tube
        truth.append({"text": lab["text"], "nearest_item": nm, "item_type": getattr(tt, "item", tt).name,
                      "dist_mm": round(1000 * float(np.hypot(*(dd.xpos[b][:2] - lab["centre"]))), 1)})
    # every item of the cell, by holder, with its visible pixels in each D455 (segmentation render of the same state;
    # report only): which items the agent labelled, which it did not, and whether those were in view
    seen = {}
    for s in specs:
        r = mujoco.Renderer(m, height=s.size[1], width=s.size[0])
        try:
            r.enable_segmentation_rendering()
            r.update_scene(dd, camera=s.name)
            seg = r.render()[..., 0]
        finally:
            r.close()
        ids, n = np.unique(m.geom_bodyid[seg[seg >= 0]], return_counts=True)
        seen[s.name] = dict(zip(ids.tolist(), n.tolist()))
    labelled = {t["nearest_item"] for t in truth if t["dist_mm"] < 10}
    items = [{"item": nm, "holder": nm[len("tube_"):].rsplit("_", 2)[0], "labelled": nm in labelled,
              "visible_px": {c: int(seen[c].get(b, 0)) for c in seen}} for nm, b in cell.tube_body.items()]
    items_in_view = len(items)
    frames_out = draw_ai(d, shot, view, labels, size)
    info.update(camera=shot["camera"], noise="d455", noise_seed=shot["noise_seed"], frames=len(frames_out), fps=FPS,
                video_s=round(len(frames_out) / FPS, 3), speed=None, model_check=same, code_head=git_head(),
                agent={"module": "supervisor/agent_id_v5.py", "checkpoint": str(A5.CHECKPOINT.name),
                       "sha256": sha(A5.CHECKPOINT), "timing_s": report["timing_s"],
                       "holders": [{k: r.get(k) for k in ("type", "centre", "yaw", "checked", "orientation")}
                                   for r in report["racks"]],
                       "proposal_counts": report["proposal_counts"], "notifications": report["notifications"],
                       "unchecked_holders": report["unchecked_racks"]},
                items_in_cell=items_in_view, items=items, labels=labels, not_labelled=others, label_truth=truth,
                on_screen=sorted({lab["text"] for lab in labels}))
    (d / "prep.json").write_text(json.dumps(info, indent=1, default=float))
    np.savez_compressed(d / "views.npz", **{f"{v['name']}_rgb": v["rgb"] for v in views},
                        **{f"{v['name']}_depth": v["depth"] for v in views})
    counts = ", ".join(f"{k} {sum(x['text'] == k for x in labels)}" for k in info["on_screen"])
    print(f"  {name}: {len(labels)} labels ({counts}), {len(others)} reported objects not labelled, {items_in_view} items in "
          f"the cell, {sum(not i['labelled'] for i in items)} of them without a label; {len(frames_out)} frames", flush=True)
    return 0


def font(px):
    from PIL import ImageFont
    for p in ("/System/Library/Fonts/HelveticaNeue.ttc", "/System/Library/Fonts/Helvetica.ttc"):
        if Path(p).exists():
            try:
                return ImageFont.truetype(p, px, index=0)
            except OSError:
                pass
    return ImageFont.load_default(size=px)


def draw_ai(d, shot, view, labels, size):
    """The shot's frames (22 Dec revision: no depth view): the D455's own colour frame, a slow push-in, the agent's
    labels fading in early: a ring on every labelled item, one tag per group of the same class in one holder (the
    group's items all carry that label), a tag per free object."""
    from PIL import Image, ImageDraw, ImageFilter
    W, H = size
    rgb = view["rgb"].astype(np.float32) / 255.0
    h0, w0 = rgb.shape[:2]
    sx = W / w0
    groups = {}
    for lab in labels:
        key = (lab["rack"], lab["class"]) if lab["kind"] == "slot" else ("free", id(lab))
        groups.setdefault(key, []).append(lab)
    N = round(shot["video_s"] * FPS)
    fdir = d / "frames"
    if fdir.exists():
        shutil.rmtree(fdir)
    fdir.mkdir(parents=True)
    f_tag = font(round(22 * W / 1920))
    zoom0, zoom1 = 1.12, 1.28
    centre = np.mean([lab["px"] for lab in labels], axis=0) if labels else np.array([w0 / 2, h0 / 2])
    paths = []
    for n in range(N):
        s = n / FPS
        lab_a = smoothstep(min(max((s - 0.3) / 0.45, 0.0), 1.0))        # labels fade in, 0.3 to 0.75 s
        img = rgb
        base = Image.fromarray((np.clip(img, 0, 1) * 255).astype(np.uint8)).resize((W, H), Image.LANCZOS)
        over = Image.new("RGBA", (W, H), (0, 0, 0, 0))
        if lab_a > 0:
            dr = ImageDraw.Draw(over)
            for (key, labs) in groups.items():
                col = CLASS_RGB[labs[0]["class"]]
                for lab in labs:
                    x, y = lab["px"][0] * sx, lab["px"][1] * sx
                    r = 7 * W / 1920
                    dr.ellipse([x - r, y - r, x + r, y + r], outline=(*col, int(235 * lab_a)), width=max(2, round(2.5 * W / 1920)))
                xs = [lab["px"][0] * sx for lab in labs]
                ys = [lab["px"][1] * sx for lab in labs]
                ax, ay = float(np.mean(xs)), float(min(ys))
                tx, ty = ax, ay - 46 * W / 1920
                text = labs[0]["text"]
                bb = dr.textbbox((0, 0), text, font=f_tag)
                tw, th = bb[2] - bb[0], bb[3] - bb[1]
                pad = 10 * W / 1920
                box = [tx - tw / 2 - pad, ty - th / 2 - pad * 0.8, tx + tw / 2 + pad, ty + th / 2 + pad * 0.8]
                dr.line([(ax, ay - 8 * W / 1920), (tx, box[3])], fill=(*col, int(220 * lab_a)), width=2)
                dr.rounded_rectangle(box, radius=6 * W / 1920, fill=(12, 14, 18, int(170 * lab_a)),
                                     outline=(*col, int(235 * lab_a)), width=2)
                dr.text((tx - tw / 2 - bb[0], ty - th / 2 - bb[1]), text, font=f_tag, fill=(245, 246, 248, int(255 * lab_a)))
        frame = Image.alpha_composite(base.convert("RGBA"), over).convert("RGB")
        z = zoom0 + (zoom1 - zoom0) * smoothstep(n / max(N - 1, 1))
        cx, cy = centre[0] * sx * 0.8 + W / 2 * 0.2, centre[1] * sx * 0.8 + H / 2 * 0.2
        cw, ch = W / z, H / z
        x0, y0 = min(max(cx - cw / 2, 0), W - cw), min(max(cy - ch / 2, 0), H - ch)
        frame = frame.resize((W, H), Image.LANCZOS, box=(x0, y0, x0 + cw, y0 + ch))
        p = fdir / f"f{n:05d}.jpg"
        frame.save(p, quality=95)
        paths.append(p)
    return paths


# --- cut, encode, checks, manifest ------------------------------------------------------------------------------------
def vignette(W, H, k):
    y, x = np.mgrid[0:H, 0:W].astype(np.float32)
    r = np.hypot((x - W / 2) / (W / 2), (y - H / 2) / (H / 2)) / math.sqrt(2)
    return (1 - k * smoothstep(np.clip((r - 0.35) / 0.65, 0, 1)))[..., None]


def mp4_text_check(path):
    """Strings in the file's metadata boxes (moov/udta/meta): none of BANNED, and no title."""
    data = Path(path).read_bytes()
    hits = {w: data.count(w.encode()) for w in ("Blender", "\x4dAS", "Without", "Simulation")}
    moov = data.find(b"moov")
    meta = data[moov:] if moov >= 0 else b""
    strings = sorted({s.decode() for s in re.findall(rb"[ -~]{6,}", meta[:200000])})[:40]
    return {"banned_bytes_found": {k: v for k, v in hits.items() if v}, "has_title": b"\xa9nam" in meta,
            "metadata_strings": strings}


FADE_IN_S, FADE_OUT_S = 0.3, 1.2       # the film's only transitions besides hard cuts: from and to black


def continuity(shots, infos):
    """The shots of one transfer follow each other in simulated time with no gap and no overlap: the next shot starts
    within one frame step of the previous shot's last frame."""
    out = []
    for (a, ia), (b, ib) in zip(zip(shots, infos), zip(shots[1:], infos[1:])):
        if ia.get("transfer") is None or ia.get("source") != ib.get("source") or ia.get("transfer") != ib.get("transfer"):
            continue
        gap = ib["sim_window_s"][0] - ia["sim_window_s"][1]
        step = ia.get("frame_step_s", 1.0 / FPS)       # the previous shot's own frame step (slow motion: smaller)
        out.append({"from": a, "to": b, "gap_s": round(gap, 4), "frame_step_s": round(step, 4),
                    "ok": abs(gap - step) <= 1e-3})
    return out


def angle_changes(shots, infos):
    """At every cut between two rendered shots, the angle between the outgoing and the incoming viewing directions
    (degrees): no two consecutive shots from the same side (at least ANGLE_MIN_DEG). The AI shot is the D455's own
    frame, not a film camera: the cuts beside it are listed as not applicable."""
    out = []
    for (a, ia), (b, ib) in zip(zip(shots, infos), zip(shots[1:], infos[1:])):
        if ia.get("kind") == "ai" or ib.get("kind") == "ai":
            out.append({"from": a, "to": b, "angle_deg": None, "ok": True, "note": "AI shot (camera image)"})
            continue
        u, v = np.array(ia["camera"]["last_dir"]), np.array(ib["camera"]["first_dir"])
        ang = math.degrees(math.acos(max(-1.0, min(1.0, float(u @ v) / (np.linalg.norm(u) * np.linalg.norm(v))))))
        out.append({"from": a, "to": b, "angle_deg": round(ang, 1), "ok": ang >= ANGLE_MIN_DEG})
    return out


def cut(out, name, shots, bitrate, stills):
    from PIL import Image
    if shots == ["film"]:
        shots = [FILM[k] if isinstance(FILM[k], str) else k for k in FILM_ORDER]
    infos = []
    for s in shots:
        info = json.loads((out / "shots" / s / "prep.json").read_text())
        if not info.get("ok") or not info["replay"]["matched"]:
            sys.exit(f"{s}: replay not matched: not cut")
        if not info["upright"]["ok"]:
            sys.exit(f"{s}: an item leans over {UPRIGHT_DEG} deg: not cut")
        infos.append(info)
    fdir = out / f"_cut_{name}"
    if fdir.exists():
        shutil.rmtree(fdir)
    fdir.mkdir(parents=True)
    vig = None
    n, cuts = 0, []
    stills = Path(stills) if stills else None
    if stills:
        stills.mkdir(parents=True, exist_ok=True)
    for s, info in zip(shots, infos):
        src = out / "shots" / s / "frames"
        files = [src / f"f{k:05d}.jpg" for k in range(info["frames"])]
        missing = [f.name for f in files if not f.exists()]
        if missing:
            sys.exit(f"{s}: {len(missing)} frames not rendered")
        k0 = n
        total = sum(i["frames"] for i in infos)
        film_still = s in FILM_STILLS or FILM.get("f_ai") == s and "f_ai" in FILM_STILLS
        for k, f in enumerate(files):
            img = np.asarray(Image.open(f).convert("RGB"), dtype=np.float32)
            if vig is None:
                vig = vignette(img.shape[1], img.shape[0], GRADE["vignette"])
            if info.get("kind") != "ai":
                img = img * vig
            pil = Image.fromarray(np.clip(img, 0, 255).astype(np.uint8))
            if stills and (film_still or len(shots) <= 3) and \
                    k == info["frames"] // 2 + (info["frames"] // 6 if info.get("kind") == "ai" else 0):
                p = stills / f"{name}_{s}.png"
                pil.save(p)
            fade = min(1.0, (n + 1) / (FADE_IN_S * FPS), (total - n) / (FADE_OUT_S * FPS)) if len(shots) > 3 else 1.0
            if fade < 1.0:
                pil = Image.fromarray(np.clip(np.asarray(pil, dtype=np.float32) * fade, 0, 255).astype(np.uint8))
            pil.save(fdir / f"f{n:05d}.jpg", quality=95)
            n += 1
        cuts.append({"shot": s, "film_frames": [k0, n - 1], "film_s": [round(k0 / FPS, 3), round(n / FPS, 3)]})
    mp4 = out / f"{name}.mp4"
    r = subprocess.run(["nice", "-n", "10", BLENDER, "-b", "--factory-startup", "--python",
                        str(ROOT / "tools" / "encode_video.py"), "--", str(fdir), str(mp4), str(FPS), "MEDIUM",
                        str(bitrate)], capture_output=True, text=True)
    if not mp4.exists():
        sys.exit("encoding failed: " + (r.stdout + r.stderr)[-800:])
    on_screen = sorted({t for i in infos for t in i.get("on_screen", [])})
    allowed = set(CLASS_TEXT.values())
    manifest = {
        "task": "T053", "evidence": "development render (D36): a check, never evidence",
        "film": mp4.name, "bytes": mp4.stat().st_size, "sha256": sha(mp4), "size": list(Image.open(sorted(fdir.glob("f*.jpg"))[0]).size), "fps": FPS,
        "frames": n, "video_s": round(n / FPS, 3), "bitrate_kbps": bitrate, "grade": GRADE,
        "motion_blur_shutter_frames": MBLUR, "code_head": git_head(),
        "shots": [{**c, **{k: i.get(k) for k in ("why", "source", "run", "job", "transfer", "item", "hold",
                                                  "sim_window_s", "sim_t", "speed",
                                                  "slow_motion", "close_up", "fstop", "samples", "camera", "upright",
                                                  "replay", "noise", "noise_seed", "on_screen", "labels",
                                                  "not_labelled", "label_truth", "agent", "model_check")}}
                  for c, i in zip(cuts, infos)],
        "checks": {
            "replays_matched": all(i["replay"]["matched"] for i in infos),
            "upright_ok": all(i["upright"]["ok"] for i in infos),
            "worst_tilt_deg": max(i["upright"]["worst_tilt_deg"] for i in infos),
            "under_limit_mb": mp4.stat().st_size < LIMIT_MB * 1e6,
            "slow_motion_only_in_close_ups": all(i.get("speed") is None or i["speed"] >= 1.0 or i.get("close_up")
                                                 for i in infos),
            "no_speed_up": all(i.get("speed") is None or i["speed"] <= 1.0 for i in infos),
            "transfers_continuous": continuity(shots, infos),
            "transfers_continuous_ok": all(c["ok"] for c in continuity(shots, infos)),
            "angle_changes": angle_changes(shots, infos),
            "angle_changes_ok": all(c["ok"] for c in angle_changes(shots, infos)),
            "on_screen_text": on_screen,
            "only_agent_labels": set(on_screen) <= allowed,
            "banned_on_screen": [w for w in BANNED for t in on_screen if w in t],
            "file_metadata": mp4_text_check(mp4)}}
    if stills:
        manifest["stills"] = [{"file": str(p), "bytes": p.stat().st_size, "sha256": sha(p)}
                              for p in sorted(stills.glob(f"{name}_*.png"))]
    (out / f"{name}_film_manifest.json").write_text(json.dumps(manifest, indent=1, default=float))
    shutil.rmtree(fdir)
    print(f"{mp4}: {n} frames, {n / FPS:.2f} s, {mp4.stat().st_size / 1e6:.2f} MB; checks "
          f"{json.dumps(manifest['checks'], default=str)[:600]}", flush=True)
    return 0


def probe(out, source, job):
    rec = replay(source, int(job), out)
    print(json.dumps(summary(rec), default=str)[:800])
    tape = rec["tape"]
    for t in (tape.t[0], tape.t[-1] - 4.0, tape.t[-1] - 2.0, tape.t[-1]):
        print(f"pinch at {t:.3f} s: {np.round(tape.pinch[state_index(tape, t)], 3).tolist()} phase "
              f"{tape.phase[state_index(tape, t)]}")
    for k, (tube, a, b) in enumerate(transfer_windows(rec)):
        print(f"transfer {k}: {tube} {a} -> {b}")
        if k < 3:
            for p, t0, t1 in phase_runs(rec, a, b):
                print(f"   {p:16s} {t0:8.3f} {t1:8.3f}")
    return 0


def main():
    args = sys.argv[1:]
    size = tuple(int(v) for v in opt(args, "--size", "1920x1080").split("x"))
    samples = opt(args, "--samples")
    frames = opt(args, "--frames")
    bitrate = int(opt(args, "--bitrate", BITRATE_KBPS))
    shots = opt(args, "--shots")
    stills = opt(args, "--stills")
    if not args:
        sys.exit(__doc__)
    cmd = args[0]
    if cmd == "list":
        for k, s in SHOTS.items():
            print(f"{k:12s} {s['source']:16s} job {s['job']} {s.get('video_s', 'to anchor')} s  {s['why']}")
        return 0
    out = Path(args[1]).resolve()
    out.mkdir(parents=True, exist_ok=True)
    if cmd == "probe":
        return probe(out, args[2], args[3])
    if cmd == "prepare":
        names = args[2].split(",")
        if names[0].startswith("source="):          # every film shot of one source, in film order
            src = names[0].split("=", 1)[1]
            names = [k for k in FILM_ORDER if isinstance(FILM[k], dict) and FILM[k]["source"] == src]
        return prepare(out, names, size)
    if cmd == "render":
        names = [k for k in FILM_ORDER if isinstance(FILM[k], dict)] if args[2] == "film" else args[2].split(",")
        for n in names:
            render(out, n, size, int(samples) if samples else None, frames)
        return 0
    if cmd == "ai-state":
        return ai_state(out, args[2])
    if cmd == "ai":
        return ai_shot(out, args[2], size)
    if cmd == "cut":
        return cut(out, args[2], shots.split(","), bitrate, stills)
    sys.exit(__doc__)


if __name__ == "__main__":
    sys.exit(main())
