"""T008 registered study: the supervised cell on 300 clean transfers and 250 randomised fault cases.

Usage:
  .venv/bin/python tools/t008_study.py <run directory> [--study T008|T008b|T008c|T012|T013|T013b|T013b-off|T011] [--graded-slip] [--seed-base N] [--clean-jobs N] [--per-fault N]
  T028 (registered, only --shard K/N and --batch B/M allowed): --study AI | AI-V2 | AI-moved | AI-parity
  development flags: [--carry-low] [--low-route] [--fast] [--breakdown] [--grip-put-back]
A registered run uses its study's seed base (STUDIES) and the default sizes: 25 clean jobs of 12 transfers (300)
and 50 cases per fault type (250). Protocols: benchmark/protocols/T008-protocol.md and T008b-protocol.md.
T008b changes (after the T008 review): a clean job stops after an operator call (the remaining transfers are
"not_attempted"), and the supervisor fixes in vision, fusion, recovery, the cell camera and the grasp aim.
T012 runs the T008c cases (same seed base) with the supervisor off (protocol T012-protocol.md).
Development checks must use a different --seed-base, so no study case is seen before the run.

Every case gets its own random generator, seeded from (seed base, kind, index), and records its
drawn conditions, so any case can be replayed alone. Results are appended to cases.jsonl as each
case finishes; summary.json is written at the end. An exception inside a case is recorded as that
case's error and the study goes on.

Randomised conditions (every job, clean or faulted), drawn per job:
  tube play      each tube's xy start position: uniform within +-1.0 mm of its slot centre
  rack offsets   each rack: uniform within +-1.0 mm in x and y (under the 1.5 mm correction deadband)
  fill           each tube's liquid fill: empty, half or full, uniform (mass changed; visuals unchanged)
  friction       tube surface friction: nominal x uniform [0.6, 1.0]
Clean jobs: 12 tubes drawn without replacement from the 36, in random order, each to the same slot
of its destination rack. Fault cases: one transfer of a random tube, with one fault:
  missing     the tube is removed before the job; then one follow-up transfer of another tube
  slip_lift   friction 0 on the tube and pads for a window of uniform [0.1, 0.6] s,
              starting uniform [0, 0.3] s after the lift starts
  slip_carry  the same window, starting uniform [0, 0.5] s after the carry starts
  blocked     another tube from the same source rack placed in the destination slot (+-1.0 mm play);
              then one follow-up transfer
  shifted     the transfer's source or destination rack moved 2 to 6 mm in a random direction
              (the job-start correction should measure and apply it)
Simulator ground truth is used only to inject the conditions and to score.
"""
import hashlib
import json
import math
import sys
import time
import traceback
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "sim"), str(ROOT / "controller"), str(ROOT / "supervisor"), str(ROOT / "tools")]

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

import cell_config as cfg  # noqa: E402
import arm_control  # noqa: E402
import t005_gates_check as t5  # noqa: E402
import t007_recovery_check as t7  # noqa: E402
import transfer as tr  # noqa: E402
import fusion  # noqa: E402
import vision  # noqa: E402
import agent_id  # noqa: E402
import recovery  # noqa: E402
from planner import Planner  # noqa: E402
from t002_cell_check import check_gripper_calibration  # noqa: E402
from t003_grasp_check import GravCell, PLAN_MARGIN, measure_open_grip  # noqa: E402
from t004_transfer_check import NEIGHBOUR_MOVE_MM  # noqa: E402
from cell import slot_xy  # noqa: E402

SEED_BASE = 20261208
STUDIES = {"T008": 20261208, "T008b": 20261209, "T008c": 20261210,   # registered seed base per study
           "T012": 20261210, "T013": 20261211, "T013b": 20261212,
           "T013b-off": 20261212, "T011": 20261213, "T011-off": 20261213,
           "T016-15": 20261214, "T016-50": 20261215,                          # (protocols in benchmark/protocols)
           # T022 (D52, D53): version 2; seed bases registered in benchmark/protocols/T023-protocol.md
           "V2": 20261216, "V2-off": 20261216, "V2-15": 20261217, "V2-50": 20261218,
           # T028 (D57, D61): the AI agent study; seed bases registered in benchmark/protocols/T028-protocol.md
           "AI": 20261219, "AI-V2": 20261219, "AI-moved": 20261220, "AI-parity": 20261216}
# T011: the T013b configuration (all T013b switches below) with the fast execution (D26, STUDY_FAST).
# T012: the T008c cases (same seed base, so the same draws) with the supervisor off: every check runs and is
# recorded ("would_act"), but none acts, and the camera's audit reaches no one.
STUDY_SUPERVISED = {"T012": False, "T013b-off": False}
# T013b-off: all 550 T013b cases (same seed base and controller) with the supervisor off, as T012 was for
# T008c: the without-and-with comparison of the current version, and the T014 videos' "without" side.
STUDY_FAULTS = {}          # per study, the fault kinds to run (default: all FAULTS); case draws do not depend on it
STUDY_CLEAN_JOBS = {}      # per study, the number of clean jobs (default: CLEAN_JOBS)
# D43 robustness test: per-size clean jobs. A study may draw its clean jobs from one source rack only, with its
# own job size and no fault cases (T016-15: 100 jobs of 10 tubes from r15_src, T016-50: the same from r50_src).
STUDY_CLEAN_SOURCE = {}    # per study, the only source rack clean jobs draw from (default: all source racks)
STUDY_CLEAN_PER_JOB = {}   # per study, transfers per clean job (default: CLEAN_PER_JOB)
STUDY_PER_FAULT = {}       # per study, fault cases per kind (default: PER_FAULT)
CLEAN_SOURCE = None
STUDY_CARRY_LOW = {"T013": True, "T013b": True, "T013b-off": True, "T011": True}       # studies with the T013 slip rescue (carry low, then re-seat); development: --carry-low
STUDY_SETTLE_TO_REST = {"T013": True, "T013b": True, "T013b-off": True, "T011": True}  # studies that score a fault case only after every tube has come to rest (T008c review)
STUDY_LOW_ROUTE = {"T013b": True, "T013b-off": True, "T011": True}     # studies with the T013b low route for a carried tube; development: --low-route
STUDY_RESEAT_AIM_MAX_MM = {"T013b": 6.0, "T011": 6.0}  # studies where a re-seat aims at the measured cap up to this offset (T013b)
STUDY_SINK_FORCE_CHECK = {"T013b": True, "T013b-off": True, "T011": True}  # the release sink stops on resistance (T013b)
STUDY_SEATED_EUCLID = {"T013b": True, "T013b-off": True, "T011": True} # studies whose seated check measures the centre offset as a distance (T013b)
STUDY_FAST = {"T011": True}   # studies with the T011 fast execution (D26); development: --fast
BREAKDOWN = False             # development (--breakdown): per-transfer time breakdown and signal extremes in cases.jsonl
SETTLE_TO_REST = False
REST_SPEED_M_S, REST_SPIN_RAD_S, REST_MAX_S = 0.005, 0.2, 3.0
SUPERVISED = True          # set from the study in main()
CLEAN_JOBS, CLEAN_PER_JOB = 25, 12
PER_FAULT = 50
FAULTS = ("missing", "slip_lift", "slip_carry", "blocked", "shifted")
KIND_ID = {"clean": 0, **{f: i + 1 for i, f in enumerate(FAULTS)}}
# T022 (D53): "rack moved during a job" replaces "shifted" in version 2's fault study. It is a job of its own
# (run_moved_case), outside FAULTS, so the final version's job lists and draws are unchanged.
KIND_ID["moved"] = len(FAULTS) + 1
for _s in ("V2", "V2-off"):
    STUDY_FAULTS[_s] = ("missing", "slip_lift", "slip_carry", "blocked", "moved")
MOVED_MIX = ("r15_dst", "r15_dst", "r50_dst", "r50_dst", "source")   # by case index modulo 5; "source" alternates
MOVED_YAWS_DEG = (0.0, 90.0, 180.0)
MOVED_YAW_NOISE_DEG = 5.0
MOVED_AREA = ((-0.62, -0.20), (0.10, 0.62))   # x and y ranges of the drawn centre: the free -x, +y quarter of the table
MOVED_CLEAR_M = 0.05        # the moved rack's footprint stays this far from every other rack's
MOVED_BASE_CLEAR_M = 0.25   # and every corner this far from the arm base axis
MOVED_IMAGE_MARGIN_PX = 10  # and every corner inside the overhead camera's image by this
MOVED_HALF_SPAN = 2         # the move comes after n/2 - 2 to n/2 + 2 placements (n: the source rack's tubes)
MOVED_TRIES = 400
PAIRS = {"r15_src": "r15_dst", "r50_src": "r50_dst"}
TUBE_PLAY_M = 0.0010
RACK_JITTER_M = 0.0010
FRICTION_SCALE = (0.6, 1.0)
SLIP_WINDOW_S = (0.1, 0.6)
SLIP_ONSET_S = {"slip_lift": (0.0, 0.3), "slip_carry": (0.0, 0.5)}
# D39 graded weak grip: per slip case, tube/pad friction and gripper force limit are scaled for the window, each
# drawn log-uniformly from these ranges (fixed in the study's protocol before its run). Off: the zero-friction slip.
STUDY_SLIP_GRADED = {"T013b": True, "T013b-off": True, "T011": True}
STUDY_GRIP_FORCE_CHECK = {"T013b": True, "T013b-off": True, "T011": True}
STUDY_GRIP_PUT_BACK = {"T011": True}   # T011 phase 4: a weak grip in the lift puts the tube back; development: --grip-put-back   # D40: the supervisor watches the gripper force
# The final version (D46): the T011 fault study with the checks off on the same cases (T011-off), and the robustness
# test (D42, D43) of 1000 x 15 mL and 1000 x 50 mL clean transfers with the checks on, all with every T011 switch.
for _s in ("T011-off", "T016-15", "T016-50"):
    for _d in (STUDY_CARRY_LOW, STUDY_SETTLE_TO_REST, STUDY_LOW_ROUTE, STUDY_RESEAT_AIM_MAX_MM, STUDY_SINK_FORCE_CHECK,
               STUDY_SEATED_EUCLID, STUDY_FAST, STUDY_SLIP_GRADED, STUDY_GRIP_FORCE_CHECK, STUDY_GRIP_PUT_BACK):
        if "T011" in _d:
            _d[_s] = _d["T011"]
STUDY_SUPERVISED["T011-off"] = False
# T022 (D52, D53): version 2 = every T011 switch plus the V2 switches (STUDY_V2): the tilt check, the re-look before an
# unaimed grasp, and the moved-rack detection and re-localisation. Without them the final version runs unchanged.
STUDY_V2 = {}
for _s in ("V2", "V2-off", "V2-15", "V2-50"):
    for _d in (STUDY_CARRY_LOW, STUDY_SETTLE_TO_REST, STUDY_LOW_ROUTE, STUDY_RESEAT_AIM_MAX_MM, STUDY_SINK_FORCE_CHECK,
               STUDY_SEATED_EUCLID, STUDY_FAST, STUDY_SLIP_GRADED, STUDY_GRIP_FORCE_CHECK, STUDY_GRIP_PUT_BACK):
        if "T011" in _d:
            _d[_s] = _d["T011"]
    STUDY_V2[_s] = True
STUDY_SUPERVISED["V2-off"] = False
for _s, _src in (("T016-15", "r15_src"), ("T016-50", "r50_src"), ("V2-15", "r15_src"), ("V2-50", "r50_src")):
    STUDY_CLEAN_SOURCE[_s], STUDY_CLEAN_PER_JOB[_s], STUDY_CLEAN_JOBS[_s], STUDY_PER_FAULT[_s] = _src, 10, 100, 0
# T028: version 2 with the AI agent and marked racks (STUDY_AGENT). AI: 10 clean jobs with the agent; AI-V2: the same
# jobs with version 2 (S3); AI-moved: moved-rack jobs, the cases chosen by a screen of the draws only, in draw order
# up to 3000 (STUDY_MOVED_SCREEN: the first 12 half-turn-ambiguous and the first 8 unambiguous indices); AI-parity: the version 2
# smoke set on T023's V2 seed base (1 clean job, 1 case of each fault), compared with the T023 V2 records (S2).
# A registered T028 run refuses any change of seeds, sizes or cases (REFUSE_CHANGES).
STUDY_AGENT = {"AI": True, "AI-moved": True}
STUDY_MOVED_SCREEN = {"AI-moved": (3000, 12, 8)}    # amendment 1 (1cbdb38): screen up to 3000 draws, in draw order
REFUSE_CHANGES = ("AI", "AI-V2", "AI-moved", "AI-parity")
for _s in ("AI", "AI-V2", "AI-moved", "AI-parity"):
    for _d in (STUDY_CARRY_LOW, STUDY_SETTLE_TO_REST, STUDY_LOW_ROUTE, STUDY_RESEAT_AIM_MAX_MM, STUDY_SINK_FORCE_CHECK,
               STUDY_SEATED_EUCLID, STUDY_FAST, STUDY_SLIP_GRADED, STUDY_GRIP_FORCE_CHECK, STUDY_GRIP_PUT_BACK):
        if "T011" in _d:
            _d[_s] = _d["T011"]
    STUDY_V2[_s] = True
for _s in ("AI", "AI-V2"):
    STUDY_CLEAN_JOBS[_s], STUDY_PER_FAULT[_s], STUDY_FAULTS[_s] = 10, 0, ()
STUDY_CLEAN_JOBS["AI-moved"], STUDY_FAULTS["AI-moved"] = 0, ("moved",)
STUDY_PER_FAULT["AI-moved"] = STUDY_MOVED_SCREEN["AI-moved"][0]   # the draws screened; only the chosen cases run
STUDY_CLEAN_JOBS["AI-parity"], STUDY_PER_FAULT["AI-parity"] = 1, 1
STUDY_FAULTS["AI-parity"] = STUDY_FAULTS["V2"]
SLIP_GRADED = False
SLIP_FRICTION_RANGE = (0.10, 0.50)
SLIP_GRIP_RANGE = (0.02, 0.20)
SHIFT_MM = (2.0, 6.0)


def rng_for(seed_base, kind, index):
    return np.random.default_rng([seed_base, KIND_ID[kind], index])


def all_tubes():
    out = []
    for src in PAIRS:
        rt = cfg.RACKS[src][0]
        out += [(src, (i, j)) for i in range(rt.nx) for j in range(rt.ny)]
    return out


class Conditions:
    """Draws and applies one job's randomised conditions; restores the shared model afterwards."""

    def __init__(self, cell, rng):
        self.cell, m = cell, cell.model
        self.rack_jitter = {r: [float(x) for x in rng.uniform(-RACK_JITTER_M, RACK_JITTER_M, 2)] for r in cfg.RACKS}
        self.tube_play = {n: [float(x) for x in rng.uniform(-TUBE_PLAY_M, TUBE_PLAY_M, 2)] for n in cell.tube_body}
        self.fill = {n: float(rng.choice([0.0, 0.5, 1.0])) for n in cell.tube_body}
        self.friction_scale = float(rng.uniform(*FRICTION_SCALE))
        self.saved = (m.body_mass.copy(), m.body_inertia.copy(), m.geom_friction.copy())

    def record(self):
        return {"rack_jitter_m": self.rack_jitter, "friction_scale": round(self.friction_scale, 4),
                "fill_counts": {f: sum(v == f for v in self.fill.values()) for f in (0.0, 0.5, 1.0)}}

    def apply(self, job, extra_shift=None):
        """Called right after the job is created, before job.start()."""
        c, m, d = self.cell, self.cell.model, job.d
        shifts = {r: np.array(v) for r, v in self.rack_jitter.items()}
        if extra_shift:
            shifts[extra_shift[0]] = shifts[extra_shift[0]] + np.array(extra_shift[1])
        m.body_pos[:] = c.nominal_body_pos
        for rack, dxy in shifts.items():
            m.body_pos[m.body(rack).id, :2] += dxy
        for n, b in c.tube_body.items():
            rack = n[len("tube_"):].rsplit("_", 2)[0]
            a = m.jnt_qposadr[m.body_jntadr[b]]
            d.qpos[a:a + 2] += shifts[rack] + np.array(self.tube_play[n])
            rt = cfg.RACKS[rack][0]
            new_mass = rt.tube.shell_mass + rt.tube.liquid_mass(self.fill[n])
            ratio = new_mass / self.saved[0][b]
            m.body_mass[b] = new_mass
            m.body_inertia[b] = self.saved[1][b] * ratio
            for g in range(m.ngeom):
                if m.geom_bodyid[g] == b:
                    m.geom_friction[g, 0] = self.saved[2][g, 0] * self.friction_scale
        job.true_shift = {r: (float(v[0]), float(v[1])) for r, v in shifts.items()}
        mujoco.mj_forward(m, d)
        # The job's own slip injection saves and restores friction from the current values.

    def restore(self):
        m = self.cell.model
        m.body_mass[:], m.body_inertia[:], m.geom_friction[:] = self.saved
        m.body_pos[:] = self.cell.nominal_body_pos


def new_job(cell, cond, extra_shift=None):
    job = t7.Job(cell, True, SUPERVISED)
    cond.apply(job, extra_shift)
    return job


def classify(kind, res, follow=None):
    """Outcome class from the supervisor's outcome and the simulator's truth (scoring only).
    completed       the job did the right thing (placed seated where it said, or skipped a truly empty slot)
    flagged         a tube was placed unseated, and the camera audit reported it (operator informed)
    safe_stop       the operator was called, with no robot contact
    returned_reported  (V2, D59) Destination Not Empty: the tube stands seated back in its source slot and the
                    operator was notified; the job went on
    silent_failure  the cell reported success but the truth disagrees
    unsafe          robot contact, or a neighbour moved more than 2 mm"""
    if res["robot_contact_steps"] > 0 or res.get("max_neighbour_move_mm", 0) > NEIGHBOUR_MOVE_MM:
        return "unsafe"
    out = res["outcome"] or ""
    if t7.V2_BLOCKED_STOP and "returned_to_source" in (res.get("actions") or []):
        # D59 (amended), Destination Not Empty: the tube was returned to its source slot. Notified (the camera saw it
        # seated): returned_reported if it truly stands seated there, else silent_failure. Not confirmed: the
        # operator was called, a safe stop. The truth is used for scoring only.
        if "operator_notified" in res["actions"]:
            cls = "returned_reported" if res.get("returned_seated") else "silent_failure"
        else:
            cls = "safe_stop"
        if cls != "silent_failure" and follow is not None and not follow.get("ok"):
            return "silent_failure" if follow.get("outcome", "").startswith("placed") else "safe_stop"
        return cls
    if out.startswith("operator called"):
        return "safe_stop"
    if out.startswith("skipped"):
        ok = kind == "missing"                      # the tube was truly absent only in this fault
        if follow is not None and not follow.get("ok"):
            return "silent_failure" if follow.get("outcome", "").startswith("placed") else "safe_stop"
        return "completed" if ok else "silent_failure"
    if out.startswith("placed"):
        if res.get("seated"):
            if follow is not None and not follow.get("ok"):
                return "silent_failure" if follow.get("outcome", "").startswith("placed") else "safe_stop"
            return "completed"
        if SUPERVISED and res.get("audit_placed") not in (None, "seated"):
            return "flagged"         # with the supervisor off, the camera's report reaches no one
        return "silent_failure"
    return "silent_failure"


def audit_after(job, res, q):
    """Final park-and-look, so every placed tube gets the camera's verdict."""
    if res["outcome"] == "operator called":        # the operator has the arm
        return
    try:
        job.park(q, "final")
    except Exception as exc:  # noqa: BLE001
        res["final_error"] = f"{type(exc).__name__}: {exc}"
        return
    if res.get("placed_at"):
        key = f"{res['placed_at'][0]} {res['placed_at'][1][0]} {res['placed_at'][1][1]}"
        res["audit_placed"] = job.audit.get(key, {}).get("state")


def would_act(job):
    """Checks that tripped or would have stopped the transfer, whether or not they acted."""
    return job.ignored + [f"{g} ({ph})" for g, ph in job.ex.tripped if job.supervised is False]


def slim(res):
    keep = ("tube", "outcome", "actions", "placed_at", "seated", "seat_xy_err_mm", "seat_z_err_mm", "tilt_deg",
            "robot_contact_steps", "max_neighbour_move_mm", "cycle_s", "audit_placed", "final_error", "would_act",
            "rest_wait_s", "robot_cycle_s", "returned_seat_xy_err_mm", "returned_seat_z_err_mm", "returned_seated"
            ) + (("breakdown",) if BREAKDOWN else ())
    out = {k: res.get(k) for k in keep if k in res}
    out["checkpoints"] = [{k: v for k, v in s.items() if k in ("checkpoint", "action", "next", "gap_mm",
                                                               "pinch_above_grasp_m", "phase", "yaw", "stop_s")}
                          for s in res.get("steps", []) if s["checkpoint"] not in ("pre_pick", "grasp", "release")]
    return out


def offset_record(job, offsets):
    """Measured rack offsets against the true ones (scoring only)."""
    out = {}
    for rack, v in offsets.items():
        true = [round(x * 1000, 2) for x in job.true_shift.get(rack, (0.0, 0.0))]
        meas = v.get("offset_mm")
        err = round(float(np.hypot(meas[0] - true[0], meas[1] - true[1])), 2) if meas else None
        out[rack] = {"true_mm": true, "measured_mm": meas, "error_mm": err, "verdict": v["verdict"],
                     "applied": v["applied"]}
    return out


DISPLAY = {"blocked": "Destination Not Empty"}     # D59 (amended): the V2 display name; the fault key stays "blocked"


def not_transferred(rows):
    """D59 (amended): the end-of-job list of tubes not transferred, with the reason the operator was given."""
    return [{"tube": r["tube"], "reason": r["outcome"].split(": ", 1)[1]} for r in rows
            if (r.get("outcome") or "").startswith("operator notified")]


def agent_record(job):
    """T024 (development flag --agent): what the AI agent reported in this job. Nothing without the flag."""
    return {"agent_reports": job.agent_reports} if t7.AGENT_ID else {}


def rack_check_record(job):
    """T022: the rack checks of a job (none should find a moved rack in a clean job): the lowest share of the grid
    found among checks with a verdict, the number of "moved" and "hidden" verdicts, and of re-localisations."""
    seen = [c["share"] for c in job.rack_checks if c["verdict"] != "hidden"]
    return {"rack_check_min_share": min(seen) if seen else None,
            "rack_moved_detections": sum(c["verdict"] == "moved" for c in job.rack_checks),
            "rack_checks_hidden": sum(c["verdict"] == "hidden" for c in job.rack_checks),
            "rack_checks_n": len(job.rack_checks), "relocations_n": len(job.relocations)}


def run_clean_job(cell, seed_base, index):
    rng = rng_for(seed_base, "clean", index)
    cond = Conditions(cell, rng)
    tubes = [t for t in all_tubes() if CLEAN_SOURCE is None or t[0] == CLEAN_SOURCE]
    picks = [tubes[k] for k in rng.choice(len(tubes), CLEAN_PER_JOB, replace=False)]
    job = new_job(cell, cond)
    rows = []
    try:
        q, offsets = job.start()
        stopped = False
        for src, slot in picks:
            if stopped:      # the operator has the cell: a real job waits here (T008 review, cause 2)
                rows.append({"tube": f"tube_{src}_{slot[0]}_{slot[1]}", "outcome": "not attempted: job stopped",
                             "actions": [], "robot_contact_steps": 0, "not_attempted": True})
                continue
            before = {n: cell.tube_pos(job.d, n) for n in cell.tube_body}
            probe = breakdown_start(job)
            res, q = t7.transfer(job, src, PAIRS[src], slot, q)
            breakdown_end(job, res, probe)
            res["would_act"] = would_act(job)
            res["max_neighbour_move_mm"], _ = t7.neighbour_moves(job, before, {res["tube"]})
            rows.append(res)
            stopped = res["outcome"].startswith("operator called")
        if not stopped:
            try:
                job.park(q, "final")
            except Exception as exc:  # noqa: BLE001
                rows and rows[-1].setdefault("final_error", f"{type(exc).__name__}: {exc}")
        out = []
        for res in rows:
            if res.get("placed_at"):
                key = f"{res['placed_at'][0]} {res['placed_at'][1][0]} {res['placed_at'][1][1]}"
                res["audit_placed"] = job.audit.get(key, {}).get("state")
            r = slim(res)
            r["class"] = "not_attempted" if res.get("not_attempted") else classify("clean", res)
            r["false_stop"] = bool([a for a in res["actions"] if a != "relook"])   # D60: a re-look is no stop
            if t7.V2_RELOOK:
                r["relook"] = "relook" in res["actions"]
            out.append(r)
        return {"kind": "clean", "index": index, "conditions": cond.record(), "picks": [[s, list(p)] for s, p in picks],
                "corrections_applied": [k for k, v in offsets.items() if v["applied"]],
                "rack_offsets": offset_record(job, offsets),
                "memory_chain_ok": job.mem.verify(), "transfers": out, **agent_record(job),
                **({"not_transferred": not_transferred(rows)} if t7.V2_BLOCKED_STOP else {}),
                **({"tilt_truth": job.tilt_truth} if job.tilt_truth else {}),
                **(rack_check_record(job) if t7.V2_RACK else {})}
    finally:
        job.close()
        cond.restore()


def breakdown_start(job):
    """Development (--breakdown): start the per-transfer probes. Scoring and behaviour are unchanged."""
    if not BREAKDOWN:
        return None
    job.ex.trace = {}
    if not hasattr(job, "capture_wall"):
        job.capture_wall = 0.0
        cap = job.capture

        def timed(label):
            t0 = time.perf_counter()
            cap(label)
            job.capture_wall += time.perf_counter() - t0
        job.capture = timed
    return {"captures": job.captures, "capture_wall": job.capture_wall, "wall": time.perf_counter()}


def breakdown_end(job, res, probe):
    """Per-transfer time breakdown in simulated seconds: moving and settling per phase, gripper, the rest
    (the scoring settle at the end of every transfer). Camera captures and gate checks take no simulated time;
    their count and the wall time of the captures are recorded."""
    if probe is None:
        return
    timing = res.get("timing", {})
    phases = {ph: {"move_s": round(v["s"] - v.get("wait_s", 0.0), 3), "wait_s": v.get("wait_s", 0.0)}
              for ph, v in timing.items() if isinstance(v, dict) and "s" in v and ph not in ("close", "open")}
    grip = {ph: timing[ph]["s"] for ph in ("close", "open") if ph in timing}
    counted = sum(v["s"] for v in timing.values() if isinstance(v, dict) and "s" in v)
    res["breakdown"] = {"phases": phases, "gripper_s": grip, "other_s": round(res["cycle_s"] - counted, 3),
                        "captures": job.captures - probe["captures"],
                        "capture_wall_s": round(job.capture_wall - probe["capture_wall"], 3),
                        "checkpoints": sum(st["checkpoint"] in ("pre_pick", "grasp", "pre_place", "release")
                                           for st in res.get("steps", [])),
                        "chains": timing.get("_chains"), "trace": job.ex.trace,
                        "looks": looks(res), "grasp_gap_mm": grasp_gaps(res)}
    job.ex.trace = None


def looks(res):
    """The camera checkpoints of one transfer: image status, measured offset and cap height, fused state."""
    out = []
    for st in res.get("steps", []):
        if st["checkpoint"] in ("pre_pick", "pre_place", "pre_place_spare") and "image" in st:
            img = st["image"]
            out.append({"checkpoint": st["checkpoint"], "status": img.get("status"), "offset_mm": img.get("offset_mm"),
                        "cap_top_z": img.get("cap_top_z"), "cap_diam_mm": img.get("cap_diam_mm"),
                        "state": st["fused"]["state"], "decision": st["guard"]["decision"]})
    return out


def grasp_gaps(res):
    """Finger gap (mm) read at each grasp check of one transfer."""
    out = []
    for st in res.get("steps", []):
        if st["checkpoint"] == "grasp":
            try:
                out.append(float(st["fused"]["reasons"][0].split()[2]))
            except (KeyError, IndexError, ValueError):
                pass
    return out


def breakdown_summary(rows):
    """Mean breakdown over the clean transfers that completed."""
    tr_ = [t for r in rows if r.get("kind") == "clean" for t in r.get("transfers", [])
           if t.get("breakdown") and t.get("class") == "completed"]
    if not tr_:
        return None
    n = len(tr_)
    out = {"transfers": n, "cycle_s_mean": round(float(np.mean([t["cycle_s"] for t in tr_])), 3), "phases": {}}
    names = []
    for t in tr_:
        names += [ph for ph in t["breakdown"]["phases"] if ph not in names]
    for ph in names:
        out["phases"][ph] = {k: round(sum(t["breakdown"]["phases"].get(ph, {}).get(k, 0.0) for t in tr_) / n, 3)
                             for k in ("move_s", "wait_s")}
    for ph in ("close", "open"):
        out[f"{ph}_s"] = round(sum(t["breakdown"]["gripper_s"].get(ph, 0.0) for t in tr_) / n, 3)
    out["other_s"] = round(sum(t["breakdown"]["other_s"] for t in tr_) / n, 3)
    out["moving_s"] = round(sum(v["move_s"] for v in out["phases"].values()), 3)
    out["settling_s"] = round(sum(v["wait_s"] for v in out["phases"].values()), 3)
    out["captures_per_transfer"] = round(sum(t["breakdown"]["captures"] for t in tr_) / n, 2)
    out["capture_wall_s_per_transfer"] = round(sum(t["breakdown"]["capture_wall_s"] for t in tr_) / n, 3)
    out["checkpoints_per_transfer"] = round(sum(t["breakdown"]["checkpoints"] for t in tr_) / n, 2)
    eff = [v for t in tr_ for v in (t["breakdown"]["trace"].get("peak_effort_nm") or {}).values()]
    gaps = [g for t in tr_ for v in (t["breakdown"]["trace"].get("hold_gap_minus_cap_mm") or {}).values() for g in v]
    out["peak_lowering_effort_nm"] = round(max(eff), 2) if eff else None
    runs = [v for t in tr_ for v in (t["breakdown"]["trace"].get("effort_over_threshold_ms") or {}).values()]
    out["longest_effort_over_threshold_ms"] = max(runs) if runs else None
    out["hold_gap_minus_cap_mm"] = [round(min(gaps), 2), round(max(gaps), 2)] if gaps else None
    return out


def settle_to_rest(job):
    """Scoring only: let every tube come to rest (or REST_MAX_S pass) before the case is judged."""
    c, d, m = job.cell, job.d, job.cell.model
    waited = 0.0
    while waited < REST_MAX_S:
        moving = False
        for b in c.tube_body.values():
            v = d.qvel[m.jnt_dofadr[m.body_jntadr[b]]:][:6]
            if np.linalg.norm(v[:3]) > REST_SPEED_M_S or np.linalg.norm(v[3:]) > REST_SPIN_RAD_S:
                moving = True
                break
        if not moving:
            break
        job.ex.seconds(0.05)
        waited += 0.05
    return round(waited, 2)


def run_fault_case(cell, seed_base, kind, index):
    rng = rng_for(seed_base, kind, index)
    cond = Conditions(cell, rng)
    tubes = all_tubes()
    src, slot = tubes[rng.integers(len(tubes))]
    dst = PAIRS[src]
    name = f"tube_{src}_{slot[0]}_{slot[1]}"
    params, extra_shift = {}, None
    if kind == "shifted":
        rack = str(rng.choice([src, dst]))          # a rack this transfer uses
        mag, ang = float(rng.uniform(*SHIFT_MM)) / 1000, float(rng.uniform(0, 2 * math.pi))
        extra_shift = (rack, (mag * math.cos(ang), mag * math.sin(ang)))
        params = {"rack": rack, "shift_mm": [round(extra_shift[1][0] * 1000, 2), round(extra_shift[1][1] * 1000, 2)]}
    if kind in ("slip_lift", "slip_carry"):
        params = {"window_s": round(float(rng.uniform(*SLIP_WINDOW_S)), 3),
                  "onset_s": round(float(rng.uniform(*SLIP_ONSET_S[kind])), 3)}
        if SLIP_GRADED:
            logu = lambda lo, hi: float(math.exp(rng.uniform(math.log(lo), math.log(hi))))
            params["friction_scale"] = round(logu(*SLIP_FRICTION_RANGE), 4)
            params["grip_scale"] = round(logu(*SLIP_GRIP_RANGE), 4)
    rt = cfg.RACKS[src][0]
    others = [(i, j) for i in range(rt.nx) for j in range(rt.ny) if (i, j) != slot]
    follow_slot = others[rng.integers(len(others))] if kind in ("missing", "blocked") else None
    blocker = None
    if kind == "blocked":
        cand = [p for p in others if p != follow_slot]
        b = cand[rng.integers(len(cand))]
        blocker = f"tube_{src}_{b[0]}_{b[1]}"
        params = {"blocker": blocker, "play_m": [float(x) for x in rng.uniform(-TUBE_PLAY_M, TUBE_PLAY_M, 2)]}
    job = new_job(cell, cond, extra_shift)
    m, d = cell.model, job.d
    try:
        if kind == "missing":
            a = m.jnt_qposadr[m.body_jntadr[cell.tube_body[name]]]
            d.qpos[a:a + 7] = [-0.70, 0.70, 0.0, 1, 0, 0, 0]
        if kind == "blocked":
            a = m.jnt_qposadr[m.body_jntadr[cell.tube_body[blocker]]]
            seat = t7.true_seat(job, dst, slot)
            d.qpos[a:a + 7] = [seat[0] + params["play_m"][0], seat[1] + params["play_m"][1], seat[2], 1, 0, 0, 0]
        mujoco.mj_forward(m, d)
        q, offsets = job.start()
        if kind in ("slip_lift", "slip_carry"):
            arm_slip(job, kind, params)
        before = {n: cell.tube_pos(d, n) for n in cell.tube_body}
        probe = breakdown_start(job)
        res, q = t7.transfer(job, src, dst, slot, q, None)
        breakdown_end(job, res, probe)
        res["would_act"] = would_act(job)
        if SETTLE_TO_REST:
            res["rest_wait_s"] = settle_to_rest(job)
            res["tube_final_pos_m"] = np.round(cell.tube_pos(d, name), 4).tolist()
        res["max_neighbour_move_mm"], _ = t7.neighbour_moves(job, before, {res["tube"]})
        follow = None
        stop = (res["outcome"].startswith("operator called") if t7.V2_BLOCKED_STOP     # review fix: no follow-up
                else res["outcome"] == "operator called")                                # after any stop (V2)
        if follow_slot is not None and not stop:
            fname = f"tube_{src}_{follow_slot[0]}_{follow_slot[1]}"
            if fname != blocker:
                f, q = t7.transfer(job, src, dst, follow_slot, q)
                follow = {"tube": f["tube"], "outcome": f["outcome"], "seated": f.get("seated"),
                          "robot_contact_steps": f["robot_contact_steps"]}
                follow["ok"] = bool(f["outcome"].startswith("placed") and f.get("seated")
                                    and f["robot_contact_steps"] == 0)
        audit_after(job, res, q)
        if kind == "blocked":
            seat = t7.true_seat(job, dst, slot)
            res["blocker_move_mm"] = round(float(np.linalg.norm(cell.tube_pos(d, blocker)[:2] - seat[:2])) * 1000, 2)
        b = cell.tube_body[name]
        if kind != "missing":                       # where the faulted tube ended up (scoring only)
            zaxis = d.xmat[b].reshape(3, 3)[:, 2]
            res["tube_final"] = {"z_m": round(float(d.xpos[b][2]), 4),
                                 "tilt_deg": round(math.degrees(math.acos(min(1.0, abs(float(zaxis[2]))))), 1),
                                 "fallen": bool(math.degrees(math.acos(min(1.0, abs(float(zaxis[2]))))) > 20)}
        r = slim(res)
        r["tube_final"] = res.get("tube_final")
        r.update({"kind": kind, "index": index, "source": [src, list(slot)], "params": params,
                  "conditions": cond.record(), "follow_up": follow,
                  "corrections_applied": [k for k, v in offsets.items() if v["applied"]],
                  "rack_offsets": offset_record(job, offsets),
                  "fault_triggered": job.slip_log if kind.startswith("slip") else None,
                  "blocker_move_mm": res.get("blocker_move_mm"), "memory_chain_ok": job.mem.verify(),
                  **agent_record(job)})
        r["class"] = classify(kind, res, follow)
        if job.tilt_truth:                         # T022: the tilt checks' measurements against the truth (scoring)
            r["tilt_truth"] = job.tilt_truth
        if t7.V2_RACK:
            r.update(rack_check_record(job))
        if t7.V2_BLOCKED_STOP:                     # D59 (amended): the job's tubes not transferred, with reasons
            r["not_transferred"] = not_transferred([res])
        if kind == "shifted" and r["class"] == "completed" and extra_shift[0] not in r["corrections_applied"] \
                and extra_shift[0] in (src, dst):
            r["note"] = "completed without a correction of the shifted rack"
        return r
    finally:
        job.close()
        cond.restore()


def _rect(centre, yaw, size, grow=0.0):
    c, s_ = math.cos(yaw), math.sin(yaw)
    w, d = size[0] / 2 + grow, size[1] / 2 + grow
    return np.array([[centre[0] + c * x - s_ * y, centre[1] + s_ * x + c * y] for x, y in
                     ((-w, -d), (w, -d), (w, d), (-w, d))])


def _overlap(a, b):
    """Separating-axis test for two convex quadrilaterals."""
    for poly in (a, b):
        for k in range(4):
            e = poly[(k + 1) % 4] - poly[k]
            n = np.array([-e[1], e[0]])
            pa, pb = a @ n, b @ n
            if pa.max() < pb.min() or pb.max() < pa.min():
                return False
    return True


def moved_place_ok(cell, job, rack, centre, yaw):
    """The injector's rule for a moved rack's new pose (fixed in the protocol): clear of every other rack by
    MOVED_CLEAR_M and of the arm base, fully in the overhead camera's image, and every slot reachable by the arm
    with the fingers along a rack diagonal. Returns (ok, reason)."""
    rt = cfg.RACKS[rack][0]
    new = _rect(centre, yaw, rt.size_xy)
    for r, (rt2, c2, _) in cfg.RACKS.items():
        if r != rack and _overlap(_rect(centre, yaw, rt.size_xy, MOVED_CLEAR_M), _rect(c2, 0.0, rt2.size_xy)):
            return False, f"near {r}"
    if _overlap(_rect(centre, yaw, rt.size_xy, MOVED_CLEAR_M), _rect(cfg.RACKS[rack][1], 0.0, rt.size_xy)):
        return False, "near its old place"
    if min(np.hypot(*new.T)) < MOVED_BASE_CLEAR_M:
        return False, "near the arm base"
    cam = job.cam
    for x, y in new:
        u, v = cam.project([x, y, rt.grid_z])
        if not (MOVED_IMAGE_MARGIN_PX <= u < cam.w - MOVED_IMAGE_MARGIN_PX and MOVED_IMAGE_MARGIN_PX <= v < cam.h - MOVED_IMAGE_MARGIN_PX):
            return False, "outside the camera image"
    p = cell.planner
    ignore = set(cell.tube_body.values())
    q = np.array(cfg.HOME, float)
    for i in range(rt.nx):
        for j in range(rt.ny):
            lx, ly = slot_xy(rt, (0.0, 0.0), i, j)
            cap = np.array([centre[0] + math.cos(yaw) * lx - math.sin(yaw) * ly,
                            centre[1] + math.sin(yaw) * lx + math.cos(yaw) * ly,
                            rt.base_t + 0.0005 + rt.tube.length - rt.tube.cap_h / 2])
            for z in (0.0, tr.TRANSIT_Z - cap[2]):
                try:
                    q, _ = p.solve(cap + [0, 0, z], tr.down(tr.GRASP_YAW + yaw), q, None, ignore)
                except Exception:  # noqa: BLE001
                    return False, f"slot {i},{j} out of reach"
    return True, "ok"


def run_moved_case(cell, seed_base, index):
    """T022 (D53): a job that moves every tube of a source rack to its destination; after about half of them, an
    operator lifts one rack (with its tubes) and puts it down elsewhere on the table, turned by 0, 90 or 180 degrees
    plus noise, while the arm is away from it. The move is a rigid transform of the rack body and its tubes' free
    joints (simulator side, labelled; scoring code only)."""
    rng = rng_for(seed_base, "moved", index)
    cond = Conditions(cell, rng)
    variant = MOVED_MIX[index % len(MOVED_MIX)]
    if variant == "source":
        rack = ("r15_src", "r50_src")[(index // len(MOVED_MIX)) % 2]
        src = rack
    else:
        rack = variant
        src = {v: k for k, v in PAIRS.items()}[rack]
    rt = cfg.RACKS[src][0]
    slots = [(i, j) for i in range(rt.nx) for j in range(rt.ny)]
    order = [slots[k] for k in rng.permutation(len(slots))]
    n = len(order)
    after = int(rng.integers(n // 2 - MOVED_HALF_SPAN, n // 2 + MOVED_HALF_SPAN + 1))
    yaw_nom = float(rng.choice(MOVED_YAWS_DEG))
    yaw = math.radians(yaw_nom + float(rng.uniform(-MOVED_YAW_NOISE_DEG, MOVED_YAW_NOISE_DEG)))
    job = new_job(cell, cond)
    m, d = cell.model, job.d
    saved_quat = m.body_quat.copy()
    mujoco.mj_forward(m, d)
    job.cam.capture(d)          # the camera's fixed pose, for the image test of the drawn place (before job.start)
    centre, tries, why = None, 0, {}
    while tries < MOVED_TRIES:
        tries += 1
        cand = (float(rng.uniform(*MOVED_AREA[0])), float(rng.uniform(*MOVED_AREA[1])))
        ok, reason = moved_place_ok(cell, job, rack, cand, yaw)
        why[reason.split(" ")[0]] = why.get(reason.split(" ")[0], 0) + 1
        if ok:
            centre = cand
            break
    params = {"rack": rack, "source": src, "transfers": n, "move_after": after, "yaw_nominal_deg": yaw_nom,
              "yaw_deg": round(math.degrees(yaw), 3), "centre_m": [round(x, 4) for x in centre] if centre else None,
              "draw_tries": tries, "rejected": why}
    if centre is None:
        job.close()
        cond.restore()
        return {"kind": "moved", "index": index, "params": params, "error": "no valid place drawn"}
    rows, state = [], {"transfer": -1, "moved": False, "before": None, "check_at": None}
    trigger = ("descend", after) if rack != src else ("lower", after - 1)

    def do_move():
        bid = m.body(rack).id
        old = m.body_pos[bid, :2].copy()
        R = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
        m.body_pos[bid, :2] = centre
        qz = np.zeros(4)
        mujoco.mju_axisAngle2Quat(qz, np.array([0.0, 0.0, 1.0]), yaw)
        m.body_quat[bid] = qz
        w, dd = rt.size_xy
        moved = []
        for nme, b in cell.tube_body.items():
            a = m.jnt_qposadr[m.body_jntadr[b]]
            rel = d.qpos[a:a + 2] - old
            if abs(rel[0]) < w / 2 and abs(rel[1]) < dd / 2 and d.qpos[a + 2] < 0.05:
                d.qpos[a:a + 2] = np.asarray(centre) + R @ rel
                qn = np.zeros(4)
                mujoco.mju_mulQuat(qn, qz, d.qpos[a + 3:a + 7].copy())
                d.qpos[a + 3:a + 7] = qn
                d.qvel[m.jnt_dofadr[m.body_jntadr[b]]:][:6] = 0.0
                moved.append(nme)
                if state["before"] is not None and nme in state["before"]:
                    state["before"][nme] = d.qpos[a:a + 3].copy()      # the move is not a neighbour push
        mujoco.mj_forward(m, d)
        job.true_moved[rack] = (float(centre[0]), float(centre[1]), yaw)
        state.update(moved=True, tubes=moved, at=round(d.time, 3), check_at=d.time + 0.3,
                     after_move={nme: cell.tube_pos(d, nme) for nme in moved})

    def hook(phase):
        if not state["moved"] and (phase, state["transfer"]) == trigger:
            do_move()
    job.true_moved = {}
    job.ex.on_phase_start.append(hook)
    step = job.ex.step

    def step_check(k=1):
        for _ in range(k):
            step(1)
            if state["check_at"] is not None and d.time >= state["check_at"]:
                state["check_at"] = None
                disp = [float(np.linalg.norm(cell.tube_pos(d, nme) - pos)) * 1000 for nme, pos in state["after_move"].items()]
                tilt = [cell.tube_tilt_deg(d, nme) for nme in state["after_move"]]
                state["settle"] = {"tubes": len(disp), "max_move_mm": round(max(disp), 3) if disp else None,
                                   "max_tilt_deg": round(max(tilt), 2) if tilt else None}
                if state["before"] is not None:      # review fix: the moved rack's settling is not a neighbour push
                    for nme in state["after_move"]:
                        if nme in state["before"]:
                            state["before"][nme] = cell.tube_pos(d, nme)
    job.ex.step = step_check
    try:
        q, offsets = job.start()
        stopped = False
        for t_i, s_ in enumerate(order):
            state["transfer"] = t_i
            if stopped:
                rows.append({"tube": f"tube_{src}_{s_[0]}_{s_[1]}", "outcome": "not attempted: job stopped",
                             "actions": [], "robot_contact_steps": 0, "not_attempted": True})
                continue
            before = {nme: cell.tube_pos(d, nme) for nme in cell.tube_body}
            state["before"] = before
            res, q = t7.transfer(job, src, PAIRS[src], s_, q)
            res["would_act"] = would_act(job)
            res["max_neighbour_move_mm"], _ = t7.neighbour_moves(job, before, {res["tube"]})
            rows.append(res)
            stopped = res["outcome"].startswith("operator called")
            if not state["moved"] and t_i >= after:      # the trigger phase never came (an operator call): move now
                do_move()
        if not stopped:
            try:
                job.park(q, "final")
            except Exception as exc:  # noqa: BLE001
                rows and rows[-1].setdefault("final_error", f"{type(exc).__name__}: {exc}")
        out = []
        for res in rows:
            if res.get("placed_at"):
                key = f"{res['placed_at'][0]} {res['placed_at'][1][0]} {res['placed_at'][1][1]}"
                res["audit_placed"] = job.audit.get(key, {}).get("state")
            r = slim(res)
            r["class"] = "not_attempted" if res.get("not_attempted") else classify("clean", res)
            out.append(r)
        cls = [t["class"] for t in out]
        case_class = ("unsafe" if "unsafe" in cls else "silent_failure" if "silent_failure" in cls else
                      "flagged" if "flagged" in cls else "safe_stop" if "safe_stop" in cls else
                      "returned_reported" if "returned_reported" in cls else "completed")
        reloc = []
        for rec in job.relocations:                 # the re-localised pose against the truth (scoring only)
            tr_ = job.true_moved.get(rec["rack"])
            e = dict(rec)
            if tr_ is not None and rec.get("result") == "relocated":
                sr = rec["search"]
                e["centre_error_mm"] = round(float(np.hypot(sr["centre"][0] - tr_[0], sr["centre"][1] - tr_[1])) * 1000, 3)
                dy = (rec["yaw"] - tr_[2] + math.pi) % (2 * math.pi) - math.pi
                e["yaw_error_deg"] = round(math.degrees(dy), 3)
            reloc.append(e)
        placed = [t for t in out if t.get("seat_xy_err_mm") is not None]
        return {"kind": "moved", "index": index, "params": params, "conditions": cond.record(),
                "class": case_class, "transfers": out, "moved_at_s": state.get("at"),
                "move_settle": state.get("settle"), "relocations": reloc,
                "placed": len(placed), "seat_xy_err_mm_max": max((t["seat_xy_err_mm"] for t in placed), default=None),
                "robot_time_s": round(sum(t.get("robot_cycle_s") or t.get("cycle_s") or 0 for t in out), 3),
                "rack_checks": job.rack_checks if BREAKDOWN else None,
                "rack_check_min_share_present": min((c["share"] for c in job.rack_checks
                                                     if c["verdict"] != "hidden" and c["rack"] != rack), default=None),
                "memory_chain_ok": job.mem.verify(), **agent_record(job),
                **({"tilt_truth": job.tilt_truth} if job.tilt_truth else {})}
    finally:
        job.close()
        cond.restore()
        m.body_quat[:] = saved_quat


def arm_slip(job, kind, params):
    """Schedule the friction window: it opens `onset_s` after the lift (or carry) starts."""
    job.slip_log = {"opened_at": None, "closed_at": None}
    phase_name = "lift" if kind == "slip_lift" else "place_transit"
    run = job.ex.run
    state = {"armed": True}

    def trigger(phase):
        if state["armed"] and phase == phase_name and job.watch.carrying:
            state["armed"] = False
            job.pending_slip = (job.d.time + params["onset_s"], params["window_s"],
                                params.get("friction_scale"), params.get("grip_scale"))

    def run_with_slip(path, v_max, phase, timing):
        trigger(phase)
        return run(path, v_max, phase, timing)
    job.ex.run = run_with_slip
    job.ex.on_phase_start.append(trigger)   # T011: a fast chain enters its phases without calling run()
    step = job.ex.step

    def step_with_slip(n=1):
        for _ in range(n):
            ps = getattr(job, "pending_slip", None)
            if ps is not None and job.d.time >= ps[0]:
                job.pending_slip = None
                body = carried_body(job)
                if body is not None:
                    job.slippery(body, ps[1], ps[2], ps[3])
                    job.slip_log["opened_at"] = round(job.d.time, 3)
                    job.slip_log["closed_at"] = round(job.d.time + ps[1], 3)
            step(1)
    job.ex.step = step_with_slip


def carried_body(job):
    att = job.cell.planner.attached
    return att[0] if att is not None else None


def wilson(k, n, z=1.96):
    if n == 0:
        return None
    p = k / n
    den = 1 + z * z / n
    c = (p + z * z / (2 * n)) / den
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / den
    return [round(max(0.0, c - h), 4), round(min(1.0, c + h), 4)]


def summarise(rows, clean_jobs, per_fault):
    clean = [t for r in rows if r.get("kind") == "clean" and "transfers" in r for t in r["transfers"]]
    out = {"clean": {}, "faults": {}, "errors": [r for r in rows if "error" in r]}
    n = len(clean)
    succ = sum(t["class"] == "completed" and not t["false_stop"] for t in clean)
    fs = sum(t["false_stop"] for t in clean)
    cyc = [t["cycle_s"] for t in clean if t.get("cycle_s") is not None and t["class"] == "completed"]
    out["clean"] = {"planned": clean_jobs * CLEAN_PER_JOB, "transfers": n, "succeeded": succ,
                    "success_ci95": wilson(succ, n), "false_stops": fs, "false_stop_ci95": wilson(fs, n),
                    "classes": {c: sum(t["class"] == c for t in clean) for c in
                                ("completed", "flagged", "safe_stop", "silent_failure", "unsafe", "not_attempted")
                                + (("returned_reported",) if t7.V2_BLOCKED_STOP else ())},
                    "audit_seated_agrees": sum(t.get("audit_placed") == "seated" and t.get("seated") for t in clean),
                    "cycle_s": {"mean": round(float(np.mean(cyc)), 3), "p50": round(float(np.median(cyc)), 3),
                                "p95": round(float(np.percentile(cyc, 95)), 3), "max": round(max(cyc), 3)}
                    if cyc else None,
                    "memory_chain_ok": all(r.get("memory_chain_ok") for r in rows if r.get("kind") == "clean")}
    has = lambda k: any(r.get("kind") == k for r in rows)     # noqa: E731
    kinds = (tuple(f for f in FAULTS if f != "shifted" or has(f)) if t7.V2_RACK else FAULTS) \
        + (("moved",) if has("moved") else ())      # T022: the V2 studies have no shifted rack (unless a dev run adds it)
    for f in kinds:
        fr = [r for r in rows if r.get("kind") == f and "class" in r]
        cls = {c: sum(r["class"] == c for r in fr) for c in
               ("completed", "flagged", "safe_stop", "silent_failure", "unsafe")
               + (("returned_reported",) if t7.V2_BLOCKED_STOP else ())}
        out["faults"][f] = {"planned": per_fault, "cases": len(fr), "classes": cls,
                            "completed_ci95": wilson(cls["completed"], len(fr)),
                            "safe_or_completed": cls["completed"] + cls["flagged"] + cls["safe_stop"]
                            + cls.get("returned_reported", 0),      # D59: returned and reported is made safe
                            "safe_stop_tube_fallen": sum(r["class"] == "safe_stop" and (r.get("tube_final") or {}).get("fallen", False)
                                                         for r in fr),
                            "memory_chain_ok": all(r.get("memory_chain_ok") for r in fr),
                            "checks_would_act": sum(bool(r.get("would_act")) for r in fr)}
    out["clean"]["checks_would_act"] = sum(bool(t.get("would_act")) for t in clean)
    if t7.V2_RELOOK:     # D60: re-looks are counted apart from false stops (limit 2 %, each placed within 2 mm)
        rl = [t for t in clean if t.get("relook")]
        out["clean"]["relooks"] = {"n": len(rl), "share": round(len(rl) / n, 4) if n else None,
                                   "placed_over_2mm": sum(bool(t.get("seated")) and (t.get("seat_xy_err_mm") or 0) > 2.0
                                                          for t in rl),
                                   "not_placed": sum(not t.get("seated") for t in rl)}
    errs = [o["error_mm"] for r in rows for o in (r.get("rack_offsets") or {}).values() if o["error_mm"] is not None]
    out["rack_offsets"] = {"measurements": len(errs),
                           "error_mm": {"mean": round(float(np.mean(errs)), 2), "p95": round(float(np.percentile(errs, 95)), 2),
                                        "max": round(max(errs), 2)} if errs else None,
                           "corrections_applied": sum(o["applied"] for r in rows
                                                      for o in (r.get("rack_offsets") or {}).values())}
    allrows = clean + [r for r in rows if r.get("kind") in kinds and "class" in r]
    out["totals"] = {"cases": len(allrows),
                     "silent_failures": sum(r["class"] == "silent_failure" for r in allrows),
                     "unsafe": sum(r["class"] == "unsafe" for r in allrows),
                     "errors": len(out["errors"])}
    return out


def fast_settings():
    """The T011 fast-execution limits, for the setup record."""
    A = arm_control
    return {"v_joint_rad_s": A.FAST_V_JOINT, "a_joint_rad_s2": A.FAST_A_JOINT, "v_joint_cap_rad_s": A.FAST_V_JOINT_CAP,
            "v_open_m_s": A.FAST_V_OPEN, "a_cart_m_s2": A.FAST_A_CART, "a_down_m_s2": A.FAST_A_DOWN,
            "carry_v_joint_rad_s": A.FAST_CARRY_V_JOINT, "carry_a_joint_rad_s2": A.FAST_CARRY_A_JOINT,
            "carry_v_m_s": A.FAST_CARRY_V, "carry_a_m_s2": A.FAST_CARRY_A, "lift_a_m_s2": A.FAST_LIFT_A,
            "settle_tol_rad": A.FAST_SETTLE_TOL, "accel_ff": A.FAST_ACCEL_FF, "lift_free_v_m_s": A.FAST_LIFT_FREE_V, "hole_margin_m": A.FAST_HOLE_MARGIN,
            "a_joint_cap_rad_s2": A.FAST_A_JOINT_CAP, "v_in_hole_m_s": A.FAST_V_IN_HOLE,
            "entry_depth_m": A.FAST_ENTRY_DEPTH, "empty_z_m": A.FAST_EMPTY_Z, "align_carry": tr.ALIGN_CARRY,
            "early_pre_place": t7.FAST_EARLY_PRE_PLACE, "pregrasp_lift_m": A.FAST_PREGRASP_LIFT, "corner_jump_rad_s": A.FAST_CORNER_JUMP,
            "substep_rad": A.FAST_SUBSTEP, "blend_check_s": A.FAST_BLEND_CHECK_S, "speeds_m_s": t7.FAST_SPEED,
            "close_hold_s": t7.FAST_CLOSE_HOLD_S, "open_clear_mm": t7.FAST_OPEN_CLEAR_MM,
            "grip_slow": t7.FAST_GRIP_SLOW, "deadband_mm": recovery.DEADBAND_MM, "place_offset_m": tr.PLACE_OFFSET_M}


DEV_FLAGS = ("--carry-low", "--low-route", "--fast", "--breakdown", "--graded-slip", "--grip-put-back", "--v2",
             "--agent")
_DEFAULT_PLACE_OFFSET_M = tr.PLACE_OFFSET_M
_DEFAULT_DEADBAND_MM = recovery.DEADBAND_MM


def apply_study(study, dev=()):
    """Set every module switch for a study (and any development flags). The one place a study's settings are
    applied: main() and every replay tool (for example the T014 videos) call it, so a replay cannot drift from the
    run it replays. Each switch is set from scratch, so calling it again for another study leaves nothing behind."""
    global SUPERVISED, BREAKDOWN, SETTLE_TO_REST, SLIP_GRADED
    dev = set(dev)
    carry_low, low_route, fast = "--carry-low" in dev, "--low-route" in dev, "--fast" in dev
    graded, put_back = "--graded-slip" in dev, "--grip-put-back" in dev
    SUPERVISED = STUDY_SUPERVISED.get(study, True)
    t7.CARRY_LOW = STUDY_CARRY_LOW.get(study, False) or carry_low
    tr.LOW_ROUTE = STUDY_LOW_ROUTE.get(study, False) or low_route
    fusion.SEATED_OFFSET_EUCLID = STUDY_SEATED_EUCLID.get(study, False) or low_route
    t7.RESEAT_AIM_MAX_MM = STUDY_RESEAT_AIM_MAX_MM.get(study, 6.0 if low_route else None)
    t7.SINK_FORCE_CHECK = STUDY_SINK_FORCE_CHECK.get(study, False) or low_route
    t7.FAST = STUDY_FAST.get(study, False) or fast
    tr.PICK_PRE_LIFT = arm_control.FAST_PREGRASP_LIFT if t7.FAST else None
    tr.ALIGN_CARRY = t7.FAST
    tr.EMPTY_Z = arm_control.FAST_EMPTY_Z if t7.FAST else None
    # T011 phase 3: with FAST the place aim is compensated (camera calibration) and rack offsets above 0.3 mm corrected
    tr.PLACE_OFFSET_M = tr.FAST_PLACE_OFFSET_M if t7.FAST else _DEFAULT_PLACE_OFFSET_M
    recovery.DEADBAND_MM = recovery.FAST_DEADBAND_MM if t7.FAST else _DEFAULT_DEADBAND_MM
    BREAKDOWN = "--breakdown" in dev
    t7.REPORT_ROBOT_CYCLE = BREAKDOWN
    SETTLE_TO_REST = STUDY_SETTLE_TO_REST.get(study, False) or carry_low
    SLIP_GRADED = STUDY_SLIP_GRADED.get(study, False) or graded
    t5.GRIP_FORCE_CHECK = STUDY_GRIP_FORCE_CHECK.get(study, False) or graded
    t5.GRIP_PUT_BACK = STUDY_GRIP_PUT_BACK.get(study, False) or put_back
    v2 = STUDY_V2.get(study, False) or "--v2" in dev       # T022: development runs add --v2 to a final-version study
    t7.V2_TILT = t7.V2_RELOOK = t7.V2_RACK = t7.V2_BLOCKED_STOP = v2
    tr.ALIGN_FLIP = v2
    # T024 (development, --agent): the AI agent with marked racks (D57, D61). Read before the cell is built.
    agent = "--agent" in dev or STUDY_AGENT.get(study, False)
    t7.AGENT_ID = cfg.RACK_MARK = vision.MARK_CORNERS_EXCLUDED = agent
    return {"carry_low": carry_low, "low_route": low_route, "fast": fast, "graded": graded, "put_back": put_back}


def full_job_list(clean_jobs, per_fault, faults):
    """Every job of a study, in run order. A case's draws depend only on (seed base, kind, index), so any part of
    this list, run anywhere, holds exactly the cases a single run would."""
    jobs = [("clean", i) for i in range(clean_jobs)]
    for i in range(per_fault):                     # interleave fault types, so a stop midway stays balanced
        jobs += [(f, i) for f in faults]
    return jobs


def moved_screen(seed_base, draws, n_amb, n_unamb):
    """T028: the moved-rack cases of a study, from the draws only (tools/t024_moved_screen.py; nothing simulated, no
    run result): the first n_amb indices whose rack holds a half-turn symmetric set of tubes when it moves, and the
    first n_unamb whose set is not symmetric, among indices 0 .. draws - 1. Returns (indices, record)."""
    import t024_moved_screen as ms
    names = ms._Names()
    amb, unamb = [], []
    for i in range(draws):
        r = ms.contents_at_move(seed_base, i, names)
        (amb if r["symmetric"] else unamb).append(i)
    if len(amb) < n_amb or len(unamb) < n_unamb:
        sys.exit(f"moved screen: {len(amb)} ambiguous and {len(unamb)} unambiguous in {draws} draws; the study needs "
                 f"{n_amb} and {n_unamb}: not started")
    amb, unamb = amb[:n_amb], unamb[:n_unamb]
    return sorted(amb + unamb), {"draws_screened_up_to": draws, "ambiguous": amb, "unambiguous": unamb,
                                 "rule": f"in draw order: the first {n_amb} half-turn-ambiguous and the first {n_unamb} "
                                         "unambiguous indices (tools/t024_moved_screen.py, draws only)"}


def study_jobs(setup):
    """A study's full job list from its setup: full_job_list, restricted to the screened moved cases if any."""
    jobs = full_job_list(setup["clean_jobs"], setup["per_fault"], setup["faults"])
    if setup.get("moved_screen"):
        keep = set(setup["moved_screen"]["ambiguous"]) | set(setup["moved_screen"]["unambiguous"])
        jobs = [j for j in jobs if j[0] != "moved" or j[1] in keep]
    return jobs


def select_jobs(jobs, batch=None, shard=None):
    """The jobs of one batch (B/M: the B-th of M equal consecutive parts, D47) and, within it, one shard (K/N: every
    N-th job from the K-th, D44). The full list is fixed first."""
    if batch:
        b, m = (int(x) for x in batch.split("/"))
        jobs = jobs[b * len(jobs) // m:(b + 1) * len(jobs) // m]
    if shard:
        k, n = (int(x) for x in shard.split("/"))
        jobs = [j for i, j in enumerate(jobs) if i % n == k]
    return jobs


def main():
    args = sys.argv[1:]

    def opt(name, default, cast=int):
        if name in args:
            k = args.index(name)
            v = cast(args[k + 1])
            del args[k:k + 2]
            return v
        return default
    study = opt("--study", "T008", str)
    if study not in STUDIES:
        sys.exit(f"unknown study {study}; known: {', '.join(STUDIES)}")
    if study in REFUSE_CHANGES:
        bad = [a for a in args if a in ("--seed-base", "--clean-jobs", "--per-fault", "--faults", "--indices") + DEV_FLAGS]
        if bad:
            sys.exit(f"study {study} is registered (T028 protocol): {', '.join(bad)} not allowed; only --shard, --batch")
    seed_base = opt("--seed-base", STUDIES[study])
    dev = {f for f in DEV_FLAGS if f in args}  # development only: never in a registered run
    for f in dev:
        args.remove(f)
    flags = apply_study(study, dev)
    carry_low, low_route, fast, graded, put_back = (flags[k] for k in ("carry_low", "low_route", "fast", "graded",
                                                                         "put_back"))
    faults = STUDY_FAULTS.get(study, FAULTS)
    only = opt("--faults", None, str)          # development (T022): run only these fault kinds (comma-separated)
    if only is not None:
        faults = tuple(only.split(","))
    clean_jobs = opt("--clean-jobs", STUDY_CLEAN_JOBS.get(study, CLEAN_JOBS))
    global CLEAN_SOURCE, CLEAN_PER_JOB
    CLEAN_SOURCE = STUDY_CLEAN_SOURCE.get(study)
    CLEAN_PER_JOB = STUDY_CLEAN_PER_JOB.get(study, CLEAN_PER_JOB)
    per_fault = opt("--per-fault", STUDY_PER_FAULT.get(study, PER_FAULT))
    shard = opt("--shard", None, str)          # "K/N": run only jobs K, K+N, K+2N, ... of the full list (D44)
    if shard is not None:
        k_shard, n_shard = (int(x) for x in shard.split("/"))
        if not 0 <= k_shard < n_shard:
            sys.exit(f"bad --shard {shard}: need K/N with 0 <= K < N")
    batch = opt("--batch", None, str)          # "B/M": run only the B-th of M equal consecutive parts of the full list (D47)
    if batch is not None:
        b_batch, m_batch = (int(x) for x in batch.split("/"))
        if not 0 <= b_batch < m_batch:
            sys.exit(f"bad --batch {batch}: need B/M with 0 <= B < M")
    indices = opt("--indices", None, str)    # development (T024): run only the cases with these indices (comma-separated)
    if len(args) != 1:
        sys.exit("usage: t008_study.py <run directory> [--study T008|...|V2|AI|AI-V2|AI-moved|AI-parity] [--graded-slip] [--seed-base N] [--clean-jobs N] [--per-fault N] [--batch B/M] [--shard K/N]")
    out = Path(args[0]).resolve()
    out.mkdir(parents=True, exist_ok=True)
    registered = ((seed_base, clean_jobs, per_fault) == (STUDIES[study], STUDY_CLEAN_JOBS.get(study, CLEAN_JOBS),
                                                         STUDY_PER_FAULT.get(study, PER_FAULT))
                  and not carry_low and not low_route and not graded and not fast and not BREAKDOWN and not put_back
                  and "--v2" not in dev and "--agent" not in dev and only is None and indices is None)
    screen = None
    if study in STUDY_MOVED_SCREEN:
        _, screen = moved_screen(seed_base, *STUDY_MOVED_SCREEN[study])
    cell = GravCell(out)
    cell.planner = Planner(cell.model, cfg.PINCH_SITE, cfg.ARM_JOINTS, PLAN_MARGIN)
    cell.nominal_body_pos = cell.model.body_pos.copy()
    check_gripper_calibration(cell)
    measure_open_grip(cell)
    (out / "study_setup.json").write_text(json.dumps({
        "study": study, "supervised": SUPERVISED, "carry_low": t7.CARRY_LOW, "low_route": tr.LOW_ROUTE,
        "fast": t7.FAST, "fast_settings": fast_settings() if t7.FAST else None, "breakdown": BREAKDOWN, "seated_offset_euclid": fusion.SEATED_OFFSET_EUCLID, "reseat_aim_max_mm": t7.RESEAT_AIM_MAX_MM, "sink_force_check": t7.SINK_FORCE_CHECK, "settle_to_rest": SETTLE_TO_REST, "registered_run": registered, "batch": batch, "shard": shard, "seed_base": seed_base, "clean_jobs": clean_jobs,
        "clean_per_job": CLEAN_PER_JOB, "clean_source": CLEAN_SOURCE, "per_fault": per_fault, "faults": faults,
        "ranges": {"tube_play_m": TUBE_PLAY_M, "rack_jitter_m": RACK_JITTER_M, "friction_scale": FRICTION_SCALE,
                   "slip_window_s": SLIP_WINDOW_S, "slip_onset_s": SLIP_ONSET_S, "shift_mm": SHIFT_MM,
                   "slip_graded": SLIP_GRADED, "grip_force_check": t5.GRIP_FORCE_CHECK, "grip_put_back": t5.GRIP_PUT_BACK, "slip_friction_range": SLIP_FRICTION_RANGE if SLIP_GRADED else None,
                   "slip_grip_range": SLIP_GRIP_RANGE if SLIP_GRADED else None},
        **({"moved_screen": screen} if screen else {}),
        **({"agent_id": {"agent": t7.AGENT_ID, "rack_mark": cfg.RACK_MARK, "mark_corners_excluded":
                         vision.MARK_CORNERS_EXCLUDED, "checkpoint": str(agent_id.CHECKPOINT),
                         "checkpoint_sha256": hashlib.sha256(agent_id.CHECKPOINT.read_bytes()).hexdigest()}}
           if t7.AGENT_ID else {}),
        **({"v2": {"tilt": t7.V2_TILT, "relook": t7.V2_RELOOK, "rack": t7.V2_RACK,
                   "blocked_stop": t7.V2_BLOCKED_STOP, "align_flip": tr.ALIGN_FLIP}} if t7.V2_TILT else {})}, indent=2))
    jobs = select_jobs(study_jobs({"clean_jobs": clean_jobs, "per_fault": per_fault, "faults": faults,
                                   "moved_screen": screen}), batch, shard)
    if indices is not None:
        keep = {int(x) for x in indices.split(",")}
        jobs = [j for j in jobs if j[1] in keep]
    rows = []
    started = time.perf_counter()
    with open(out / "cases.jsonl", "w") as fh:
        for n, (kind, i) in enumerate(jobs, 1):
            t0 = time.perf_counter()
            try:
                row = run_clean_job(cell, seed_base, i) if kind == "clean" else (
                    run_moved_case(cell, seed_base, i) if kind == "moved" else run_fault_case(cell, seed_base, kind, i))
            except Exception as exc:  # noqa: BLE001  recorded, the study goes on
                row = {"kind": kind, "index": i, "error": f"{type(exc).__name__}: {exc}",
                       "trace": traceback.format_exc()[-1500:]}
            row["wall_s"] = round(time.perf_counter() - t0, 1)
            rows.append(row)
            fh.write(json.dumps(row, default=float) + "\n")
            fh.flush()
            if kind == "clean":
                cls = [t["class"] for t in row.get("transfers", [])]
                info = f"{cls.count('completed')}/{len(cls)} completed" if cls else row.get("error")
            else:
                info = row.get("class", row.get("error"))
            print(f"[{n}/{len(jobs)}] {kind} {i}: {info} ({row['wall_s']} s, total "
                  f"{(time.perf_counter() - started) / 60:.1f} min)", flush=True)
    summary = summarise(rows, clean_jobs, per_fault)
    if screen:                               # the screened draws are not all planned: only the chosen cases
        summary["faults"]["moved"]["planned"] = len(screen["ambiguous"]) + len(screen["unambiguous"])
    if BREAKDOWN:
        summary["breakdown"] = breakdown_summary(rows)
    summary["registered_run"] = registered
    summary["wall_min"] = round((time.perf_counter() - started) / 60, 1)
    (out / "summary.json").write_text(json.dumps(summary, indent=2, default=float))
    c, t = summary["clean"], summary["totals"]
    print(f"\nclean: {c['succeeded']}/{c['transfers']} succeeded, false stops {c['false_stops']}; "
          + "; ".join(f"{DISPLAY.get(f, f) if t7.V2_BLOCKED_STOP else f}: {v['classes']['completed']}/{v['cases']} "
                      f"completed, {v['classes']['safe_stop']} safe stops"
                      + (f", {v['classes']['returned_reported']} returned and reported"
                         if v['classes'].get('returned_reported') else "")
                      for f, v in summary["faults"].items())
          + f"; silent failures {t['silent_failures']}, unsafe {t['unsafe']}, errors {t['errors']}")


if __name__ == "__main__":
    main()
