"""T035 check of the job runner (operator_ui/runner.py) under scripted operator scenarios.

Usage:
  .venv/bin/python tools/t035_check.py <out dir> [--only S1,S3] [--procs 3] [--seed-base N] [--official]
  .venv/bin/python tools/t035_check.py <out dir> --scenario S3 [--seed-base N] [--official]   one scenario here

Seed base: the development base (t035_common.DEV_SEED_BASE) by default. A registered study's seed base is refused;
with --official the development base is refused too (the Coordinator's official run uses the base its protocol
registers). summary.json records the command, the commit, whether the tree was dirty, the seed base, and per
scenario every check (CHECKS) with pass or fail; tools/t035_criteria.py reads it. Wall times are indicative.

Scenarios (the robot's settings: version 2, runner.PRODUCT):
  S1  clean 15 mL job, all 24 tubes; the operator pauses before tube 6 and resumes
  S2  clean 50 mL job, all 12 tubes
  R1  the S1 job without the runner (the tube system's own loop), same seed: regression for S1
  R2  the S2 job without the runner: regression for S2
  S3  destination not empty: 15 mL, A1 to B6; before tube 5 a person puts tube D6 into Destination B3 (notice, the
      job goes on)
  S4  a stop with a tube in the gripper, fixed, then Continue: 15 mL, A1 to B2; the destination rack is taken away
      while the robot grasps tube A4; the operator first presses Tube removed too early (the robot must say the
      gripper is not empty), then takes the tube out of the gripper, puts the rack back, presses Tube removed,
      confirms Area clear and Continue
  S5  a stop, then Stop job: 15 mL, A1 to B2; before tube 4 a person takes the source rack away
  S6  a rack swap: 50 mL, all 12 tubes, 2 loads; the operator swaps the racks between them
  S6b the S6 job, but the operator puts the swapped-in racks down off their places, as a person would: the source
      rack 10.8 mm off and turned 1.5 degrees, the destination rack 13.0 mm off and turned -2.0 degrees

The operator's actions are scripted state changes of the simulated cell, labelled here (simulator side); the robot
learns about them only through its camera and its own readings. Every report is compared with the simulator's truth
here, never in the runner:
  no tube lost, repeated or misplaced; every result and final slot as the truth; every message matches the outcome
  that caused it; no simulator-truth field in the report; no robot contact; the banned words in no report file; no
code word (a word with an underscore, a rack's internal name) in the printable report or the CSV; one clock: Finished
minus Started equals the working time plus the waiting time, the waiting time equals the scripted operator's, and the
printed times add up.
Regression: S1 against R1 and S2 against R2, every placement, outcome, action, cycle time and final tube position
identical.
"""
import datetime
import json
import math
import re
import subprocess
import sys
import time
import traceback
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "operator_ui"), str(ROOT / "sim"), str(ROOT / "controller"), str(ROOT / "supervisor"),
                str(ROOT / "tools")]

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

import runner as rn  # noqa: E402
import report as rp  # noqa: E402
import t035_common as tc  # noqa: E402

SEED_BASE = tc.DEV_SEED_BASE  # set by --seed-base
OFFICIAL = False              # set by --official
JOB_TAG = "DEV"               # the job ids: J-DEV-S1 in development, J-T035-S1 in an official run
# The checks of every runner scenario (summary.json, per scenario: pass or fail and the problems)
CHECKS = ("truth", "report_fields", "contact", "messages", "expected", "clock", "words", "held_tube", "rack_swap")
SWAP_LIMIT_MM, SWAP_LIMIT_DEG = 1.0, 0.5   # rack_swap: each swapped-in rack found within these of its true pose
SCENARIOS = ("S1", "S2", "R1", "R2", "S3", "S4", "S5", "S6", "S6b")
TRUTH_KEYS = {"seated", "seat_xy_err_mm", "seat_z_err_mm", "tube_final_pos_m", "tilt_deg", "robot_contact_steps",
              "robot_contact_steps_by_phase", "pinch_to_tube_m", "returned_seated", "returned_seat_xy_err_mm",
              "returned_seat_z_err_mm", "max_neighbour_move_mm", "max_neighbour_move_during_settle_mm",
              "true_shift", "true_moved", "tilt_truth", "cycle_s"}
BANNED = ("\x4dAS", "Supervisor", "With", "Without", "checks off", "full system", "Blender",
          "Tube Transfer")                    # step 8b (D80): the brand is Labware Transfer
IN_SLOT_XY_MM, IN_SLOT_Z_MM = 4.0, 6.0      # a tube "stands in" a slot (looser than seated: occupancy)
OFF_CELL = (3.0, -3.0)                       # where a person puts a tube or rack taken out of the cell
START = datetime.datetime(2026, 12, 10, 14, 2, 0)   # the scripted job start (wall clock)
WAIT_S = {"ready": 3.0, "pause": 20.0, "stop": 15.0, "remove_tube": 25.0, "area_clear": 4.0, "swap": 90.0,
          "precheck": 10.0}                         # how long the scripted operator takes to answer, s
SWAP_PUT = {"S6b": {"r50_src": ((0.009, -0.006), 1.5), "r50_dst": ((-0.007, 0.011), -2.0)}}  # (dxy m, yaw deg)


def order(job_id, size, src, dst, tubes="all", loads=1):
    return {"format": "tube-transfer-job/1", "job_id": job_id.replace("J-DEV-", f"J-{JOB_TAG}-"), "created": "2026-12-10T14:02:00",
            "tube_size_ml": size, "from_rack": src, "to_rack": dst, "tubes": tubes, "slot_map": "same",
            "order": "rows", "loads": loads, "operator": "Operator 0142"}


def chosen(names):
    return [{"from": n, "to": n} for n in names]


A1_B6 = [f"{r}{c}" for r in "AB" for c in range(1, 7)]
A1_B2 = A1_B6[:8]
def build_orders():
    return {
    "S1": order("J-DEV-S1", 15, "r15_src", "r15_dst"), "R1": order("J-DEV-S1", 15, "r15_src", "r15_dst"),
    "S2": order("J-DEV-S2", 50, "r50_src", "r50_dst"), "R2": order("J-DEV-S2", 50, "r50_src", "r50_dst"),
    "S3": order("J-DEV-S3", 15, "r15_src", "r15_dst", chosen(A1_B6)),
    "S4": order("J-DEV-S4", 15, "r15_src", "r15_dst", chosen(A1_B2)),
    "S5": order("J-DEV-S5", 15, "r15_src", "r15_dst", chosen(A1_B2)),
    "S6": order("J-DEV-S6", 50, "r50_src", "r50_dst", loads=2),
    "S6b": order("J-DEV-S6b", 50, "r50_src", "r50_dst", loads=2),
    }


ORDERS = build_orders()


def set_mode(seed_base, official):
    """The seed base and the official flag (checked against the protocols), and the job ids that go with them."""
    global SEED_BASE, OFFICIAL, JOB_TAG, ORDERS
    tc.check_seed_base(seed_base, official)
    SEED_BASE, OFFICIAL, JOB_TAG = seed_base, official, ("T035" if official else "DEV")
    ORDERS = build_orders()
SEED_OF = {"S1": 1, "R1": 1, "S2": 2, "R2": 2, "S3": 3, "S4": 4, "S5": 5, "S6": 6, "S6b": 7}


# ---- the simulated person (simulator side: scripted state changes) ----------------------------------------------

class Cell:
    """Scripted changes a person makes to the cell. Labelled; the robot sees them only through its camera."""

    def __init__(self, cell, job):
        self.cell, self.job, self.m, self.d = cell, job, cell.model, job.d
        self.yaw = {}                          # rack -> its yaw now (truth); its centre is the body's position
        self.quat0 = {r: cell.model.body_quat[cell.model.body(r).id].copy() for r in rn.cfg.RACKS}
        self.log = []

    def _free(self, name):
        b = self.cell.tube_body[name]
        return self.m.jnt_qposadr[self.m.body_jntadr[b]], self.m.jnt_dofadr[self.m.body_jntadr[b]]

    def put_tube(self, name, xyz, why):
        a, v = self._free(name)
        self.d.qpos[a:a + 7] = [*xyz, 1, 0, 0, 0]
        self.d.qvel[v:v + 6] = 0.0
        mujoco.mj_forward(self.m, self.d)
        self.log.append({"t": round(float(self.d.time), 3), "action": why, "tube": name})

    def carry_rack(self, rack, dxy, why, turn_deg=0.0):
        """Lift a rack with the tubes standing in it and put it down dxy away, turned by turn_deg about its centre.
        The truth of where it is goes to job.true_moved (t7.true_seat, scoring only)."""
        m, d = self.m, self.d
        bid = m.body(rack).id
        old = m.body_pos[bid, :2].copy()
        yaw0 = self.yaw.get(rack, 0.0)
        rt = rn.cfg.RACKS[rack][0]
        w, dd = rt.size_xy
        c0, s0 = math.cos(-yaw0), math.sin(-yaw0)
        da = math.radians(turn_deg)
        R = np.array([[math.cos(da), -math.sin(da)], [math.sin(da), math.cos(da)]])
        moved = []
        for n, b in self.cell.tube_body.items():
            a, v = self._free(n)
            rel = d.qpos[a:a + 2] - old
            loc = np.array([c0 * rel[0] - s0 * rel[1], s0 * rel[0] + c0 * rel[1]])
            if abs(loc[0]) < w / 2 and abs(loc[1]) < dd / 2 and d.qpos[a + 2] < 0.05:
                d.qpos[a:a + 2] = old + np.asarray(dxy) + R @ rel
                d.qvel[v:v + 6] = 0.0
                moved.append(n)
        m.body_pos[bid, :2] += dxy
        yaw = yaw0 + da
        self.yaw[rack] = yaw
        q0 = self.quat0[rack]
        qz = np.array([math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)])
        out = np.empty(4)
        mujoco.mju_mulQuat(out, qz, q0)
        m.body_quat[bid] = out
        mujoco.mj_forward(m, d)
        if not hasattr(self.job, "true_moved"):
            self.job.true_moved = {}
        self.job.true_moved[rack] = (float(m.body_pos[bid, 0]), float(m.body_pos[bid, 1]), yaw)
        self.log.append({"t": round(float(d.time), 3), "action": why, "rack": rack, "tubes": len(moved),
                         "dxy_mm": [round(float(x) * 1000, 1) for x in dxy], "turn_deg": turn_deg})

    def seat(self, rack, slot):
        return rn.t7.true_seat(self.job, rack, slot)

    def restore(self):
        for r, q in self.quat0.items():
            self.m.body_quat[self.m.body(r).id] = q


class Person(rn.Operator):
    """The scripted operator of one scenario."""

    def __init__(self, name):
        self.name, self.cellx, self.notes = name, None, []
        self.paused_once = False
        self.load_truth = []
        self.clock_s = 0.0                      # the scripted operator's own time spent answering

    def wait(self, kind):
        self.clock_s += WAIT_S[kind]

    def now(self):
        return self.clock_s

    def ready(self, r, check):
        self.wait("ready")
        return "start"

    def precheck(self, r, m):
        self.wait("precheck")
        return "check_again" if m["code"] == "rack_not_found_swap" else "start_anyway"

    def before_tube(self, r, line):
        cx = self.cellx
        if self.name == "S1" and line == 6 and not self.paused_once:
            self.paused_once = True
            return "pause"
        if self.name == "S3" and line == 5:
            cx.put_tube("tube_r15_src_3_5", cx.seat("r15_dst", (1, 2)), "a person puts tube D6 into Destination B3")
        if self.name == "S4" and line == 4:
            state = {"done": False}

            def hook(phase):
                if phase == "descend" and not state["done"]:
                    state["done"] = True
                    cx.carry_rack("r15_dst", np.array([3.0, 3.0]), "a person takes the destination rack away")
                    r.job.ex.on_phase_start.remove(hook)
            r.job.ex.on_phase_start.append(hook)
        if self.name == "S5" and line == 4:
            cx.carry_rack("r15_src", np.array([3.0, 3.0]), "a person takes the source rack away")
        return None

    def paused(self, r):
        self.notes.append("paused, then resumed")
        self.wait("pause")
        return "resume"

    def notice(self, r, m):
        return "continue"

    def stop(self, r, m):
        self.wait("stop")
        return "stop"

    def remove_tube(self, r, m):
        cx = self.cellx
        self.wait("remove_tube")
        if self.name == "S4" and not self.notes:
            self.notes.append("pressed Tube removed before taking the tube out")
            return "tube_removed"                    # the robot must find the gripper not empty
        if self.name == "S4":
            row = next(t for t in reversed(r.tubes) if t.get("stops"))
            self.checks_before_removal = len(row["stops"][-1].get("gripper_checks", []))
            body_name = "tube_r15_src_0_3"
            cx.put_tube(body_name, (*OFF_CELL, 0.0), "the operator takes tube A4 out of the gripper")
            cx.carry_rack("r15_dst", np.array([-3.0, -3.0]), "the operator puts the destination rack back")
            return "tube_removed"
        return "stop"

    def area_clear(self, r, m):
        self.wait("area_clear")
        return True

    def swap(self, r, m):
        cx, job = self.cellx, r.job
        self.wait("swap")
        self.load_truth.append(truth_map(cx))           # load 1 as it stands (scoring only)
        src = r.src
        for rack, (dxy, turn) in SWAP_PUT.get(self.name, {}).items():
            cx.carry_rack(rack, np.array(dxy), "rack swap: the new rack is put down off its place", turn)
        for (i, j) in rn.rack_slots(src):
            cx.put_tube(f"tube_{src}_{i}_{j}", cx.seat(src, (i, j)),
                        "rack swap: a full source rack and an empty destination rack")
        for _ in range(200):                             # the tubes settle in their holes
            mujoco.mj_step(cx.m, cx.d)
        return "continue"


# ---- truth (scoring only) --------------------------------------------------------------------------------------

def truth_map(cx):
    """Where every tube stands: tube -> (rack, (i, j), seated) or None. Simulator truth."""
    from t004_transfer_check import SEAT_TILT_DEG, SEAT_XY_MM, SEAT_Z_MM
    cell, d = cx.cell, cx.d
    out = {}
    seats = {(r, s): cx.seat(r, s) for r in rn.cfg.RACKS for s in rn.rack_slots(r)}
    for n in cell.tube_body:
        p = cell.tube_pos(d, n)
        tilt = cell.tube_tilt_deg(d, n)
        best = None
        for (r, s), st in seats.items():
            xy = float(np.linalg.norm(p[:2] - st[:2])) * 1000
            z = float(p[2] - st[2]) * 1000
            if xy <= IN_SLOT_XY_MM and abs(z) <= IN_SLOT_Z_MM:
                best = (r, s, bool(xy <= SEAT_XY_MM and abs(z) <= SEAT_Z_MM and tilt <= SEAT_TILT_DEG))
                break
        out[n] = best
    return out


def walk_keys(x, found, path=""):
    if isinstance(x, dict):
        for k, v in x.items():
            if k in TRUTH_KEYS:
                found.append(path + "/" + k)
            walk_keys(v, found, path + "/" + str(k))
    elif isinstance(x, list):
        for i, v in enumerate(x):
            walk_keys(v, found, f"{path}[{i}]")


def banned_in(text, strict=True):
    """Banned words in a report file. strict (the operator's HTML and CSV): "with" and "without" in any case.
    The JSON keeps the robot's outcome records as recorded ("placed with correction"), so there only the
    capitalised words count."""
    import re
    hits = []
    for w in BANNED:
        flags = re.I if " " in w else 0
        pat = re.escape(w) if " " in w else r"\b" + re.escape(w) + r"\b"
        if w in ("With", "Without") and strict:
            flags = re.I
        if re.search(pat, text, flags):
            hits.append(w)
    return hits


def score(name, rep, files, cx, person, scoring):
    """Compare one report with the truth. Returns a list of (check, problem) (empty: all good) and some counts."""
    problems = []
    src, dst = rep["job"]["from_rack"], rep["job"]["to_rack"]
    final_truth = truth_map(cx)
    loads = person.load_truth + [final_truth]
    job_names = set()
    for t in rep["tubes"]:
        a = rn.slot_index(t["from"]["slot"])
        b = rn.slot_index(t["to"]["slot"])
        tube = f"tube_{src}_{a[0]}_{a[1]}"
        job_names.add(tube)
        tm = loads[t["load"] - 1].get(tube)
        res, why = t["result"], t.get("reason")
        want = None
        if res == "moved":
            ok = tm is not None and tm[0] == dst and tm[1] == b and tm[2]
            want = f"seated in {dst} {t['to']['slot']}"
        elif res == "unconfirmed":
            ok = tm is not None and tm[0] == dst and tm[1] == b
            want = f"in {dst} {t['to']['slot']}"
        elif why in ("returned", "skipped_by_operator", "not_attempted", "precheck", "stopped") and t.get("final"):
            ok = tm is not None and tm[0] == src and tm[1] == a
            want = f"in {src} {t['from']['slot']}"
        elif why in ("returned", "skipped_by_operator", "not_attempted", "precheck", "stopped"):
            # the camera saw the slot empty: right if the tube is not there, or if the whole rack is not where the
            # robot believes it (S5: the source rack was taken off the table, its tubes still in it)
            mv = getattr(cx.job, "true_moved", {}).get(src)
            away = mv is not None and float(np.hypot(mv[0] - rn.tr.rack_centre(src)[0],
                                                     mv[1] - rn.tr.rack_centre(src)[1])) > 0.004
            ok = away or not (tm is not None and tm[0] == src and tm[1] == a)
            want = f"not in {src} {t['from']['slot']} (the camera saw it empty)"
        elif why in ("skipped", "removed_by_operator", "held"):
            ok = tm is None
            want = "in no rack slot"
        else:
            ok, want = False, f"a known result (got {res}, {why})"
        if not ok:
            problems.append(("truth", f"line {t['line']} {t['from']['slot']}: report {res}/{why}, truth {tm}, expected {want}"))
        fin = t.get("final")
        if fin and tm is not None and (fin["rack"], rn.slot_index(fin["slot"])) != (tm[0], tm[1]):
            problems.append(("truth", f"line {t['line']}: final {fin} but the tube stands in {tm[0]} "
                                      f"{rn.slot_name(tm[1])}"))
        # every message matches the outcome that caused it
        need = [rn.message_for(x["outcome"], x["actions"], src, a, dst, b, rep["job"]["tube_size_ml"])
                for x in t["attempts"]]
        need = [(x["outcome"], n) for x, n in zip(t["attempts"], need) if n is not None]
        got = [m for m in rep["messages"] if m["id"] in t["messages"] and m.get("outcome")]
        if [(o, n[0], n[1]) for o, n in need] != [(m["outcome"], m["code"], m["level"]) for m in got]:
            problems.append(("messages", f"line {t['line']}: messages {[(m['code'], m['outcome']) for m in got]} "
                                         f"do not match the outcomes {need}"))
    # every outcome message belongs to a tube row, and each id once
    ids = [m["id"] for m in rep["messages"]]
    if len(ids) != len(set(ids)):
        problems.append(("messages", "a message id repeats"))
    owned = {i for t in rep["tubes"] for i in t["messages"]}
    for m in rep["messages"]:
        if m.get("outcome") and m["id"] not in owned:
            problems.append(("messages", f"{m['id']} has an outcome but no tube row"))
    # nothing else moved: every tube outside the job stands where it started, except the scripted ones
    scripted = {e.get("tube") for e in cx.log if e.get("tube")}
    for n, tm in final_truth.items():
        if n in job_names or n in scripted:
            continue
        rack, i, j = n[len("tube_"):].rsplit("_", 2)
        if tm is None or tm[0] != rack or tm[1] != (int(i), int(j)):
            problems.append(("truth", f"{n} (not in the job) moved: {tm}"))
    # no slot holds two tubes
    for k, tmap in enumerate(loads):
        seen = {}
        for n, tm in tmap.items():
            if tm is not None:
                seen.setdefault((tm[0], tm[1]), []).append(n)
        for slot, ns in seen.items():
            if len(ns) > 1:
                problems.append(("truth", f"load {k + 1}: {slot} holds {ns}"))
    # the summary agrees with the rows
    s = rep["summary"]
    cnt = {r: sum(t["result"] == r for t in rep["tubes"]) for r in ("moved", "not_moved", "unconfirmed")}
    if (s["moved"], s["not_moved"], s["unconfirmed"]) != (cnt["moved"], cnt["not_moved"], cnt["unconfirmed"]):
        problems.append(("truth", f"summary {s} disagrees with rows {cnt}"))
    # only what the robot knows
    found = []
    walk_keys(rep, found)
    if found:
        problems.append(("report_fields", f"truth fields in the report: {found[:5]}"))
    for m in rep["messages"]:                 # the operator's text of every message, as the screens show it
        todo = m.get("you_do")
        text = " ".join([m.get("title") or "", m.get("happened") or "", m.get("robot_did") or "",
                         *([todo] if isinstance(todo, str) else (todo or []))])
        hits = banned_in(text, strict=True)
        codes = sorted(set(re.findall(r"\b\w+_\w+\b", text)))
        if hits or codes:
            problems.append(("words", f"{m['id']} ({m['code']}) screen text: banned {hits}, code words {codes[:6]}"))
    for kind, p in files.items():
        text = Path(p).read_text(encoding="utf-8")
        hits = banned_in(text, strict=kind != "json")
        if hits:
            problems.append(("words", f"banned words in {kind}: {hits}"))
        if kind in ("html", "csv"):
            if kind == "html":
                text = re.sub(r"<style>.*?</style>", " ", text, flags=re.S)
                text = re.sub(r"<[^>]+>", " ", text)
            codes = sorted(set(re.findall(r"\b\w+_\w+\b", text)))
            if codes:
                problems.append(("words", f"code words in {kind}: {codes[:8]}"))
    contact = sum(x.get("robot_contact_steps", 0) for x in scoring)
    if contact:
        problems.append(("contact", f"robot contact: {contact} steps"))
    return problems, {"robot_contact_steps": contact}


# ---- scenarios -------------------------------------------------------------------------------------------------

def scenario(name, out):
    rn.configure()
    out = Path(out) / name
    out.mkdir(parents=True, exist_ok=True)
    w0 = time.perf_counter()
    cell = rn.build_cell(out / "cell")
    rng = np.random.default_rng([SEED_BASE, SEED_OF[name], 0])
    cond = rn.t8.Conditions(cell, rng)
    o = ORDERS[name]
    result = {"scenario": name, "order": o, "seed": [SEED_BASE, SEED_OF[name], 0], "conditions": cond.record()}
    try:
        if name.startswith("R"):
            result.update(direct(cell, o, cond))
        else:
            result.update(through_runner(name, cell, o, cond, out))
    except Exception as exc:  # noqa: BLE001  recorded
        result["error"] = f"{type(exc).__name__}: {exc}"
        result["trace"] = traceback.format_exc()[-3000:]
    result["wall_s_indicative"] = round(time.perf_counter() - w0, 1)
    (out / "result.json").write_text(json.dumps(result, indent=2, default=float))
    return result


def placements(scoring, cell, d):
    return {"transfers": [{k: x.get(k) for k in ("tube", "outcome", "actions", "placed_at", "robot_cycle_s",
                                                 "tube_final_pos_m")} for x in scoring],
            "final_tube_pos": {n: [round(float(v), 7) for v in cell.tube_pos(d, n)] for n in sorted(cell.tube_body)},
            "final_time_s": round(float(d.time), 4)}


def direct(cell, o, cond):
    """The tube system's own loop, no runner: Job, start, transfer per tube, final look."""
    t7 = rn.t7
    job = t7.Job(cell, True, True)
    cond.apply(job)
    scoring = []
    try:
        q, _ = job.start()
        for a, b in rn.tube_pairs(o):
            res, q = t7.transfer(job, o["from_rack"], o["to_rack"], a, q)
            scoring.append(res)
        job.park(q, "final")
        return placements(scoring, cell, job.d)
    finally:
        job.close()
        cond.restore()


def through_runner(name, cell, o, cond, out):
    person = Person(name)
    r = rn.Runner(cell, o, person, cond, start_time=START, wait_clock=person.now)
    job = r.prepare()
    person.cellx = cx = Cell(cell, job)
    scoring = []
    real = rn.t7.transfer

    def recorded(*a, **k):                    # scoring only: the full result, truth included, kept out of the report
        res, q = real(*a, **k)
        scoring.append(res)
        return res, q
    rn.t7.transfer = recorded
    try:
        rep = r.run()
    finally:
        rn.t7.transfer = real
    files = rp.write_all(rep, out)
    problems, extra = score(name, rep, files, cx, person, scoring)
    problems += [("clock", x) for x in clock_problems(rep, person)]
    problems += [("expected", x) for x in EXPECT[name](rep)]
    held = held_tube(r, person) if name == "S4" else None
    if held is not None:
        problems += [("held_tube", x) for x in held["problems"]]
    swap = rack_swap(rep, cx, name) if rep.get("swaps") else None
    if swap is not None:
        problems += [("rack_swap", x) for x in swap["problems"]]
    checks = {c: {"pass": not [x for k, x in problems if k == c], "problems": [x for k, x in problems if k == c]}
              for c in CHECKS if not (c == "held_tube" and held is None) and not (c == "rack_swap" and swap is None)}
    problems = [f"{k}: {x}" for k, x in problems]
    res = {"report_files": {k: str(v) for k, v in files.items()}, "summary": rep["summary"], "end": rep["end"],
           "messages": [(m["id"], m["level"], m["code"], m.get("tube"), m.get("answer")) for m in rep["messages"]],
           "events": rep["events"], "person": cx.log, "problems": problems, "ok": not problems, **extra,
           "stops": [t.get("stops") for t in r.tubes if t.get("stops")], "swaps": rep.get("swaps"),
           "clock": {k: rep["summary"][k] for k in ("job_s", "working_s", "waited_s")} | {
               "started": rep["started"], "finished": rep["finished"], "scripted_wait_s": person.clock_s},
           "seat_errors_mm": seat_errors(rep, scoring), "checks": checks, "held_tube": held, "rack_swap": swap}
    res.update(placements(scoring, cell, job.d))
    job.close()
    cx.restore()
    cond.restore()
    return res


def held_tube(r, person):
    """S4: the early Tube removed is refused, and the gripper is confirmed empty only after the tube is out, by the
    finger opening and the corner camera (the robot's own readings, as recorded in the stop)."""
    rows = [t for t in r.tubes if t.get("stops")]
    checks = [c for t in rows for st in t["stops"] for c in st.get("gripper_checks", [])]
    limit = rn.cfg.RACKS[r.src][0].tube.od * 1000 - rn.EMPTY_GAP_BELOW_MM
    k = getattr(person, "checks_before_removal", None)
    out = {"checks": checks, "gap_limit_mm": round(limit, 2), "camera_min_points": rn.TUBE_SEEN_MIN_POINTS,
           "checks_before_removal": k, "problems": []}
    pb = out["problems"]
    if k is None or k < 1:
        pb.append("the scripted early Tube removed did not come before the removal")
    for i, c in enumerate(checks):
        before = k is not None and i < k
        if before:          # the tube was still in the gripper: must be refused, by the opening and by the camera
            if c["empty"] or c["gap_mm"] < limit or c["camera_points_after"] < rn.TUBE_SEEN_MIN_POINTS:
                pb.append(f"check {i + 1} (tube still held) not refused by both readings: {c}")
        else:               # after the removal: confirmed empty by both
            if not (c["empty"] and c["gap_mm"] < limit and c["camera_saw_tube_before"]
                    and c["camera_points_after"] < rn.TUBE_SEEN_MIN_POINTS):
                pb.append(f"check {i + 1} (tube taken out) not confirmed empty by both readings: {c}")
    if not checks or not checks[-1]["empty"]:
        pb.append("the gripper was never confirmed empty")
    return out


def rack_swap(rep, cx, name):
    """Every swapped-in rack searched and found; where the robot found it against where it stands (truth: the rack
    body's position and turn); S6b: within SWAP_LIMIT_MM and SWAP_LIMIT_DEG. Every tube placed."""
    out = {"racks": [], "problems": [], "limits": [SWAP_LIMIT_MM, SWAP_LIMIT_DEG] if name == "S6b" else None}
    for sw in rep["swaps"]:
        for rack, f in sw["racks"].items():
            if f.get("result") != "ok" or "centre_m" not in f:
                out["problems"].append(f"load {sw['load']}: {rack} not found: {f}")
                continue
            bid = cx.m.body(rack).id
            true_xy = [float(x) for x in cx.m.body_pos[bid, :2]]
            err_mm = float(np.hypot(f["centre_m"][0] - true_xy[0], f["centre_m"][1] - true_xy[1])) * 1000
            true_turn = math.degrees(cx.yaw.get(rack, 0.0))
            err_deg = abs(f["turned_deg"] - true_turn)
            rec = {"load": sw["load"], "rack": rack, "found_centre_m": f["centre_m"], "true_centre_m":
                   [round(x, 5) for x in true_xy], "error_mm": round(err_mm, 2), "found_turn_deg": f["turned_deg"],
                   "true_turn_deg": round(true_turn, 3), "error_deg": round(err_deg, 3)}
            out["racks"].append(rec)
            if out["limits"] and (err_mm > SWAP_LIMIT_MM or err_deg > SWAP_LIMIT_DEG):
                out["problems"].append(f"{rack} found {err_mm:.2f} mm / {err_deg:.2f} deg from its true pose")
    s = rep["summary"]
    if s["moved"] != s["planned"]:
        out["problems"].append(f"moved {s['moved']} of {s['planned']}")
    return out


def seat_errors(rep, scoring):
    """Seat errors of the placed tubes (truth, scoring only), per load: count, mean and largest xy error."""
    out, k = {}, 0
    for t in rep["tubes"]:
        for _ in t["attempts"]:
            x = scoring[k]
            k += 1
            if x.get("seat_xy_err_mm") is not None:
                out.setdefault(t["load"], []).append(x["seat_xy_err_mm"])
    return {f"load {ld}": {"n": len(v), "mean_xy_mm": round(float(np.mean(v)), 2), "max_xy_mm": round(max(v), 2)}
            for ld, v in out.items()}


def clock_problems(rep, person):
    """One clock: Finished - Started = working + waiting (exact, in the JSON), the waiting time is the scripted
    operator's, and the printed times add up."""
    out = []
    s = rep["summary"]
    st = datetime.datetime.fromisoformat(rep["started"])
    fi = datetime.datetime.fromisoformat(rep["finished"])
    span = (fi - st).total_seconds()
    if abs(span - s["job_s"]) > 0.002:
        out.append(f"clock: Finished - Started {span:.3f} s, job clock {s['job_s']} s")
    if abs(s["job_s"] - s["working_s"] - s["waited_s"]) > 0.002:
        out.append(f"clock: job {s['job_s']} s != working {s['working_s']} + waited {s['waited_s']}")
    if abs(s["waited_s"] - person.clock_s) > 0.002:
        out.append(f"clock: waited {s['waited_s']} s, the scripted operator took {person.clock_s} s")
    cp = rp.clock_parts(rep)
    if (cp[1] - cp[0]).total_seconds() != cp[2] + cp[3]:
        out.append(f"clock: printed {cp}")
    walls = [m["wall"] for m in rep["messages"]] + [e["wall"] for e in rep["events"]]
    if any(w is None for w in walls):
        out.append("clock: a message or event has no time")
    ts = [e["t_job_s"] for e in rep["events"]]
    if ts != sorted(ts):
        out.append("clock: event times go backwards")
    return out


def _codes(rep):
    return [(m["code"], m["level"], m.get("tube"), m.get("answer")) for m in rep["messages"]]


def _expect(cond_list):
    return [msg for ok, msg in cond_list if not ok]


EXPECT = {
    "S1": lambda rep: _expect([(rep["summary"]["moved"] == 24, f"moved {rep['summary']['moved']} of 24"),
                               (rep["end"] == "done", f"end {rep['end']}"),
                               (any(e.get("state") == "paused" for e in rep["events"]), "no paused state")]),
    "S2": lambda rep: _expect([(rep["summary"]["moved"] == 12, f"moved {rep['summary']['moved']} of 12"),
                               (rep["end"] == "done", f"end {rep['end']}")]),
    "S3": lambda rep: _expect([(("destination_occupied", "notice", "B3", "continue") in _codes(rep),
                                f"no Destination B3 notice: {_codes(rep)}"),
                               (rep["summary"]["moved"] == 11, f"moved {rep['summary']['moved']} of 11 expected"),
                               (not any(e.get("state") in ("stopped", "paused") for e in rep["events"]),
                                "the robot waited at a notice"),
                               (rep["end"] == "done", f"end {rep['end']}")]),
    "S4": lambda rep: _expect([(("rack_not_found_holding", "stop", "A4", "continue") in _codes(rep),
                                f"no held-tube stop at A4: {_codes(rep)}"),
                               (("gripper_not_empty", "stop", "A4", "tube_removed") in _codes(rep),
                                f"Tube removed pressed too early was not caught: {_codes(rep)}"),
                               (any(e.get("operator") == "tube_removed" for e in rep["events"]), "no Tube removed"),
                               (any(e.get("operator") == "area_clear" for e in rep["events"]), "no Area clear"),
                               (any(e.get("robot") == "resumed slowly" for e in rep["events"]), "no slow resume"),
                               (rep["summary"]["moved"] == 7, f"moved {rep['summary']['moved']} of 7 expected"),
                               (rep["end"] == "done", f"end {rep['end']}")]),
    "S5": lambda rep: _expect([(("rack_not_found", "stop", "A4", "stop") in _codes(rep),
                                f"no source-rack stop at A4: {_codes(rep)}"),
                               (rep["summary"]["moved"] == 3, f"moved {rep['summary']['moved']} of 3 expected"),
                               (sum(t["reason"] == "not_attempted" for t in rep["tubes"]) == 4, "not 4 not attempted"),
                               (rep["end"] == "stopped", f"end {rep['end']}")]),
    "S6": lambda rep: _expect([(rep["summary"]["moved"] == 24, f"moved {rep['summary']['moved']} of 24"),
                               (("rack_swap", "attention", None, "continue") in _codes(rep), "no rack swap message"),
                               (rep["end"] == "done", f"end {rep['end']}")]),
    "S6b": lambda rep: _expect([(rep["summary"]["moved"] == 24, f"moved {rep['summary']['moved']} of 24"),
                                (("rack_swap", "attention", None, "continue") in _codes(rep), "no rack swap message"),
                                (all(f["result"] == "ok" and "search" in f for f in rep["swaps"][0]["racks"].values()),
                                 f"the racks were not searched and found: {rep['swaps']}"),
                                (rep["end"] == "done", f"end {rep['end']}")]),
}


def regression(a, b):
    """Every placement, outcome, action, cycle time and final tube position identical."""
    diffs = []
    if len(a["transfers"]) != len(b["transfers"]):
        return [f"transfers {len(a['transfers'])} vs {len(b['transfers'])}"]
    for x, y in zip(a["transfers"], b["transfers"]):
        for k in x:
            if x[k] != y[k]:
                diffs.append(f"{x['tube']} {k}: {x[k]} vs {y[k]}")
    for n in a["final_tube_pos"]:
        if a["final_tube_pos"][n] != b["final_tube_pos"][n]:
            diffs.append(f"{n} final position {a['final_tube_pos'][n]} vs {b['final_tube_pos'][n]}")
    if a["final_time_s"] != b["final_time_s"]:
        diffs.append(f"final time {a['final_time_s']} vs {b['final_time_s']}")
    return diffs


def main():
    args = sys.argv[1:]
    base = tc.take_option(args, "--seed-base", int, tc.DEV_SEED_BASE)
    official = tc.take_flag(args, "--official")
    set_mode(base, official)
    if "--scenario" in args:
        k = args.index("--scenario")
        name = args[k + 1]
        del args[k:k + 2]
        r = scenario(name, args[0])
        print(json.dumps({"scenario": name, "ok": r.get("ok"), "error": r.get("error"),
                          "problems": r.get("problems")}, default=float))
        return
    only, procs = None, 3
    if "--only" in args:
        k = args.index("--only")
        only = args[k + 1].split(",")
        del args[k:k + 2]
    if "--procs" in args:
        k = args.index("--procs")
        procs = min(3, int(args[k + 1]))
        del args[k:k + 2]
    out = Path(args[0]).resolve()
    if (out / "summary.json").exists():
        sys.exit(f"{out} already holds a run: use a new directory")
    out.mkdir(parents=True, exist_ok=True)
    record = tc.run_record(SEED_BASE, OFFICIAL)
    names = [n for n in SCENARIOS if only is None or n in only]
    order_ = sorted(names, key=lambda n: -{"S1": 24, "R1": 24, "S6": 24, "S6b": 24}.get(n, 10))   # long first
    running, w0 = [], time.perf_counter()
    py = sys.executable
    while order_ or running:
        while order_ and len(running) < procs:
            n = order_.pop(0)
            log = open(out / f"{n}.log", "w")
            cmd = [py, __file__, str(out), "--scenario", n, "--seed-base", str(SEED_BASE)] + (
                ["--official"] if OFFICIAL else [])
            running.append((n, subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT), log))
        time.sleep(2)
        for item in list(running):
            if item[1].poll() is not None:
                item[2].close()
                running.remove(item)
                print(f"  {item[0]} finished ({time.perf_counter() - w0:.0f} s)", flush=True)
    results = {n: json.loads((out / n / "result.json").read_text()) for n in names if (out / n / "result.json").exists()}
    summary = {"tool": "t035_check", "run": record, "seed_base": SEED_BASE, "official": OFFICIAL,
               "scenarios_run": names, "wall_s_indicative": round(time.perf_counter() - w0, 1), "scenarios": {}}
    for n in names:
        if n not in results:
            summary["scenarios"][n] = {"ok": False, "error": "no result (the process failed)", "checks": {}}
    for n, r in results.items():
        ok = (r.get("ok") is True and not r.get("error")) if not n.startswith("R") else not r.get("error")
        checks = r.get("checks") or {}
        if r.get("error"):
            checks = {**checks, "ran": {"pass": False, "problems": [r["error"]]}}
        summary["scenarios"][n] = {"ok": ok, "error": r.get("error"), "checks": checks, "problems": r.get("problems"),
                                   "summary": r.get("summary"), "messages": r.get("messages"), "end": r.get("end"),
                                   "clock": r.get("clock"), "held_tube": r.get("held_tube"),
                                   "rack_swap": r.get("rack_swap"), "seat_errors_mm": r.get("seat_errors_mm"),
                                   "seed": r.get("seed"), "wall_s_indicative": r.get("wall_s_indicative")}
    for s_, r_ in (("S1", "R1"), ("S2", "R2")):
        if s_ in results and r_ in results and "transfers" in results[s_] and "transfers" in results[r_]:
            d = regression(results[s_], results[r_])
            summary[f"regression_{s_}_{r_}"] = {"identical": not d, "differences": d[:20],
                                                "transfers": len(results[s_]["transfers"])}
        elif s_ in names and r_ in names:
            summary[f"regression_{s_}_{r_}"] = {"identical": False, "differences": ["a run has no transfers"],
                                                "transfers": 0}
    (out / "summary.json").write_text(json.dumps(summary, indent=2, default=float))
    for n, s in summary["scenarios"].items():
        print(f"{n}: ok {s['ok']} end {s['end']} {s['summary'] and {k: s['summary'][k] for k in ('moved', 'not_moved', 'notices', 'stops')}}"
              f"{' ERROR ' + s['error'] if s['error'] else ''}{' PROBLEMS ' + str(s['problems']) if s['problems'] else ''}")
    for k in ("regression_S1_R1", "regression_S2_R2"):
        if k in summary:
            print(f"{k}: identical {summary[k]['identical']} over {summary[k]['transfers']} transfers "
                  f"{summary[k]['differences'][:3]}")


if __name__ == "__main__":
    main()
