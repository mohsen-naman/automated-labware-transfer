"""T035 step 8 (D78) check of the job runner on the item cell: cryovials and bottles under scripted operator scenarios.

Usage:
  .venv/bin/python tools/t035_items_check.py <out dir> [--only I-cryo2-normal,...] [--procs 3] [--seed-base N]
  .venv/bin/python tools/t035_items_check.py <out dir> --scenario I-cryo2-missing [--seed-base N]   one scenario here

The item cell of T034 (operator_ui/runner.py configure("items"): tools/t034_check.setup(), controller/items.py behind
cell_config.ITEM_CELL, the item cell's recoveries of tools/t034_recover.py), the same runner as the tube jobs. One
process per scenario (the item cell's settings are module switches). Per item type (2 mL cryovial, 100 mL bottle,
250 mL bottle):
  normal    every used slot of the source holder (the SBS rack's rows A and C, every pocket of a plate)
  missing   chosen slots; before line 2 a person takes one chosen item out of its source slot and off the table (the
            look before its pick finds the slot empty: a notice, the job goes on)
  blocked   chosen slots; before line 2 a person puts an item of the source that is not in the job into the
            destination slot of a later line (Destination Not Empty, D59: a notice, the item goes back to its slot)

Every report is compared with the cell's own records and with the simulator's truth (scoring only, never in the
runner):
  records   each tube row's attempts are the transfers the cell made, in order: outcome, actions, placement, working
            time and the cell's look after the place (tools/t034_recover.py after_place); every message is the one the
            runner maps the outcome to (runner.item_message_for), with the item's words
  truth     every result and final slot as the truth (the items' seat limits of tools/t034_check.py); no item lost,
            repeated or misplaced; every item outside the job where it started; no slot holding two items
  fields    no simulator-truth field in the report
  words     no banned word and no code word on the screens' texts, the printable report or the CSV; the item's words
            (vial, bottle), never "tube"
  clock     Finished - Started = working + waiting, the waiting time is the scripted operator's
  expected  the scenario's expected messages and counts
Robot contact steps are recorded (summary) and checked: none.

Evidence type: development check (D36). Not evidence; development seed base only (tools/t035_common.DEV_SEED_BASE).
Wall times are indicative. Output normally under /tmp/mas_pi_dev/T035/.
"""
import json
import re
import subprocess
import sys
import time
import traceback
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "operator_ui"), str(ROOT / "sim"), str(ROOT / "controller"), str(ROOT / "supervisor"),
                str(ROOT / "tools")]

import numpy as np  # noqa: E402

import runner as rn  # noqa: E402
import report as rp  # noqa: E402
import t035_common as tc  # noqa: E402
import t035_check as T  # noqa: E402

SEED_BASE = tc.DEV_SEED_BASE
ITEMS = ("cryo2", "bottle100", "bottle250")
KINDS = ("normal", "missing", "blocked")
SCENARIOS = tuple(f"I-{i}-{k}" for i in ITEMS for k in KINDS)
# Extra (--only): two loads with the holders swapped between them, as the tube scenario S6 (the job screen offers two
# loads for an item where these pass)
SWAP_SCENARIOS = ("I-cryo2-swap", "I-bottle100-swap", "I-bottle250-swap",
                  # and a weak grip in the carry (labelled fault injection, as tools/t034_faults.py slip_carry, with
                  # the drawn values of a development case of T034 step 5 that the cell recovered by a set-down)
                  "I-bottle100-slip", "I-bottle250-slip",
                  # and the deferral hook (T034 step 7, not on main yet): the cell's deferral of line 2 is SIMULATED
                  # here (no cell call for that attempt, labelled in the results), to check the runner's requeue
                  "I-bottle100-defer")
DEFER_LINE = 2
DEFER_REASON = "development: simulated deferral (no cell call), T034 step 7 interface"
SLIP = {"bottle100": {"window_s": 0.513, "onset_s": 0.468, "friction_scale": 0.1852, "grip_scale": 0.3952},
        "bottle250": {"window_s": 0.44, "onset_s": 0.355, "friction_scale": 0.1221, "grip_scale": 0.4824}}
RECOVERED = ("set_down_table", "dropped_repicked", "left_slot_repicked", "reseated_after_look")
SEED_OF = {n: 11 + k for k, n in enumerate(SCENARIOS + SWAP_SCENARIOS)}      # the tube scenarios use 1 to 7
CHECKS = ("records", "truth", "report_fields", "contact", "messages", "expected", "clock", "words")
SEAT_XY_MM = {"cryo2": 1.5, "bottle100": 2.0, "bottle250": 2.0}   # tools/t034_check.py SEAT_XY_MM (decision 3)
SEAT_Z_MM, SEAT_TILT_DEG = 2.0, 3.0                                 # tools/t034_check.py
IN_SLOT_XY_MM, IN_SLOT_Z_MM = 4.0, 6.0                              # an item "stands in" a slot (occupancy)
# The scenarios' slots (source = destination slot), the item taken out (missing) and the blocker and the slot it blocks
CHOSEN = {"cryo2": ["A1", "A2", "A3", "A4", "A5", "A6"], "bottle100": ["A1", "A2", "A3", "B1"],
          "bottle250": ["A1", "A2", "A3", "B1"]}
MISSING = {"cryo2": "A4", "bottle100": "A3", "bottle250": "A3"}
BLOCKED = {"cryo2": ("C6", "A5"), "bottle100": ("B3", "A3"), "bottle250": ("B3", "A3")}   # (blocker's source, dest)
INJECT_LINE = 2


def parse(name):
    _, item, kind = name.split("-")
    return item, kind


def order(name):
    item, kind = parse(name)
    src, dst = rn.ITEM_TYPES[item]["racks"]
    tubes = "all" if kind in ("normal", "swap", "slip", "defer") else [{"from": n, "to": n} for n in CHOSEN[item]]
    return {"format": "tube-transfer-job/1", "job_id": f"J-DEV-{name}", "created": "2026-12-10T14:02:00",
            "item": item, "from_rack": src, "to_rack": dst, "tubes": tubes, "slot_map": "same", "order": "rows",
            "loads": 2 if kind == "swap" else 1, "operator": "Operator 0142"}


def body_of(rack, slot):
    return f"tube_{rack}_{slot[0]}_{slot[1]}"


# ---- the simulated person (simulator side: scripted state changes) ----------------------------------------------

Cell = T.Cell


class Person(T.Person):
    """The scripted operator of one item scenario."""

    def before_tube(self, r, line):
        cx = self.cellx
        item, kind = parse(self.name)
        src, dst = rn.ITEM_TYPES[item]["racks"]
        if line == INJECT_LINE and kind == "missing":
            s = rn.slot_index(MISSING[item], src)
            cx.put_tube(body_of(src, s), (*T.OFF_CELL, 0.0), f"a person takes {MISSING[item]} out of the source")
        if line == INJECT_LINE and kind == "slip":
            rn.t8.arm_slip(r.job, "slip_carry", SLIP[item])
            cx.log.append({"t": round(float(cx.d.time), 3), "action": f"fault injection: weak grip in the carry of "
                           f"line {line} (development)", "params": SLIP[item]})
        if line == INJECT_LINE and kind == "blocked":
            b, d = BLOCKED[item]
            cx.put_tube(body_of(src, rn.slot_index(b, src)), cx.seat(dst, rn.slot_index(d, dst)),
                        f"a person puts {b} into Destination {d}")
        return None

    def swap(self, r, m):
        """A full source holder and an empty destination holder: the items placed in load 1 go back into the source
        (as tools/t035_check.py Person.swap); load 1's truth is kept for the scoring."""
        cx = self.cellx
        self.wait("swap")
        self.load_truth.append(truth_map(cx, parse(self.name)[0]))
        for (i, j) in rn.rack_slots(r.src):
            cx.put_tube(body_of(r.src, (i, j)), cx.seat(r.src, (i, j)),
                        "holder swap: a full source holder and an empty destination holder")
        for _ in range(200):                             # the items settle in their holes
            T.mujoco.mj_step(cx.m, cx.d)
        return "continue"

    def stop(self, r, m):
        self.wait("stop")
        if m["code"] in ("returned_unconfirmed", "placement_unconfirmed"):
            return "continue"                    # the operator pushes the item down and goes on
        return "stop"


# ---- truth (scoring only) --------------------------------------------------------------------------------------

def truth_map(cx, item):
    """Where every item stands: name -> (rack, (i, j), seated) or None. Simulator truth."""
    cell, d = cx.cell, cx.d
    out = {}
    seats = {(r, s): cx.seat(r, s) for r in rn.cfg.RACKS for s in rn.rack_slots(r)}
    for n in cell.tube_body:
        p = cell.tube_pos(d, n)
        tilt = cell.tube_tilt_deg(d, n)
        rack_item = rn.cfg.RACKS[n[len("tube_"):].rsplit("_", 2)[0]][0].tube.name
        lim = SEAT_XY_MM[rack_item]
        best = None
        for (r, s), st in seats.items():
            xy = float(np.linalg.norm(p[:2] - st[:2])) * 1000
            z = float(p[2] - st[2]) * 1000
            if xy <= IN_SLOT_XY_MM and abs(z) <= IN_SLOT_Z_MM:
                best = (r, s, bool(xy <= lim and abs(z) <= SEAT_Z_MM and tilt <= SEAT_TILT_DEG))
                break
        out[n] = best
    return out


def records_problems(rep, scoring, slots=None):
    """Each row's attempts against the cell's own transfer results, in order for each source slot (a deferred line's
    attempts are not consecutive in time); every message against its outcome."""
    out, k = [], 0
    src, dst = rep["job"]["from_rack"], rep["job"]["to_rack"]
    for t in rep["tubes"]:
        mine = ([x for x, sl in zip(scoring, slots) if rn.slot_name(sl, src) == t["from"]["slot"]]
                if slots is not None else scoring[k:])
        for n_, a in enumerate(t["attempts"]):
            if n_ >= len(mine):
                out.append(f"line {t['line']}: an attempt the cell has no record of")
                break
            x = mine[n_]
            k += 1
            want = {"outcome": x["outcome"], "actions": list(x["actions"]),
                    "placed_at": ([x["placed_at"][0], rn.slot_name(tuple(x["placed_at"][1]), x["placed_at"][0])]
                                  if x.get("placed_at") else None),
                    "robot_cycle_s": x.get("robot_cycle_s"),
                    "after_place": rn.after_place_of(x)}
            got = {q: a.get(q) for q in want}
            if got != want:
                out.append(f"line {t['line']}: report {got} but the cell recorded {want}")
            if t["from"]["slot"] != rn.slot_name(rn.slot_index(t["from"]["slot"], src), src):
                out.append(f"line {t['line']}: slot name {t['from']['slot']}")
        if t["to"]["rack"] != dst:
            out.append(f"line {t['line']}: destination {t['to']['rack']}")
    if k != len(scoring):
        out.append(f"the report has {k} attempts, the cell made {len(scoring)} transfers")
    return out


def message_problems(rep):
    out = []
    for t in rep["tubes"]:
        need = [(x["outcome"], ("deferred", "info") if "deferred" in x
                 else rn.item_message_for(x["outcome"], x["actions"], x.get("held_after", False)))
                for x in t["attempts"]]
        need = [(o, n) for o, n in need if n is not None]
        got = [m for m in rep["messages"] if m["id"] in t["messages"] and m.get("outcome")]
        if [(o, n[0], n[1]) for o, n in need] != [(m["outcome"], m["code"], m["level"]) for m in got]:
            out.append(f"line {t['line']}: messages {[(m['code'], m['outcome']) for m in got]} do not match the "
                       f"outcomes {need}")
    ids = [m["id"] for m in rep["messages"]]
    if len(ids) != len(set(ids)):
        out.append("a message id repeats")
    owned = {i for t in rep["tubes"] for i in t["messages"]}
    for m in rep["messages"]:
        if m.get("outcome") and m["id"] not in owned:
            out.append(f"{m['id']} has an outcome but no row")
    return out


def truth_problems(rep, cx, item, person=None):
    out = []
    src, dst = rep["job"]["from_rack"], rep["job"]["to_rack"]
    tm_all = truth_map(cx, item)
    loads = list(getattr(person, "load_truth", [])) + [tm_all]
    names = set()
    for t in rep["tubes"]:
        a, b = rn.slot_index(t["from"]["slot"], src), rn.slot_index(t["to"]["slot"], dst)
        n = body_of(src, a)
        names.add(n)
        tm, res, why = loads[t["load"] - 1].get(n), t["result"], t.get("reason")
        if res == "moved":
            ok, want = tm is not None and tm[0] == dst and tm[1] == b and tm[2], f"seated in {dst} {t['to']['slot']}"
        elif res == "unconfirmed":
            ok, want = tm is not None and tm[0] == dst and tm[1] == b, f"in {dst} {t['to']['slot']}"
        elif why in ("returned", "skipped_by_operator", "not_attempted", "precheck", "stopped") and t.get("final"):
            ok, want = tm is not None and tm[0] == src and tm[1] == a, f"in {src} {t['from']['slot']}"
        elif why in ("returned", "skipped_by_operator", "not_attempted", "precheck", "stopped"):
            ok, want = not (tm is not None and tm[0] == src and tm[1] == a), "not in its source slot"
        elif why in ("skipped", "removed_by_operator", "held", "on_table"):
            ok, want = tm is None, "in no slot"
        else:
            ok, want = False, f"a known result (got {res}, {why})"
        if not ok:
            out.append(f"line {t['line']} {t['from']['slot']}: report {res}/{why}, truth {tm}, expected {want}")
        fin = t.get("final")
        if fin and tm is not None and (fin["rack"], rn.slot_index(fin["slot"], fin["rack"])) != (tm[0], tm[1]):
            out.append(f"line {t['line']}: final {fin} but the item stands in {tm[0]} {rn.slot_name(tm[1], tm[0])}")
    scripted = {e.get("tube") for e in cx.log if e.get("tube")}
    for n, tm in tm_all.items():
        if n in names or n in scripted:
            continue
        rack, i, j = n[len("tube_"):].rsplit("_", 2)
        if tm is None or tm[0] != rack or tm[1] != (int(i), int(j)):
            out.append(f"{n} (not in the job) moved: {tm}")
    seen = {}
    for n, tm in tm_all.items():
        if tm is not None:
            seen.setdefault((tm[0], tm[1]), []).append(n)
    for slot, ns in seen.items():
        if len(ns) > 1:
            out.append(f"{slot} holds {ns}")
    s = rep["summary"]
    cnt = {r: sum(t["result"] == r for t in rep["tubes"]) for r in ("moved", "not_moved", "unconfirmed")}
    if (s["moved"], s["not_moved"], s["unconfirmed"]) != (cnt["moved"], cnt["not_moved"], cnt["unconfirmed"]):
        out.append(f"summary {s} disagrees with rows {cnt}")
    return out


def word_problems(rep, files):
    out = []
    for m in rep["messages"]:
        todo = m.get("you_do")
        text = " ".join([m.get("title") or "", m.get("happened") or "", m.get("robot_did") or "",
                         *([todo] if isinstance(todo, str) else (todo or []))])
        hits = T.banned_in(text, strict=True)
        codes = sorted(set(re.findall(r"\b\w+_\w+\b", text)))
        tube = re.findall(r"\b[Tt]ubes?\b", text.replace("Labware Transfer", ""))
        if hits or codes or tube:
            out.append(f"{m['id']} ({m['code']}) screen text: banned {hits}, code words {codes[:6]}, tube {tube[:2]}")
    for pc in rep.get("precheck", []):
        for it in pc["items"]:
            if re.search(r"\b[Tt]ubes?\b|_", it["detail"]):
                out.append(f"check item {it['name']}: {it['detail']}")
    for kind, p in files.items():
        text = Path(p).read_text(encoding="utf-8")
        hits = T.banned_in(text, strict=kind != "json")
        if hits:
            out.append(f"banned words in {kind}: {hits}")
        if kind in ("html", "csv"):
            if kind == "html":
                text = re.sub(r"<style>.*?</style>", " ", text, flags=re.S)
                text = re.sub(r"<[^>]+>", " ", text)
            codes = sorted(set(re.findall(r"\b\w+_\w+\b", text)))
            if codes:
                out.append(f"code words in {kind}: {codes[:8]}")
            tube = re.findall(r"\b[Tt]ubes?\b", text.replace("Labware Transfer", ""))   # the brand
            if tube:
                out.append(f"the word tube in {kind}: {len(tube)} times")
    return out


def _codes(rep):
    return [(m["code"], m["level"], m.get("tube"), m.get("answer")) for m in rep["messages"]]


def expected_problems(name, rep):
    item, kind = parse(name)
    s, out = rep["summary"], []
    n = len(rep["tubes"])
    looks = [a.get("after_place") for t in rep["tubes"] for a in t["attempts"]
             if (a["outcome"] or "").startswith("placed")]
    if any(x is None for x in looks):
        out.append("a placement without the cell's look after the place")
    if rep["end"] != "done":
        out.append(f"end {rep['end']}")
    if kind == "defer":
        if s["moved"] != n:
            out.append(f"moved {s['moved']} of {n}")
        t2 = rep["tubes"][DEFER_LINE - 1]
        if [bool(a.get("deferred")) for a in t2["attempts"]] != [True, False]:
            out.append(f"line {DEFER_LINE} attempts {t2['attempts']}")
        if not any(c[0] == "deferred" and c[1] == "info" for c in _codes(rep)):
            out.append(f"no deferred message: {_codes(rep)}")
        if not (t2.get("first_start_s") is not None and t2["start_s"] > rep["tubes"][-1]["start_s"]
                and "First taken" in (t2.get("note") or "")):
            out.append(f"line {DEFER_LINE}: Start {t2.get('start_s')} (first {t2.get('first_start_s')}), "
                       f"note {t2.get('note')!r}: not the time it was done, with the first time in the note")
        order = [e.get("slot") for e in rep["events"] if e.get("robot") == "look after place"]
        if not order or order[-1] != t2["to"]["slot"]:
            out.append(f"line {DEFER_LINE} was not done last: {order}")
    elif kind == "slip":
        if not any(c[0] in RECOVERED and c[1] == "info" for c in _codes(rep)):
            out.append(f"no recovery message: {_codes(rep)}")
        if s["moved"] != n:
            out.append(f"moved {s['moved']} of {n}")
    elif kind == "swap":
        if s["moved"] != n:
            out.append(f"moved {s['moved']} of {n}")
        if not any(c[0] == "rack_swap" and c[3] == "continue" for c in _codes(rep)):
            out.append(f"no holder swap message: {_codes(rep)}")
        if not all(f.get("result") == "ok" for sw in rep.get("swaps", []) for f in sw["racks"].values()):
            out.append(f"a swapped-in holder was not found: {rep.get('swaps')}")
    elif kind == "normal":
        if s["moved"] != n:
            out.append(f"moved {s['moved']} of {n}")
        if s["stops"]:
            out.append(f"{s['stops']} stops")
    elif kind == "missing":
        want = ("tube_missing", "notice", MISSING[item], "continue")
        if want not in _codes(rep):
            out.append(f"no missing notice {want}: {_codes(rep)}")
        if s["moved"] != n - 1:
            out.append(f"moved {s['moved']} of {n - 1} expected")
    else:
        d = BLOCKED[item][1]
        if not any(c[0] == "destination_occupied" and c[2] == d for c in _codes(rep)):
            out.append(f"no Destination {d} notice: {_codes(rep)}")
        if s["moved"] != n - 1:
            out.append(f"moved {s['moved']} of {n - 1} expected")
    if not any(e.get("robot") == "look after place" for e in rep["events"]):
        out.append("no look after place in the events")
    return out


# ---- one scenario ------------------------------------------------------------------------------------------------

def scenario(name, out):
    rn.configure("items")
    item, kind = parse(name)
    out = Path(out) / name
    out.mkdir(parents=True, exist_ok=True)
    w0 = time.perf_counter()
    cell = rn.build_cell(out / "cell")
    rng = np.random.default_rng([SEED_BASE, SEED_OF[name], 0])
    cond = rn.t8.Conditions(cell, rng)
    o = order(name)
    result = {"scenario": name, "order": o, "seed": [SEED_BASE, SEED_OF[name], 0], "conditions": cond.record(),
              "item_setup": rn.ITEM_SETUP}
    try:
        result.update(through_runner(name, item, cell, o, cond, out))
    except Exception as exc:  # noqa: BLE001  recorded
        result["error"] = f"{type(exc).__name__}: {exc}"
        result["trace"] = traceback.format_exc()[-3000:]
    result["wall_s_indicative"] = round(time.perf_counter() - w0, 1)
    (out / "result.json").write_text(json.dumps(result, indent=2, default=float))
    return result


def through_runner(name, item, cell, o, cond, out):
    person = Person(name)
    r = rn.Runner(cell, o, person, cond, start_time=T.START, wait_clock=person.now)
    job = r.prepare()
    person.cellx = cx = Cell(cell, job)
    scoring, slots, simulated = [], [], []
    real = rn.t7.transfer
    _, kind = parse(name)

    def recorded(*a, **k):                    # scoring only: the full result, truth included, kept out of the report
        slot = tuple(a[3])
        if (kind == "defer" and not simulated and r.current and r.current[0] == DEFER_LINE
                and getattr(a[0], "t034_defer_ok", False)):
            # development: the T034 step 7 deferral, simulated (the arm stays where it is, nothing is grasped)
            res, q = {"outcome": "deferred", "deferred": True, "defer_reason": DEFER_REASON, "actions": [],
                      "robot_cycle_s": None, "placed_at": None}, a[4]
            simulated.append({"line": DEFER_LINE, "slot": list(slot), "t": round(float(a[0].d.time), 3)})
        else:
            res, q = real(*a, **k)
        scoring.append(res)
        slots.append(slot)
        return res, q
    rn.t7.transfer = recorded
    try:
        rep = r.run()
    finally:
        rn.t7.transfer = real
    files = rp.write_all(rep, out)
    found = []
    T.walk_keys(rep, found)
    contact = sum(x.get("robot_contact_steps", 0) or 0 for x in scoring)
    problems = ([("records", x) for x in records_problems(rep, scoring, slots)]
                + [("truth", x) for x in truth_problems(rep, cx, item, person)]
                + [("report_fields", f"truth fields in the report: {found[:5]}")] * bool(found)
                + [("contact", f"robot contact: {contact} steps")] * bool(contact)
                + [("messages", x) for x in message_problems(rep)]
                + [("expected", x) for x in expected_problems(name, rep)]
                + [("clock", x) for x in T.clock_problems(rep, person)]
                + [("words", x) for x in word_problems(rep, files)])
    checks = {c: {"pass": not [x for k, x in problems if k == c], "problems": [x for k, x in problems if k == c]}
              for c in CHECKS}
    res = {"report_files": {k: str(v) for k, v in files.items()}, "summary": rep["summary"], "end": rep["end"],
           "messages": [(m["id"], m["level"], m["code"], m.get("tube"), m.get("answer"), m["title"])
                        for m in rep["messages"]],
           "after_place": [[t["line"], t["from"]["slot"], [a.get("after_place") for a in t["attempts"]]]
                           for t in rep["tubes"]],
           "person": cx.log, "problems": [f"{k}: {x}" for k, x in problems], "ok": not problems,
           "robot_contact_steps": contact, "checks": checks, "simulated_deferral": simulated,
           "clock": {k: rep["summary"][k] for k in ("job_s", "working_s", "waited_s")},
           "transfers": [{**{k: x.get(k) for k in ("tube", "outcome", "actions", "placed_at", "robot_cycle_s",
                                                   "seat_xy_err_mm", "tilt_deg", "after_place")},
                          "recovery_after_place": (x.get("recovery") or {}).get("after_place")} for x in scoring],
           "mean_robot_cycle_s": (round(float(np.mean([x["robot_cycle_s"] for x in scoring
                                                       if x.get("robot_cycle_s")])), 2) if scoring else None)}
    job.close()
    cx.restore()
    cond.restore()
    return res


def main():
    global SEED_BASE
    args = sys.argv[1:]
    SEED_BASE = tc.take_option(args, "--seed-base", int, tc.DEV_SEED_BASE)
    tc.check_seed_base(SEED_BASE, False)
    if "--scenario" in args:
        k = args.index("--scenario")
        name = args[k + 1]
        del args[k:k + 2]
        r = scenario(name, args[0])
        print(json.dumps({"scenario": name, "ok": r.get("ok"), "error": r.get("error"), "problems": r.get("problems")},
                         default=float))
        return
    only = tc.take_option(args, "--only", str, None)
    procs = min(3, tc.take_option(args, "--procs", int, 3))
    out = Path(args[0]).resolve()
    if (out / "summary.json").exists():
        sys.exit(f"{out} already holds a run: use a new directory")
    out.mkdir(parents=True, exist_ok=True)
    record = tc.run_record(SEED_BASE, False)
    names = [n for n in SCENARIOS + SWAP_SCENARIOS if (only is None and n in SCENARIOS)
             or (only is not None and n in only.split(","))]
    todo = sorted(names, key=lambda n: (not n.endswith("normal"), n))       # the long ones first
    running, w0 = [], time.perf_counter()
    while todo or running:
        while todo and len(running) < procs:
            n = todo.pop(0)
            log = open(out / f"{n}.log", "w")
            cmd = [sys.executable, __file__, str(out), "--scenario", n, "--seed-base", str(SEED_BASE)]
            running.append((n, subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT), log))
        time.sleep(2)
        for it in list(running):
            if it[1].poll() is not None:
                it[2].close()
                running.remove(it)
                print(f"  {it[0]} finished ({time.perf_counter() - w0:.0f} s)", flush=True)
    summary = {"tool": "t035_items_check", "run": record, "seed_base": SEED_BASE, "scenarios_run": names,
               "wall_s_indicative": round(time.perf_counter() - w0, 1), "scenarios": {}}
    for n in names:
        p = out / n / "result.json"
        if not p.exists():
            summary["scenarios"][n] = {"ok": False, "error": "no result (the process failed)", "checks": {}}
            continue
        r = json.loads(p.read_text())
        checks = r.get("checks") or {}
        if r.get("error"):
            checks = {**checks, "ran": {"pass": False, "problems": [r["error"]]}}
        summary["scenarios"][n] = {"ok": r.get("ok") is True and not r.get("error"), "error": r.get("error"),
                                   "checks": checks, "problems": r.get("problems"), "summary": r.get("summary"),
                                   "messages": r.get("messages"), "end": r.get("end"),
                                   "after_place": r.get("after_place"), "contact": r.get("robot_contact_steps"),
                                   "mean_robot_cycle_s": r.get("mean_robot_cycle_s"), "seed": r.get("seed"),
                                   "wall_s_indicative": r.get("wall_s_indicative")}
    (out / "summary.json").write_text(json.dumps(summary, indent=2, default=float))
    for n, s in summary["scenarios"].items():
        sm = s.get("summary") or {}
        print(f"{n}: ok {s['ok']} end {s.get('end')} moved {sm.get('moved')} of {sm.get('planned')} notices "
              f"{sm.get('notices')} stops {sm.get('stops')} info {sm.get('info')} cycle {s.get('mean_robot_cycle_s')}"
              f"{' ERROR ' + s['error'] if s.get('error') else ''}"
              f"{' PROBLEMS ' + str(s['problems'][:4]) if s.get('problems') else ''}")


if __name__ == "__main__":
    main()
