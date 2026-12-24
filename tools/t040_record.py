"""T040 (D87): replay one job of an item-cell run deterministically, record it, and check it against the run's record.

Usage:
  .venv/bin/python tools/t040_record.py <run dir> <item> <kind> <index> [--out DIR]
    <run dir>  the directory one item-cell tool wrote: tools/t034_check.py (clean jobs: setup.json, jobs.jsonl) or
               tools/t034_faults.py (fault cases: setup.json, cases.jsonl); for an official run, e.g.
               benchmark/runs/<YYYYMMDD-HHMM>-T039b-clean/clean_bottle100
    <item>     cryo2, bottle100 or bottle250
    <kind>     clean, or a fault kind of the run (missing, blocked, moved, ...)
    <index>    the clean job's index, or the fault case's index
    --out DIR  write <tag>_replay.json and <tag>_tape.npz there (default: print the check only)

Evidence type: rendered media are made from this replay (tools/t040_render.py). The replay itself is a
re-simulation, not a new result: it must reproduce the run's record exactly, or nothing is rendered.

How it replays. The item cell and its settings are set up exactly as the run's tool does it (t034_check.setup(), then
t034_check.build(); for a fault run also t034_faults.GRIP_BY_WEIGHT from its setup.json), and the job is run by the
run tool's own function with the run's seed base, item, kind and index:
  clean   t034_check.run_job(cell, item, index, seed_base, n), n = the number of picks in the job's record (the tool
          draws n from its running count; the record's picks are those n);
  moved   t034_faults.run_moved_case(cell, seed_base, item, index, layout), layout the default layout for a run made
          with --layout default (as the tool passes it), else none;
Layout: a run made with --layout default is built on the default layout (t034_layout.build_cell); a clean run made
with --layout random is rebuilt per job from the job row's own layout record (build_cell on the recorded racks and
park pose), and the rebuilt layout record (positions, park pose, hidden slots) is part of the compared row. A fault
run on drawn layouts is not replayed yet.
  other   t034_faults.run_fault_case(cell, seed_base, item, kind, index).
Each job draws its own conditions from np.random.default_rng([seed base, item, (kind,) index]) and runs on fresh
MjData, so a single job replays alone in a new process.

The recorder only observes (t014_render_compare.Tape, wrapped around t008_study.new_job as t014 does): every
SNAP_DT simulated seconds the joint positions, the pinch position and the controller's phase, every check trip, and
every change of a body's pose in the model (a moved holder). It also keeps the job's drawn fill per item
(t008_study.Conditions.fill, the mass the simulation gives each item; the renderer draws the liquid at that level)
and the supervisor's memory log (simulated times of each check).

The check. After the job, the replayed record is compared with the run's record (jobs.jsonl or cases.jsonl):
every recorded field except wall_s (host time), exact equality after the same JSON encoding the tool used; for a
clean job this covers every transfer (outcome, placement, errors, cycle times, ...). The replay's settings are
compared with the run's setup.json (settings and fast_settings; grip_by_weight for faults). A job that does not match
is reported "mismatch" and the renderer refuses it.

Simulator ground truth (body poses) is recorded for rendering only; nothing here feeds the controller or supervisor.
"""
import json
import math
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "sim"), str(ROOT / "controller"), str(ROOT / "supervisor"), str(ROOT / "tools")]

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

import cell_config as cfg  # noqa: E402
import t008_study as t8  # noqa: E402
import t014_render_compare as R14  # noqa: E402
import t034_check as T  # noqa: E402
import t034_faults as F  # noqa: E402

NOT_COMPARED = ("wall_s",)
ITEMS = tuple(T.PAIRS)
STATE = {}                    # the one item cell of this process: {"cell", "setup", "kind"}


# --- the cell, set up as the run's tool does it --------------------------------------------------------------------
def load_setup(run):
    return json.loads((Path(run) / "setup.json").read_text())


def run_kind(run):
    """"clean" for a t034_check run (jobs.jsonl), "faults" for a t034_faults run (cases.jsonl)."""
    run = Path(run)
    if (run / "jobs.jsonl").exists():
        return "clean"
    if (run / "cases.jsonl").exists():
        return "faults"
    raise FileNotFoundError(f"{run}: neither jobs.jsonl nor cases.jsonl")


def cell_for(run, scratch, layout=None):
    """The item cell, set up once per process exactly as the run's tool does it (T.setup wraps module functions, so
    it runs once; with the run's own item list, as the tool calls it: a tube run sets up the tube cell, step 14).
    Returns (cell, the replay's setup record, setup check against the run's setup.json).

    layout: for a run made with --layout random, the job's own layout record (its row's "layout"). The cell is then
    rebuilt from that record with t034_layout.build_cell, as the run tool's serviceable_cell builds the layout it
    keeps; the record carries the park pose, so build_cell takes it and recomputes the hidden slots from it."""
    setup = load_setup(run)
    kind = run_kind(run)
    mode = setup.get("layout")
    if "settings" not in STATE:
        import inspect
        # the run tool's call: setup(names) since T034 step 14 (a tube run's cell), setup() before it
        rec = T.setup(setup.get("items")) if inspect.signature(T.setup).parameters else T.setup()
        if kind == "faults":
            F.GRIP_BY_WEIGHT = setup.get("grip_by_weight", True)
        Path(scratch).mkdir(parents=True, exist_ok=True)
        STATE.update(settings=rec, fast=t8.fast_settings(), kind=kind, grip=F.GRIP_BY_WEIGHT, mode=mode)
    if STATE["mode"] != mode:
        raise ValueError(f"one layout mode per process: {STATE['mode']!r} set up, {mode!r} asked")
    if mode is None:
        if "cell" not in STATE:
            STATE.update(cell=T.build(Path(scratch)), layout=None)
    elif mode == "default":
        if "cell" not in STATE:
            # t034_check --layout default (T034 step 10 on): the default layout (D89) built by t034_layout.build_cell,
            # as the run tool does it at every step since 10 (step 12's serviceable_cell returns exactly this for
            # the default layout); each job's row carries its layout record
            import t034_layout as L
            cell, lrec = L.build_cell(L.default_layout(), Path(scratch), T.build)
            # t034_faults --layout default passes the case's layout to run_moved_case (its free direction draws the
            # move): L.for_job("default", ...) = default_layout() up to T039e's commit, the layout record since step
            # 12; both give the same free directions
            STATE.update(cell=cell, layout=lrec, moved_layout=L.default_layout())
    elif mode == "random":
        if kind != "clean":
            raise NotImplementedError("a drawn layout is replayed for clean jobs only (t034_check --layout random)")
        if not layout or layout.get("name") != "drawn":
            raise ValueError("a drawn-layout run's job row has no drawn layout record")
        key = json.dumps(layout, sort_keys=True)
        if STATE.get("layout_key") != key:
            import t034_layout as L
            # the drawn layout as t034_layout.draw returned it (the record's own fields; "park" is the park pose
            # build_cell chose, so it is the only candidate here), built as serviceable_cell builds it
            drawn = {k: layout[k] for k in ("name", "cell", "racks", "spots", "free", "draw_tries", "park")
                     if k in layout}
            cell, lrec = L.build_cell(drawn, Path(scratch), T.build)
            # the layouts serviceable_cell refused before this one were never built into this job's cell: their
            # record is taken from the run (only jobs without refused draws are chosen for the stills)
            lrec["refused"] = layout.get("refused", [])
            STATE.update(cell=cell, layout=lrec, layout_key=key)
    else:
        raise NotImplementedError(f"layout {mode!r}")
    mine = {"settings": STATE["settings"], "fast_settings": STATE["fast"]}
    if kind == "faults":
        mine["grip_by_weight"] = STATE["grip"]
    diffs = {}
    for k, v in mine.items():
        a, b = norm(v), setup.get(k)
        if a != b:
            diffs[k] = sorted(x for x in (set(a) | set(b or {})) if (a or {}).get(x) != (b or {}).get(x)) \
                if isinstance(a, dict) and isinstance(b, dict) else {"replay": a, "run": b}
    return STATE["cell"], {"status": "matched" if not diffs else "mismatch", "diffs": diffs,
                           "fields": sorted(mine)}


def norm(x):
    """The JSON encoding the item tools write with (t034_faults: default=str; t034_check: plain, so str never
    applies), read back."""
    return json.loads(json.dumps(x, default=str))


# --- records ---------------------------------------------------------------------------------------------------------
def load_record(run, item, kind, index):
    run = Path(run)
    fname = "jobs.jsonl" if kind == "clean" else "cases.jsonl"
    with open(run / fname) as fh:
        for line in fh:
            r = json.loads(line)
            if r.get("item") == item and r.get("index") == index and (kind == "clean" or r.get("kind") == kind):
                return r
    raise KeyError(f"{item} {kind} {index} not in {run / fname}")


def check_record(row, record):
    """Exact comparison of the replayed record with the run's (every recorded field but NOT_COMPARED)."""
    a, b = norm(row), record
    fields = [k for k in b if k not in NOT_COMPARED]
    diffs = {k: {"replay": a.get(k), "record": b.get(k)} for k in fields if a.get(k) != b.get(k)}
    if "transfers" in diffs:
        ra, rb = a.get("transfers") or [], b["transfers"]
        diffs["transfers"] = {"count": [len(ra), len(rb)], "differ": [
            {"transfer": i, "fields": sorted(k for k in set(x) | set(y) if x.get(k) != y.get(k))}
            for i, (x, y) in enumerate(zip(ra, rb)) if x != y]}
    return {"status": "matched" if not diffs else "mismatch", "diffs": diffs, "fields_compared": fields,
            "fields_not_in_record": sorted(k for k in a if k not in b)}


# --- the replay ------------------------------------------------------------------------------------------------------
def replay(run, item, kind, index, scratch="/tmp/mas_pi_dev/T040/_cell"):
    """Replay one job of the run. Returns a dict with the check, the tape (R14.Tape), the memory log, the fills,
    the replayed row and the record."""
    run = Path(run)
    if item not in ITEMS:
        raise ValueError(f"item {item!r}: one of {ITEMS}")
    setup = load_setup(run)
    seed_base = setup["seed_base"]
    if item not in setup.get("items", []):
        raise ValueError(f"{item} not in the run's items {setup.get('items')}")
    if (kind == "clean") != (run_kind(run) == "clean"):
        raise ValueError(f"kind {kind!r} does not fit a {run_kind(run)} run")
    record = load_record(run, item, kind, index)
    cell, setup_check = cell_for(run, scratch, record.get("layout"))
    holder, saved = {}, t8.new_job

    def new_job(c, cond, extra_shift=None):
        job = saved(c, cond, extra_shift)
        holder.update(job=job, tape=R14.Tape(c, job), cond=cond)
        return job
    t8.new_job = new_job
    started = time.perf_counter()
    error = None
    try:
        if kind == "clean":
            row = T.run_job(cell, item, index, seed_base, len(record["picks"]))
        elif kind == "moved":
            row = F.run_moved_case(cell, seed_base, item, index, STATE.get("moved_layout"))
        else:
            row = F.run_fault_case(cell, seed_base, item, kind, index)
    except Exception as exc:  # noqa: BLE001  reported as a failed replay
        row, error = {}, f"{type(exc).__name__}: {exc}"
    finally:
        t8.new_job = saved
    if error is None and STATE.get("layout") is not None:
        row["layout"] = STATE["layout"]     # as t034_check adds it to the job's row
    check = check_record(row, record) if error is None else {"status": "error", "error": error}
    job, tape, cond = holder.get("job"), holder.get("tape"), holder.get("cond")
    return {"run": str(run), "item": item, "kind": kind, "index": index, "seed_base": seed_base,
            "check": check, "setup_check": setup_check, "row": row, "record": record,
            "wall_s": round(time.perf_counter() - started, 1), "tape": tape,
            "memory": [dict(r) for r in job.mem.records] if job else [],
            "fills": {k: float(v) for k, v in cond.fill.items()} if cond else {},
            "slip_log": getattr(job, "slip_log", None) if job else None,
            "matched": check["status"] == "matched" and setup_check["status"] == "matched"}


def summary(rep):
    """One line per replay, as the renderer and the CLI print it."""
    r = rep["record"]
    if rep["kind"] == "clean":
        nums = {"transfers": len(r.get("transfers", [])),
                "placed_ok": sum(bool(t.get("placed_ok")) for t in r.get("transfers", [])),
                "outcomes": sorted({t.get("outcome") for t in r.get("transfers", [])})}
    else:
        nums = {"class": r.get("class"), "outcome": r.get("outcome"), "seat_xy_err_mm": r.get("seat_xy_err_mm")}
    c = rep["check"]
    return (f"replay {rep['item']} {rep['kind']} {rep['index']} (seed base {rep['seed_base']}): record {c['status']}, "
            f"setup {rep['setup_check']['status']}, {rep['wall_s']} s; {nums}"
            + (f" diffs {json.dumps(c.get('diffs'), default=str)[:600]}" if c.get("diffs") else "")
            + (f" setup diffs {json.dumps(rep['setup_check']['diffs'], default=str)[:400]}"
               if rep["setup_check"]["diffs"] else "") + (f" {c['error']}" if c.get("error") else ""))


def item_tilts(cell, qpos):
    """Every item's tilt from the vertical (degrees) and base height (m) in one state (rendering checks only)."""
    m = cell.model
    out = {}
    for name, b in cell.tube_body.items():
        a = m.jnt_qposadr[m.body_jntadr[b]]
        w, x, y, z = qpos[a + 3:a + 7]
        cz = 1 - 2 * (x * x + y * y)                 # the body z axis' vertical component
        out[name] = (math.degrees(math.acos(min(1.0, abs(float(cz))))), float(qpos[a + 2]))
    return out


def save(rep, out):
    """<tag>_replay.json (check, records, memory, fills) and <tag>_tape.npz (the recorded states)."""
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    tag = f"{rep['item']}_{rep['kind']}_{rep['index']}"
    tape = rep["tape"]
    phases = sorted({p for p in tape.phase if p is not None})
    np.savez_compressed(out / f"{tag}_tape.npz", t=np.array(tape.t), qpos=np.array(tape.qpos),
                        pinch=np.array(tape.pinch), phase=np.array([phases.index(p) if p is not None else -1
                                                                    for p in tape.phase]),
                        pose_t=np.array([p[0] for p in tape.poses]), pose_pos=np.array([p[1] for p in tape.poses]),
                        pose_quat=np.array([p[2] for p in tape.poses]))
    keep = {k: v for k, v in rep.items() if k != "tape"}
    keep.update(phase_names=phases, trips=tape.trips, snap_dt=R14.SNAP_DT, snapshots=len(tape.t))
    (out / f"{tag}_replay.json").write_text(json.dumps(keep, indent=1, default=str))
    return tag


def main():
    args = sys.argv[1:]
    out = None
    if "--out" in args:
        k = args.index("--out")
        out = args[k + 1]
        del args[k:k + 2]
    if len(args) != 4:
        sys.exit(__doc__)
    run, item, kind, index = args[0], args[1], args[2], int(args[3])
    rep = replay(run, item, kind, index)
    print(summary(rep), flush=True)
    if out:
        print("wrote", save(rep, out))
    sys.exit(0 if rep["matched"] else 1)


if __name__ == "__main__":
    main()
