"""T035 demo Layout (D106, the owner's request of 16 Dec 2026): the recorded set the article's static demo shows on its
Layout screen, and the jobs it runs on the drawn layouts. Development by default; --official for the registered run.

  .venv/bin/python tools/t035_demo_layouts.py <out dir> --seed-base N [--draw-seed N] [--n 2] [--port 8137]
      [--only checks,libraries,cells] [--stop-at HH:MM] [--cell items|tubes] [--own T035,T052] [--procs 1]
      [--chain] [--checks-from <recording>] [--lib-types 15|bottle100,...] [--official]

--cell items (the default; T052c's recording) records the item cell's layouts as described below. --cell tubes (the
owner's request of 17 Dec 2026: the tube jobs get layouts too) records the tube cell's in the same way, with three
differences: the types are the two tube sizes (15, 50: the server's tube_size_ml), the drawn layouts come from the
tube cell's six racks (tools/t034_layout.TUBE_HOLDERS, the draw stream (draw seed, 5, 1)) and are named "Random layout
<n>" with the slug "tubes-layout-<n>", and no refused examples are checked (the demo lists none). layouts.json then
holds "cell": "tubes". --own: the run's own protocols for the seed guard (default T035,T052).

Libraries (owner, 17 Dec 2026: on a Random layout the job options are those of the Standard layout): each drawn
layout's library is recorded as the standard libraries are (record_library.py with loads 1 and 2, every reached state,
max states 250), with the layout; --procs workers at once (default 1, at most 3). --chain records the earlier one-load
chain instead (T052c's libraries; the demo build no longer takes them). --checks-from <recording>: no checks here;
the layouts and their recorded checks are that recording's layouts.json (it must have passed, be of the same cell and
have the same official flag; its path, SHA-256 and run records go into summary.json), and this run records the
libraries and scenes for them (--only libraries,cells), with this run's seed base.
Libraries and scenes are recorded for the first --n drawn layouts. --lib-types (development samples only, refused with
--official): the libraries hold only these types of the cell; summary.json then says "sample": true.

checks     one server (operator_ui/server.py, --seed <seed base>) and its HTTP API, as the screens use it:
           - the standard layout, checked for each item type;
           - drawn layouts (tools/t034_layout.draw from the draw seed) checked for each item type, a layout refused for
             one type is recorded with its texts and the next one drawn, until --n are accepted for all three (at
             most MAX_DRAWS); each accepted layout is named "Random layout <n>", with where its holders stand on the screen
             (the operator's side is the front);
           - the three refused layouts of T049b part c (too close, out of reach, off the spots), checked for each type.
           layouts.json: every layout's places (as the Layout screen's file: holder -> spot id or [x, y]), the cell's
           form (t034: what the server builds the cell with), and per type the check's result, its texts (exactly the
           server's) and the park pose; every refused draw with its texts.
libraries  for each accepted drawn layout: operator_ui/demo/record_library.py --layout (loads 1 and 2; see
           Libraries below) into lib-<slug>/; summary.json gives per type its states and the workers' summed wall time
cells      for each accepted drawn layout: operator_ui/demo/export_cell.py --cell items --layout --key <slug> into
           cell-<slug>.json (the scenes "<type>@<slug>")
Each step runs one process (or one server) at a time, under the caller's nice; each server's whole process group is
stopped at the end. Before each process the tool waits while free memory (memory_pressure) is under MEM_START %.
--official: the output must be a new folder under benchmark/runs/, the tracked tree clean, --seed-base not the
development base nor a registered one (t035_common.check_seed_base), and the draw seed not the development one.
summary.json: the run record, each step's processes and exit codes, the counts, and pass.
"""
import json
import math
import re
import os
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "operator_ui"), str(ROOT / "tools"), str(ROOT / "sim"), str(ROOT / "controller")]
import numpy as np  # noqa: E402

import t035_common as tc  # noqa: E402
from t035_layout_check import Server, layout_file, drawn  # noqa: E402

PY = sys.executable
OWN = ("T035", "T052")              # the seed guard: T052 is this recording's official protocol (main 697c366)
TYPES = ("cryo2", "bottle100", "bottle250")
PAIRS = {"cryo2": ("c2_src", "c2_dst"), "bottle100": ("b100_src", "b100_dst"), "bottle250": ("b250_src", "b250_dst"),
         15: ("r15_src", "r15_dst"), 50: ("r50_src", "r50_dst")}
HOLDER_WORDS = {"cryo2": "vials", "bottle100": "100 mL", "bottle250": "250 mL",   # as the Layout screen's tiles
                15: "15 mL", 50: "50 mL"}
# per cell: the types (as the server's check takes them), the draw stream's last key, the drawn layouts' slug prefix,
# whether the refused examples are checked, and the cell's name for export_cell.py
CELL = {"items": {"types": TYPES, "stream": 0, "slug": "layout-", "refused": True},
        "tubes": {"types": (15, 50), "stream": 1, "slug": "tubes-layout-", "refused": False}}
DEV_DRAW_SEED = 35020
MAX_DRAWS = 40
# Memory gates (% free, memory_pressure). Owner, 17 Dec: settable per run with T035_MEM_START / T035_MEM_PAUSE;
# the run record (summary.json) keeps the values used.
MEM_START = int(os.environ.get("T035_MEM_START", "45"))   # % free memory to start (or resume) a process
MEM_PAUSE = int(os.environ.get("T035_MEM_PAUSE", "30"))   # % free memory under which a running process is paused (SIGSTOP)
REFUSED = [                          # T049b part c (tools/t035_layout_check.part_c): the destination 100 mL plate
    ("Too close", "gap", "FL-far"),
    ("Out of reach", "reach", [0.566, -0.566]),
    ("Off the spots", "spot", [0.40, -0.36]),
]
SIDE = ["right", "back right", "back", "back left", "left", "front left", "front", "front right"]


STOP_AT = [None]                    # --stop-at: a wall-clock time (time.time()) by which everything has stopped


class Deadline(Exception):
    pass


def check_deadline():
    if STOP_AT[0] is not None and time.time() >= STOP_AT[0]:
        raise Deadline("--stop-at reached")


def free_mem():
    try:
        out = subprocess.run(["memory_pressure"], capture_output=True, text=True, timeout=30).stdout
        return int(re.search(r"free percentage:\s*(\d+)", out).group(1))
    except Exception:  # noqa: BLE001
        return 100


def blender():
    """A Blender render on this Mac (another project's): nothing of this tool runs beside it."""
    if os.environ.get("T035_ALLOW_BLENDER") == "1":     # owner, 16 Dec: may run beside a render; the memory gates stay
        return False
    return subprocess.run(["pgrep", "-qi", "blender"]).returncode == 0


def wait_memory(log):
    while True:
        f, b = free_mem(), blender()
        if f >= MEM_START and not b:
            return f
        log(f"free memory {f} %, Blender {'running' if b else 'not running'}: waiting")
        for _ in range(6):
            check_deadline()
            time.sleep(10)


def side(xy):
    """Where a place is on the Layout screen (x to the right, y away from the operator): one of eight words."""
    a = math.degrees(math.atan2(xy[1], xy[0])) % 360
    return SIDE[int(((a + 22.5) % 360) // 45)]


def name_of(xy, types=TYPES):
    """A drawn layout's name from where its holders stand: for each type its two holders' sides."""
    parts = []
    for k in types:
        sides = list(dict.fromkeys(side(xy[h]) for h in PAIRS[k]))
        w = HOLDER_WORDS[k]
        parts.append(f"{w[:1].upper() + w[1:] if not parts else w} {' and '.join(sides)}")   # not capitalize(): "15 mL"
    return ", ".join(parts)


def gate(srv, log):
    """Between two checks: the server's whole process group is stopped (SIGSTOP) while Blender runs or free memory is
    under MEM_PAUSE %, until it is back to MEM_START % with Blender gone."""
    import os
    import signal
    check_deadline()
    f, b = free_mem(), blender()
    if f >= MEM_PAUSE and not b:
        return
    os.killpg(srv.proc.pid, signal.SIGSTOP)
    log(f"server paused (free memory {f} %, Blender {'running' if b else 'not running'})")
    try:
        wait_memory(log)
    finally:
        os.killpg(srv.proc.pid, signal.SIGCONT)
    log("server resumed")


def checks(out, port, seed_base, draw_seed, n, log, cell="items"):
    import layout as lay
    cf = CELL[cell]
    types = cf["types"]
    srv = Server(out / "server", port, extra=["--seed", str(seed_base)])
    chk = srv.check

    def gated(f, k):
        gate(srv, log)
        return chk(f, k)
    srv.check = gated
    res = {"standard": None, "drawn": [], "refused_draws": [], "refused": []}
    try:
        res["info"] = srv.get("/api/layouts")          # what the Layout screen draws, as the server gives it
        info = res["info"]["cells"][cell]
        base = info["builtin"]
        res["standard"] = {"name": base["name"], "holders": base["holders"], "builtin": True,
                           "checks": {str(k): strip_check(srv.check(base, k)) for k in types}}
        rng = np.random.default_rng([draw_seed, 5, cf["stream"]])
        for i in range(MAX_DRAWS):
            if len(res["drawn"]) >= n:
                break
            places = drawn(cell, rng)
            f = layout_file(f"Draw {i + 1}", cell, places)
            ck = {}
            for k in types:
                ck[str(k)] = strip_check(srv.check(f, k))
                if ck[str(k)]["result"] != "pass":
                    break
            if any(c["result"] != "pass" for c in ck.values()):
                res["refused_draws"].append({"draw": i + 1, "holders": places, "checks": ck})
                log(f"draw {i + 1}: refused ({[(k, c['texts']) for k, c in ck.items() if c['result'] != 'pass']})")
                continue
            r = lay.resolve(f)
            k = len(res["drawn"]) + 1
            name, where = f"Random layout {k}", name_of(r["xy"], types)   # the list's name; where its holders stand
            entry = {"draw": i + 1, "name": name, "where": where, "slug": f"{cf['slug']}{k}", "holders": places,
                     "t034": lay.to_t034(r), "checks": ck}
            res["drawn"].append(entry)
            log(f"draw {i + 1}: accepted as {name}: {where}")
        for title, rule, place in (REFUSED if cf["refused"] else ()):
            f = layout_file(title, "items", {**base["holders"], "b100_dst": place})
            ck = {k: strip_check(srv.check(f, k)) for k in TYPES}
            res["refused"].append({"name": title, "rule": rule, "holders": f["holders"], "checks": ck,
                                   "pass": all(c["result"] == "fail" and c["rules"] == [rule] for c in ck.values())})
    finally:
        srv.close()
    if cell != "items":
        res["cell"] = cell
    res["pass"] = (len(res["drawn"]) == n and all(r["pass"] for r in res["refused"])
                   and all(c["result"] == "pass" for c in res["standard"]["checks"].values()))
    return res


def strip_check(c):
    probs = c.get("problems") or []
    return {"result": c.get("result"), "texts": [p["text"] for p in probs], "rules": [p["rule"] for p in probs],
            "park": c.get("park"), "seconds": c.get("seconds")}


def run(cmd, logfile, log):
    wait_memory(log)
    log("run: " + " ".join(map(str, cmd)))
    with open(logfile, "w") as lf:
        import os
        import signal
        p = subprocess.Popen(list(map(str, cmd)), stdout=lf, stderr=subprocess.STDOUT, start_new_session=True)
        paused = False
        try:
            while p.poll() is None:
                time.sleep(20)
                check_deadline()
                f, b = free_mem(), blender()
                if not paused and (f < MEM_PAUSE or b):
                    os.killpg(p.pid, signal.SIGSTOP)
                    paused = True
                    log(f"paused (free memory {f} %, Blender {'running' if b else 'not running'})")
                elif paused and f >= MEM_START and not b:
                    os.killpg(p.pid, signal.SIGCONT)
                    paused = False
                    log(f"resumed (free memory {f} %)")
            return p.returncode
        except BaseException:
            os.killpg(p.pid, signal.SIGCONT)
            os.killpg(p.pid, signal.SIGTERM)
            raise


def main():
    args = sys.argv[1:]
    official = tc.take_flag(args, "--official")
    seed_base = tc.take_option(args, "--seed-base", int)
    draw_seed = tc.take_option(args, "--draw-seed", int, DEV_DRAW_SEED)
    n = tc.take_option(args, "--n", int, 2)
    port = tc.take_option(args, "--port", int, 8137)
    only = tc.take_option(args, "--only", default="checks,libraries,cells").split(",")
    stop_at = tc.take_option(args, "--stop-at", str, None)
    cell = tc.take_option(args, "--cell", str, "items")
    own = tuple(tc.take_option(args, "--own", str, ",".join(OWN)).split(","))
    procs = tc.take_option(args, "--procs", int, 1)
    chain = tc.take_flag(args, "--chain")
    checks_from = tc.take_option(args, "--checks-from", str, None)
    lib_types = tc.take_option(args, "--lib-types", str, None)
    if lib_types and official:
        sys.exit("--lib-types: a development sample, refused with --official")
    if checks_from and "checks" in only:
        sys.exit("--checks-from: give --only libraries,cells (the checks are the other recording's)")
    if stop_at:
        import datetime as dt
        h, m = map(int, stop_at.split(":"))
        STOP_AT[0] = dt.datetime.now().replace(hour=h, minute=m, second=0, microsecond=0).timestamp()
    if len(args) != 1 or seed_base is None or cell not in CELL:
        sys.exit(__doc__)
    out = Path(args[0]).resolve()
    if official:
        if draw_seed == DEV_DRAW_SEED:
            sys.exit(f"draw seed {draw_seed} is the development one: refused with --official")
        if (ROOT / "benchmark" / "runs").resolve() not in out.parents:
            sys.exit("--official: the output must be a new folder under benchmark/runs/")
        if out.exists() and any(out.iterdir()):
            sys.exit("--official: the output folder exists already (never overwrite a run)")
        if tc.git("status", "--porcelain", "--untracked-files=no"):
            sys.exit("--official: the tracked tree is not clean")
    tc.check_seed_base(seed_base, official, own=own)
    out.mkdir(parents=True, exist_ok=True)
    sp = out / "summary.json"
    summary = json.loads(sp.read_text()) if sp.exists() else {}
    summary.setdefault("runs", []).append({**tc.run_record(seed_base, official), "draw_seed": draw_seed, "n": n,
                                           "only": only, "cell": cell,
                                           "mem_start": MEM_START, "mem_pause": MEM_PAUSE,
                                           "allow_blender": os.environ.get("T035_ALLOW_BLENDER") == "1"})
    logp = out / "progress.log"

    def log(msg):
        line = time.strftime("%H:%M:%S ") + msg
        print(line, flush=True)
        with open(logp, "a") as f:
            f.write(line + "\n")

    def save():
        sp.write_text(json.dumps(summary, indent=1, default=str))
    save()
    lp = out / "layouts.json"
    if checks_from:
        import hashlib
        src = Path(checks_from).resolve()
        ssum = json.loads((src / "summary.json").read_text())
        srec = json.loads((src / "layouts.json").read_text())
        if not ssum.get("pass") or not srec.get("pass"):
            sys.exit(f"--checks-from: {src} did not pass")
        if any(bool(r.get("official")) != official for r in ssum["runs"]):
            sys.exit(f"--checks-from: {src} does not match this run (official {official})")
        if srec.get("cell", "items") != cell:
            sys.exit(f"--checks-from: {src} is of the {srec.get('cell', 'items')} cell, not {cell}")
        if lp.exists() and lp.read_bytes() != (src / "layouts.json").read_bytes():
            sys.exit(f"{lp} exists and differs from {src}'s")
        lp.write_bytes((src / "layouts.json").read_bytes())
        summary["checks_from"] = {"dir": str(src), "layouts_sha256": hashlib.sha256(lp.read_bytes()).hexdigest(),
                                  "runs": ssum["runs"], "accepted": [d["name"] for d in srec["drawn"]]}
        save()
    if "checks" in only:
        wait_memory(log)
        t0 = time.time()
        res = checks(out, port, seed_base, draw_seed, n, log, cell)
        res["wall_s"] = round(time.time() - t0, 1)
        lp.write_text(json.dumps(res, indent=1))
        summary["checks"] = {"pass": res["pass"], "accepted": [d["name"] for d in res["drawn"]],
                             "refused_draws": len(res["refused_draws"]), "refused_cases": [
                                 {"name": r["name"], "pass": r["pass"], "texts": r["checks"]["bottle100"]["texts"]}
                                 for r in res["refused"]], "wall_s": res["wall_s"]}
        save()
        if not res["pass"]:
            sys.exit("checks did not pass: see layouts.json")
    res = json.loads(lp.read_text())
    if res.get("cell", "items") != cell:
        sys.exit(f"{lp} is of the {res.get('cell', 'items')} cell, not {cell}")
    types = CELL[cell]["types"]
    if lib_types:
        want = lib_types.split(",")
        if not set(want) <= {str(z) for z in types}:
            sys.exit(f"--lib-types {lib_types}: not types of the {cell} cell")
        types = [z for z in types if str(z) in want]
    drawn_rec = res["drawn"][:n]
    summary["sample"] = bool(lib_types) or len(drawn_rec) < len(res["drawn"])
    off = ["--official"] if official else []
    for step in ("libraries", "cells"):
        if step not in only:
            continue
        rows = []
        for d in drawn_rec:
            lf = out / f"layout-{d['slug']}.json"
            lf.write_text(json.dumps(d["t034"]))
            t0 = time.time()
            if step == "libraries":
                cmd = [PY, ROOT / "operator_ui" / "demo" / "record_library.py", out / f"lib-{d['slug']}",
                       "--seed-base", seed_base, "--sizes", ",".join(map(str, types)),
                       *(["--loads", "1", "--chain"] if chain else ["--loads", "1,2"]), "--procs", procs,
                       "--layout", lf, "--own", ",".join(own), *off]
            else:
                cmd = [PY, ROOT / "operator_ui" / "demo" / "export_cell.py", out / f"cell-{d['slug']}.json",
                       "--seed-base", seed_base, "--cell", cell, "--layout", lf, "--key", d["slug"],
                       "--own", ",".join(own), *off]
            rc = run(cmd, out / f"{step}-{d['slug']}.log", log)
            row = {"slug": d["slug"], "exit": rc, "wall_s": round(time.time() - t0, 1)}
            if step == "libraries":            # every worker must have finished: the library's own log is empty
                mp = out / f"lib-{d['slug']}" / "manifest.json"
                row["library_log"] = json.loads(mp.read_text())["log"] if mp.exists() else ["no manifest"]
                if mp.exists():                # per type: states, and the workers' summed wall time (indicative)
                    man = json.loads(mp.read_text())
                    row["states"] = man.get("states")
                    row["worker_s_by_type"] = {}
                    for z in man["sizes"]:
                        tot = 0.0
                        for ld in sorted((mp.parent / str(z)).glob("L*/index.json")):
                            tot += sum(v.get("wall_s") or 0 for v in json.loads(ld.read_text())["states"].values())
                        row["worker_s_by_type"][str(z)] = round(tot, 1)
                if row["library_log"] and rc == 0:
                    row["exit"] = 1
            rows.append(row)
            log(f"{step} {d['slug']}: exit {row['exit']}" + (f" ({'; '.join(row['library_log'])})"
                                                                  if row.get("library_log") else ""))
            summary[step] = rows
            save()
    summary["pass"] = bool(res.get("pass")) and all(r["exit"] == 0 for s in ("libraries", "cells")
                                                     for r in summary.get(s, []))
    save()
    log("all pass" if summary["pass"] else "NOT all pass")
    sys.exit(0 if summary["pass"] else 1)


if __name__ == "__main__":
    main()
