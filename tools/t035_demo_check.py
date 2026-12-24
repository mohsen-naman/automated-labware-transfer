"""T035 step 7b development check of the full interactive demo (operator_ui/demo/, D77): the composed jobs against real
jobs, and the page in a browser.

  .venv/bin/python tools/t035_demo_check.py jobs <jobs dir> [--n 20] [--items 0] [--seed-base N] [--job-seed N]
                                                [--official] [--procs 3]
  .venv/bin/python tools/t035_demo_check.py compare <demo dir> <jobs dir> <out dir>
  .venv/bin/python tools/t035_demo_check.py browser <demo dir> <out dir>

jobs      runs N real jobs (the job runner on the simulated cell, tools/t035_demo_measure.py run, at most --procs at
          once) with the cell conditions of the demo's library (the seed base's (base, 1, 0) and (base, 2, 0)): a mix
          as the step 7a measurement, plus Stop: 15 and 50 mL, all slots or chosen ones, 1 or 2 loads, Pause before a
          tube, Stop before a tube. The jobs are drawn from a generator seeded by --job-seed (default JOB_SEED, the
          development list); an official check uses a fresh job seed, never the development list. --official refuses
          the development seed base (t035_common.check_seed_base, as record_library.py). Both are recorded in
          jobs.json and in each job's run record. A job folder can be resumed: a job whose log exists is not
          started again.
compare   composes each job in the demo's engine (engine.js, run in Node from the built folder's data, the same code
          the page runs) with the same choices and compares (docs/T035-design.md section 12, the accepted tolerances):
            exact     outcome (the job's end), every tube's slots, result, end place, camera verdict, note, messages and
                      robot record, the waiting time
            boundary  each tube boundary's job time within BOUNDARY_EACH_S of the real one relative to the previous
                      boundary, the job's end within JOB_END_S
            cycle     every robot cycle time within CYCLE_S
            path      the arm at 30 Hz of simulated time, each stretch (each tube, and the moves between) aligned at its
                      start: every joint within PATH_DEG (same wrist branch), the tool point within PATH_MM
            finish    the job time and the finish time within JOB_END_S
            fields    the report (JSON), the CSV and the printable report equal apart from the times
browser   the built page in headless Chrome, as a visitor, every control tapped (screens, the 3D view, downloads),
          from file:// (1440 x 900) and from a static web folder (390 x 844); see Visitor.
"""
import csv
import datetime as dt
import gzip
import io
import json
import math
import random
import re
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
for p in (str(ROOT / "tools"), str(ROOT / "operator_ui"), str(ROOT / "operator_ui" / "demo")):
    if p not in sys.path:
        sys.path.insert(0, p)
import t035_common as tc  # noqa: E402

JOB_SEED = 3503577
BOUNDARY_EACH_S, JOB_END_S, CYCLE_S, PATH_DEG, PATH_MM = 0.05, 0.30, 0.05, 2.0, 10.0
TIME_KEYS = {"t_job_s", "wall", "answered_wall", "start_s", "cell_time_s", "robot_cycle_s", "finished", "job_s",
             "working_s", "tube_time_s"}
HZ = 30
SLOTS = {15: [f"{'ABCD'[i]}{j + 1}" for i in range(4) for j in range(6)], 50: [f"{'ABC'[i]}{j + 1}" for i in range(3) for j in range(4)],
         # step 9: the item cell's holders (the SBS rack's rows A and C; the plates' 2 x 3 pockets)
         "cryo2": [f"{r}{c}" for r in "AC" for c in range(1, 7)],
         "bottle100": [f"{'AB'[i]}{j + 1}" for i in range(2) for j in range(3)],
         "bottle250": [f"{'AB'[i]}{j + 1}" for i in range(2) for j in range(3)]}
ITEM_TYPES = ("cryo2", "bottle100", "bottle250")
ITEM_SEED_OFFSET = 9                 # the item jobs' own generator: job seed + this (the tube list stays as before)
NODE = "node"


# ---- jobs ----------------------------------------------------------------------------------------------------------

def job_list(n, job_seed=JOB_SEED, n_items=0):
    """A mix drawn from job_seed: sizes alternate; every fifth job of each kind: plain, Pause, Stop, 2 loads, 2 loads
    with Pause or Stop; slots all or chosen (2 to 8). Step 9: then n_items item jobs (i00, i01, ...), the item types in
    turn, the same kinds, from their own generator (job seed + ITEM_SEED_OFFSET), so the tube jobs are as before."""
    return _mix(n, random.Random(job_seed), lambda i: 15 if i % 2 == 0 else 50, "j") + \
        (_mix(n_items, random.Random(job_seed + ITEM_SEED_OFFSET), lambda i: ITEM_TYPES[i % 3], "i") if n_items else [])


def _mix(n, rng, type_of, prefix):
    out = []
    for i in range(n):
        size = type_of(i)
        names = SLOTS[size]
        kind = i % 5
        allslots = rng.random() < 0.3
        slots = "all" if allslots else sorted(rng.sample(names, rng.randint(2, min(8, len(names)))), key=names.index)
        n_t = len(names) if allslots else len(slots)
        loads = 2 if kind >= 3 else 1
        lines = n_t * loads
        pause = stop = None
        if kind == 1 or (kind == 4 and i % 2 == 0):
            pause = rng.randint(2, lines)
        if kind == 2 or (kind == 4 and i % 2 == 1):
            stop = rng.randint(2, lines)
        out.append({"name": f"{prefix}{i:02d}", "size": size, "slots": slots, "loads": loads, "pause": pause, "stop": stop})
    return out


def cmd_jobs(args):
    n = tc.take_option(args, "--n", int, 20)
    n_items = tc.take_option(args, "--items", int, 0)          # step 9: item jobs (the three types in turn)
    base = tc.take_option(args, "--seed-base", int, tc.DEV_SEED_BASE)
    procs = min(3, tc.take_option(args, "--procs", int, 3))
    job_seed = tc.take_option(args, "--job-seed", int, JOB_SEED)
    official = tc.take_flag(args, "--official")
    # step 10, development only: a part of the list (--only j07,i08; --where size=50,loads=2), the names kept
    only = tc.take_option(args, "--only", str, None)
    where = tc.take_option(args, "--where", str, None)
    if len(args) != 1:
        sys.exit(__doc__)
    tc.check_seed_base(base, official)
    if official and (only or where):
        sys.exit("--only and --where are for development checks: refused with --official")
    if official and job_seed == JOB_SEED:
        sys.exit(f"job seed {JOB_SEED} is the development job list: refused with --official")
    out = Path(args[0]).resolve()
    out.mkdir(parents=True, exist_ok=True)
    jobs = job_list(n, job_seed, n_items)
    if only:
        jobs = [j for j in jobs if j["name"] in only.split(",")]
    if where:
        for kv in where.split(","):
            k, v = kv.split("=")
            jobs = [j for j in jobs if str(j[k]) == v]
    jf = out / "jobs.json"
    if jf.exists():
        old = json.loads(jf.read_text())
        if (old["seed_base"], old["job_seed"], old.get("official"), old["jobs"]) != (base, job_seed, official, jobs):
            sys.exit(f"{out} holds another job list: use a new directory")
    jf.write_text(json.dumps({"seed_base": base, "job_seed": job_seed, "official": official,
                              "run": tc.run_record(base, official), "jobs": jobs}, indent=1))
    # a job already started in this folder (its log exists) is not started again: the run can be resumed, and jobs
    # still running from an earlier start count towards --procs
    queue, running = [j for j in jobs if not (out / f"{j['name']}.log").exists()], []

    def elsewhere():
        r = subprocess.run(["pgrep", "-f", f"t035_demo_measure.py run {out}"], capture_output=True, text=True)
        return max(0, len(r.stdout.split()) - len(running))
    t0 = time.time()
    while queue or running:
        while queue and len(running) + elsewhere() < procs:
            j = queue.pop(0)
            cmd = [sys.executable, str(ROOT / "tools" / "t035_demo_measure.py"), "run", str(out / f"{j['name']}.json.gz"),
                   "--size", str(j["size"]), "--slots", "all" if j["slots"] == "all" else ",".join(j["slots"]),
                   "--loads", str(j["loads"]), "--seed-base", str(base)] + (["--official"] if official else [])
            if j["pause"]:
                cmd += ["--pause", str(j["pause"])]
            if j["stop"]:
                cmd += ["--stop", str(j["stop"])]
            log = open(out / f"{j['name']}.log", "w")
            running.append((subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT), j, log))
        time.sleep(1)
        for item in list(running):
            pr, j, log = item
            if pr.poll() is None:
                continue
            running.remove(item)
            log.close()
            print(f"[{time.time() - t0:6.0f} s] {j['name']} exit {pr.returncode}: " +
                  (out / f"{j['name']}.log").read_text().strip().splitlines()[-1], flush=True)


# ---- compare -------------------------------------------------------------------------------------------------------

COMPOSE_JS = r"""
const fs = require("fs");
const E = require(process.argv[2]);
const demo = process.argv[3], jobs = JSON.parse(fs.readFileSync(process.argv[4], "utf8")), out = process.argv[5];
const css = JSON.parse(fs.readFileSync(demo + "/report-css.js", "utf8").replace(/^window\.TT_REPORT_CSS = /, "").replace(/;\s*$/, ""));
(async () => {
  const lib = {};
  for (const z of ["15", "50", "cryo2", "bottle100", "bottle250"]) {
    if (!fs.existsSync(demo + "/data-" + z + ".js")) continue;
    const t = fs.readFileSync(demo + "/data-" + z + ".js", "utf8");
    lib[z] = await E.unpack(t.match(/= "([A-Za-z0-9+\/=]+)";/)[1]);
  }
  for (const j of jobs) {
    const script = { pause_before: j.pause ? [j.pause] : [], stop_before: j.stop || null };
    let res;
    try {
      const job = E.compose(lib[String(j.order.item || j.order.tube_size_ml)], j.order, script, new Date(2026, 11, 10, 10, 0, 0), 30);
      const rep = job.report();
      res = { report: rep, marks: job.marks, samples: job.samples, csv: E.toCSV(rep), html: E.toHTML(rep, css) };
    } catch (e) { res = { error: String(e && e.stack || e) }; }
    fs.writeFileSync(out + "/" + j.name + ".composed.json", JSON.stringify(res));
  }
})();
"""


def strip_times(o):
    if isinstance(o, dict):
        return {k: strip_times(v) for k, v in o.items() if k not in TIME_KEYS}
    if isinstance(o, list):
        return [strip_times(x) for x in o]
    return o


def diff(a, b, path="", out=None, limit=8):
    out = [] if out is None else out
    if len(out) >= limit:
        return out
    if isinstance(a, dict) and isinstance(b, dict):
        for k in sorted(set(a) | set(b)):
            if k not in a or k not in b:
                out.append(f"{path}.{k}: only in {'real' if k in a else 'composed'}")
            else:
                diff(a[k], b[k], f"{path}.{k}", out, limit)
    elif isinstance(a, list) and isinstance(b, list):
        if len(a) != len(b):
            out.append(f"{path}: {len(a)} items, composed {len(b)}")
        for k, (x, y) in enumerate(zip(a, b)):
            diff(x, y, f"{path}[{k}]", out, limit)
    elif a != b:
        out.append(f"{path}: {json.dumps(a)[:80]} != {json.dumps(b)[:80]}")
    return out


def mask_html(h):
    h = re.sub(r"\d\d:\d\d:\d\d", "T", h)
    h = re.sub(r"\d+ min \d\d s|\b\d+ s\b|\d+\.\d s", "X", h)
    return h


def csv_rows(text):
    rows = list(csv.DictReader(io.StringIO(text.lstrip("\ufeff"))))
    return [{k: v for k, v in r.items() if k not in ("Start (s)", "Time (s)")} for r in rows]


def runs(seq):
    """[(line, [(t, q)])]: the stretches of equal line (None between tubes)."""
    out = []
    for t, q, line in seq:
        if not out or out[-1][0] != line:
            out.append((line, []))
        out[-1][1].append((t, q))
    return out


class Kin:
    def __init__(self):
        import mujoco
        import runner as rn
        rn.configure()
        self.mj = mujoco
        self.cell = rn.build_cell(Path(tempfile.mkdtemp(prefix="t035kin")))
        self.m = self.cell.model
        self.d = mujoco.MjData(self.m)
        s = self.cell.ik.site
        self.site = s if isinstance(s, (int, np.integer)) else self.m.site(s).id

    def tcp(self, q):
        self.d.qpos[self.cell.ik.qadr] = q
        self.mj.mj_kinematics(self.m, self.d)
        return self.d.site_xpos[self.site].copy()


def interp(ts, qs, t):
    k = int(np.searchsorted(ts, t, side="right")) - 1
    if k < 0:
        return qs[0]
    if k >= len(ts) - 1:
        return qs[-1]
    f = (t - ts[k]) / (ts[k + 1] - ts[k])
    return qs[k] + (qs[k + 1] - qs[k]) * f


def compare_job(real, comp, kin):
    res = {"problems": []}
    bad = res["problems"].append
    R, C = real["report"], comp["report"]
    # exact
    if R["end"] != C["end"]:
        bad(f"exact: end {R['end']} != {C['end']}")
    tr = [strip_times(t) for t in R["tubes"]]
    tcmp = [strip_times(t) for t in C["tubes"]]
    d = diff(tr, tcmp, "tubes")
    if d:
        bad("exact: tubes " + "; ".join(d))
    if R["summary"]["waited_s"] != C["summary"]["waited_s"]:
        bad(f"exact: waiting {R['summary']['waited_s']} != {C['summary']['waited_s']}")
    # fields: the whole report apart from the times, the CSV, the printable report
    d = diff(strip_times(R), strip_times(C), "report")
    res["fields_report"] = d
    if d:
        bad("fields: report " + "; ".join(d))
    import report as rp
    if csv_rows(rp.to_csv(R)) != csv_rows(comp["csv"]):
        bad("fields: CSV differs")
    if mask_html(rp.to_html(R)) != mask_html(comp["html"]):
        a, b = mask_html(rp.to_html(R)), mask_html(comp["html"])
        k = next((i for i in range(min(len(a), len(b))) if a[i] != b[i]), min(len(a), len(b)))
        bad(f"fields: printable report differs at {k}: {a[k - 40:k + 40]!r} / {b[k - 40:k + 40]!r}")
    # boundaries
    rb = {m["line"]: m["job_s"] for m in real["marks"] if m["kind"] == "boundary"}
    cb = {m["line"]: m["job_s"] for m in comp["marks"] if m["kind"] == "boundary"}
    if sorted(rb) != sorted(cb):
        bad(f"exact: tube boundaries at lines {sorted(rb)} != {sorted(cb)}")
    lines = sorted(set(rb) & set(cb))
    dev = [cb[k] - rb[k] for k in lines]
    each = max([abs(dev[0])] + [abs(dev[i] - dev[i - 1]) for i in range(1, len(dev))]) if dev else 0.0
    res["boundary_each_s"] = round(each, 4)
    res["boundary_max_s"] = round(max((abs(x) for x in dev), default=0.0), 4)
    if each > BOUNDARY_EACH_S:
        bad(f"boundary: {each:.3f} s")
    # cycle
    cyc = [abs(a["robot_cycle_s"] - b["robot_cycle_s"]) for t1, t2 in zip(R["tubes"], C["tubes"])
           for a, b in zip(t1["attempts"], t2["attempts"])]
    res["cycle_s"] = round(max(cyc, default=0.0), 4)
    if res["cycle_s"] > CYCLE_S:
        bad(f"cycle: {res['cycle_s']} s")
    # finish and job time
    js = abs((R["summary"]["job_s"] or 0) - (C["summary"]["job_s"] or 0))
    fin = abs((dt.datetime.fromisoformat(R["finished"]) - dt.datetime.fromisoformat(C["finished"])).total_seconds()) \
        if R["finished"] and C["finished"] else 0.0
    res["job_s"], res["finish_s"] = round(js, 4), round(fin, 4)
    if js > JOB_END_S or fin > JOB_END_S:
        bad(f"finish: job time {js:.3f} s, finish {fin:.3f} s")
    # path
    rr = runs([(s["t"], np.array(s["q"]), s["line"]) for s in real["samples"]])
    cr = runs([(s[0], np.array(s[2]), s[3]) for s in comp["samples"]])
    if [x[0] for x in rr] != [x[0] for x in cr]:
        bad(f"path: stretches {[x[0] for x in rr][:12]} != {[x[0] for x in cr][:12]}")
    # each stretch starts at the runner's own mark: a tube where it begins, the move after a tube where the tube ends
    # (the samples fall on a grid, so a stretch's first sample can be up to one sample after its start)
    def starts(marks, key):
        st = {("tube", m["line"]): m[key] for m in marks if m["kind"] == "tube_start"}
        st.update({("after", m["line"]): m[key] for m in marks if m["kind"] == "tube_end"})
        return st
    rs_, cs_ = starts(real["marks"], "t"), starts(comp["marks"], "sim")
    worst_deg, worst_mm, where = 0.0, 0.0, None
    prev = None
    for (line, a), (_, b) in zip(rr, cr):
        ta = np.array([x[0] for x in a])
        qa = np.array([x[1] for x in a])
        key = ("tube", line) if line is not None else ("after", prev)
        t0a, t0b = (0.0, 0.0) if key == ("after", None) else (rs_.get(key, ta[0]), cs_.get(key, b[0][0]))   # the job's start
        prev = line if line is not None else prev
        for t, q in b:
            u = t - t0b
            if u > ta[-1] - t0a + 1e-9:
                break
            qr = interp(ta, qa, t0a + u)
            dg = float(np.max(np.abs(np.degrees(q - qr))))
            if dg > worst_deg:
                worst_deg, where = dg, (line, round(u, 3))
            mm = float(np.linalg.norm(kin.tcp(q) - kin.tcp(qr))) * 1000
            worst_mm = max(worst_mm, mm)
    res["path_deg"], res["path_mm"], res["path_worst_at"] = round(worst_deg, 3), round(worst_mm, 2), where
    if worst_deg > PATH_DEG or worst_mm > PATH_MM:
        bad(f"path: {worst_deg:.2f} deg, {worst_mm:.1f} mm at line {where}")
    return res


def cmd_compare(args):
    demo, jobs_dir, out = (Path(a).resolve() for a in args[:3])
    if out.exists() and any(out.iterdir()):
        sys.exit(f"{out} is not empty: use a new directory")
    out.mkdir(parents=True, exist_ok=True)
    jl = json.loads((jobs_dir / "jobs.json").read_text())
    jobs, real = [], {}
    for j in jl["jobs"]:
        p = jobs_dir / f"{j['name']}.json.gz"
        if not p.exists():
            print(f"{j['name']}: no real job", flush=True)
            continue
        with gzip.open(p, "rt") as f:
            real[j["name"]] = json.load(f)
        jobs.append({**j, "order": real[j["name"]]["order"]})
    (out / "jobs.json").write_text(json.dumps(jobs))
    (out / "compose.cjs").write_text(COMPOSE_JS)
    t0 = time.time()
    subprocess.run([NODE, str(out / "compose.cjs"), str(demo / "engine.js"), str(demo), str(out / "jobs.json"), str(out)],
                   check=True)
    compose_wall = time.time() - t0
    kin = Kin()
    results = {}
    for j in jobs:
        comp = json.loads((out / f"{j['name']}.composed.json").read_text())
        desc = (f"{j['size'] if j['size'] in ITEM_TYPES else str(j['size']) + ' mL'}, {'all' if j['slots'] == 'all' else len(j['slots'])} slots, {j['loads']} load(s)"
                + (f", Pause before {j['pause']}" if j["pause"] else "") + (f", Stop before {j['stop']}" if j["stop"] else ""))
        if "error" in comp:
            results[j["name"]] = {"job": desc, "problems": [f"composition failed: {comp['error'][:300]}"]}
        else:
            results[j["name"]] = {"job": desc, **compare_job(real[j["name"]], comp, kin)}
        r = results[j["name"]]
        print(f"{j['name']} {desc}: {'pass' if not r['problems'] else 'FAIL'} " +
              " ".join(f"{k} {r[k]}" for k in ("boundary_each_s", "boundary_max_s", "cycle_s", "job_s", "path_deg", "path_mm")
                       if k in r), flush=True)
        for p in r["problems"]:
            print("    ", p, flush=True)
    worst = {k: max((r.get(k, 0) for r in results.values()), default=0) for k in
             ("boundary_each_s", "boundary_max_s", "cycle_s", "job_s", "finish_s", "path_deg", "path_mm")}
    summary = {"run": tc.run_record(jl["seed_base"], bool(jl.get("official"))), "job_seed": jl.get("job_seed"),
               "jobs": len(results),
               "pass": sum(1 for r in results.values() if not r["problems"]), "worst": worst,
               "tolerances": {"boundary_each_s": BOUNDARY_EACH_S, "job_end_s": JOB_END_S, "cycle_s": CYCLE_S,
                              "path_deg": PATH_DEG, "path_mm": PATH_MM},
               "compose_wall_s_indicative": round(compose_wall, 1), "results": results}
    summary["all_pass"] = summary["pass"] == summary["jobs"] == len(jl["jobs"]) and summary["jobs"] >= 20   # every listed job
    (out / "summary.json").write_text(json.dumps(summary, indent=1))
    print(f"{summary['pass']} of {summary['jobs']} jobs pass; worst {worst}; all pass: {summary['all_pass']}")


# ---- browser -------------------------------------------------------------------------------------------------------

def cmd_browser(args):
    import t035_demo_browser as db
    db.main(args)


def main():
    args = sys.argv[1:]
    if not args:
        sys.exit(__doc__)
    cmd = args.pop(0)
    {"jobs": cmd_jobs, "compare": cmd_compare, "browser": cmd_browser}.get(cmd, lambda a: sys.exit(__doc__))(args)


if __name__ == "__main__":
    main()
