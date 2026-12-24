"""T035 step L1 (D106): holder layouts through the operator interface (operator_ui/server.py), checked as an operator
would use them. Development runs by default; --official for the registered run (T049).

  .venv/bin/python tools/t035_layout_check.py <out dir> [--only a,b,c,d] [--port 8135]
      [--types tube15,tube50,bottle100,bottle250,cryo2] [--per-type 3] [--offset-types bottle100,bottle250,cryo2]
      [--main <older checkout>] [--seed-base N] [--draw-seed N] [--official]

Each part starts its own server (the tube cell in the server process, the item cell in a second one: two processes;
run the tool under nice) with --seed <seed base> (the jobs' conditions) and --score-truth (scoring.json next to each
report: the items' true seats, scoring only), talks to it over its HTTP API as the screens do, and stops its whole
process group at the end.
  a  for every type: the same job (every position, the standard layout) on the --main checkout's server (no layout:
     the interface before Layout) and on this one, where the job names the standard layout after a check of a drawn
     layout made the cell rebuild (so the standard layout goes through t034_layout.build_cell and apply()). The
     reports must be equal apart from wall times (WALL) and the layout record. Jobs run in the same order on both
     servers, so each job has the same conditions.
  b  for every type: --per-type layouts drawn by tools/t034_layout.py (the 16 spots, 30 mm gaps) from the draw seed,
     each checked on the server (a refused draw is recorded with its reasons and the next one drawn, as
     serviceable_cell does; at most MAX_DRAWS per type), saved, and one job with every position run on it. Clean: the
     job done, every item moved, no stop and no notice; worst seat error from scoring.json.
  c  bad layouts refused with their reason (too close, out of reach, off the spots) and a job naming one refused
     before anything moves; with the development switch --dev-measured-places, places off the spots for the cell's
     own rules. No code word in any refusal text.
  d  for every --offset-types type: its destination holder put dx mm off along x before the job (the server's
     --dev-offset-per-job, labelled in each report), for dx in OFFSETS_MM, on the standard layout and on that type's
     first accepted drawn layout (from b, else drawn and checked here). Expected: 0 and 5 mm corrected, the job clean;
     10 mm corrected and clean, or reported at the start with nothing moved (at the clamp, the job's own holder
     jitter decides); 15 and 20 mm reported at the start (the racks item of the check before the first move), the
     operator presses Back, nothing moved.
--official: the output must be a new folder under benchmark/runs/, the tracked tree clean, --seed-base given (not the
development base nor a registered one: t035_common.check_seed_base) and the draw seed not the development one.
summary.json: the run record, then per part and type the counts, every refusal text, per job moved/total, stops,
notices, worst seat error and check times, and pass.
"""
import json
import os
import subprocess
import sys
import time
import urllib.error
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "operator_ui"), str(ROOT / "tools"), str(ROOT / "sim"), str(ROOT / "controller")]
import numpy as np  # noqa: E402

import t034_layout as L  # noqa: E402
import t035_common as tc  # noqa: E402

PY = sys.executable
WALL = ("wall", "answered_wall", "started", "finished", "created", "waited_s", "job_s", "t_job_s", "start_s",
        "first_start_s", "wall_s")
DEV_DRAW_SEED = 35010
KINDS = {"tube15": 15, "tube50": 50, "bottle100": "bottle100", "bottle250": "bottle250", "cryo2": "cryo2"}
PAIRS = {"tube15": ("r15_src", "r15_dst"), "tube50": ("r50_src", "r50_dst"), "bottle100": ("b100_src", "b100_dst"),
         "bottle250": ("b250_src", "b250_dst"), "cryo2": ("c2_src", "c2_dst")}
SEAT_LIMIT_MM = {"tube15": 2.0, "tube50": 2.0, "bottle100": 2.0, "bottle250": 2.0, "cryo2": 1.5}  # t034_check
OFFSETS_MM = (0, 5, 10, 15, 20, -20)
MAX_DRAWS = 30
OPT = {"seed": tc.DEV_SEED_BASE}           # set by main(): the jobs' seed base for every server


class Server:
    def __init__(self, folder, port, extra=(), root=ROOT):
        self.folder, self.port = Path(folder), port
        self.folder.mkdir(parents=True, exist_ok=True)
        env = dict(os.environ, PYTHONDONTWRITEBYTECODE="1", OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1",
                   VECLIB_MAXIMUM_THREADS="1", MKL_NUM_THREADS="1")
        cmd = [PY, str(Path(root) / "operator_ui" / "server.py"), "--port", str(port),
               "--reports", str(self.folder / "reports"), *extra]
        if root == ROOT:
            cmd += ["--layouts", str(self.folder / "layouts")]
        self.cmd = cmd
        self.proc = subprocess.Popen(cmd, stdout=open(self.folder / "server.log", "w"), stderr=subprocess.STDOUT,
                                     env=env, cwd=str(self.folder), start_new_session=True)
        self.wait(lambda s: (s.get("cells") or {}).get("tubes") == "ready" and
                  (s.get("cells") or {}).get("items") == "ready" and s.get("phase") == "idle", 600, "cells ready")

    def get(self, path):
        return json.load(urllib.request.urlopen(f"http://127.0.0.1:{self.port}{path}", timeout=30))

    def post(self, path, body):
        req = urllib.request.Request(f"http://127.0.0.1:{self.port}{path}", json.dumps(body).encode(),
                                     {"Content-Type": "application/json"})
        try:
            return json.load(urllib.request.urlopen(req, timeout=30))
        except urllib.error.HTTPError as e:
            return {"http": e.code, **json.load(e)}

    def status(self):
        for _ in range(50):
            try:
                return self.get("/api/status")
            except OSError:
                time.sleep(0.5)
        raise RuntimeError("server not answering")

    def wait(self, cond, timeout, what):
        t0 = time.time()
        while time.time() - t0 < timeout:
            if self.proc.poll() is not None:
                raise RuntimeError(f"server ended while waiting for {what}")
            try:
                s = self.get("/api/status")
                if cond(s):
                    return s
            except OSError:
                pass
            time.sleep(1.0)
        raise RuntimeError(f"timeout: {what}")

    def check(self, layout, kind):
        body = {"layout": layout, **({"tube_size_ml": kind} if isinstance(kind, int) else {"item": kind})}
        r = self.post("/api/layout/check", body)
        if r.get("state") == "done" or "error" in r:
            return r
        cid = r["id"]
        s = self.wait(lambda s: (s.get("layout_check") or {}).get("id") == cid and
                      s["layout_check"].get("state") == "done", 900, "layout check")
        return s["layout_check"]

    def job(self, kind, layout_name, job_id, answers=None, offset=None):
        """Run one job (all positions, 1 load) and answer the robot's questions as an operator who changes nothing:
        Start; on a check problem, answers['precheck'] (default start_anyway); on a stop, Stop job."""
        answers = answers or {}
        body = {"tubes": "all", "loads": 1, "operator": "Check", "job_id": job_id,
                **({"tube_size_ml": kind} if isinstance(kind, int) else {"item": kind})}
        if layout_name is not None:
            body["layout"] = layout_name
        if offset is not None:                       # [holder, dx m, dy m]: the server's --dev-offset-per-job
            body["dev_holder_offset"] = list(offset)
        r = self.post("/api/job", body)
        if not r.get("ok"):
            return {"refused_at_post": r}
        asked, t0 = [], time.time()
        while time.time() - t0 < 3600:
            s = self.status()
            if s.get("job_refused") and s["job_refused"].get("job_id") == job_id:
                return {"refused": s["job_refused"], "asked": asked}
            done = self.folder / "reports" / job_id / "report.json"
            if ((s.get("phase") == "report" and (s.get("report") or {}).get("job", {}).get("job_id") == job_id)
                    or (s.get("phase") == "idle" and done.is_file())):     # a job cancelled before any move: idle
                sc = done.parent / "scoring.json"
                return {"report": json.loads(done.read_text()), "asked": asked,
                        "scoring": json.loads(sc.read_text()) if sc.is_file() else None}
            if s.get("phase") == "error":
                return {"error": s.get("error"), "asked": asked}
            q = s.get("question")
            if q and (not asked or asked[-1]["id"] != q["id"]):
                b = {"ready": "start", "precheck": answers.get("precheck", "start_anyway"), "stop": "stop",
                     "held": "stop", "area_clear": "stop", "attention": "stop", "paused": "resume",
                     "swap": "stop"}[q["kind"]]
                m = q.get("message") or {}
                asked.append({"id": q["id"], "kind": q["kind"], "button": b, "title": m.get("title"),
                              "happened": m.get("happened"),
                              "check": [(i["name"], i["result"], i["detail"]) for i in (q.get("check") or {}).get("items", [])]})
                self.post("/api/answer", {"id": q["id"], "button": b})
            time.sleep(0.4)
        return {"error": "timeout", "asked": asked}

    def new(self):
        self.post("/api/new", {})

    def close(self):
        """Stop the server and its item cell process (its own process group: the spawned child is not left behind)."""
        import signal
        try:
            os.killpg(self.proc.pid, signal.SIGTERM)
            self.proc.wait(20)
        except (ProcessLookupError, subprocess.TimeoutExpired):
            try:
                os.killpg(self.proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass


def cell_of(kind):
    return "tubes" if isinstance(KINDS[kind], int) else "items"


def layout_file(name, cell, places):
    return {"format": "labware-layout/1", "name": name, "cell": cell, "holders": places}


def drawn(cell, rng):
    d = L.draw(rng, L.HOLDERS if cell == "items" else L.TUBE_HOLDERS)
    return {n: f"{s[0]}-{s[1]}" for n, s in d["spots"].items()}


def server(folder, port, extra=(), root=ROOT):
    ex = ["--seed", str(OPT["seed"])] + (["--score-truth"] if root == ROOT else [])
    return Server(folder, port, extra=[*ex, *extra], root=root)


def strip(x):
    if isinstance(x, dict):
        return {k: strip(v) for k, v in x.items() if k not in WALL and k not in ("layout",)}
    if isinstance(x, list):
        return [strip(v) for v in x]
    return x


def diff(a, b, path=""):
    out = []
    if isinstance(a, dict) and isinstance(b, dict):
        for k in sorted(set(a) | set(b)):
            if k not in a or k not in b:
                out.append(f"{path}/{k}: only in {'b' if k not in a else 'a'}")
            else:
                out += diff(a[k], b[k], f"{path}/{k}")
    elif isinstance(a, list) and isinstance(b, list):
        if len(a) != len(b):
            out.append(f"{path}: length {len(a)} != {len(b)}")
        for k, (x, y) in enumerate(zip(a, b)):
            out += diff(x, y, f"{path}[{k}]")
    elif a != b:
        out.append(f"{path}: {str(a)[:80]} != {str(b)[:80]}")
    return out


def job_row(j, kind):
    """One job's result: end, moved/total, stops, notices, worst seat error (scoring.json), what was asked."""
    rep = j.get("report")
    if rep is None:
        return {"end": None, "error": j.get("error") or j.get("refused") or j.get("refused_at_post"), "clean": False}
    s = rep["summary"]
    seats = [r["seat_xy_mm"] for r in (j.get("scoring") or {}).get("rows", []) if r.get("seat_xy_mm") is not None
             and r.get("result") in ("moved", "unconfirmed")]
    looks = [i for c in rep.get("precheck", []) if c.get("phase") in ("look", "transfer") for i in c["items"]
             if i["name"] == "racks" and (i["result"] == "fix" or c.get("phase") == "look")]
    looks = [i for i in looks if i["result"] == "fix"] or looks
    row = {"end": rep["end"], "moved": s["moved"], "total": s["planned"], "stops": s["stops"], "notices": s["notices"],
           "info": s["info"], "unconfirmed": s["unconfirmed"], "working_s": s["working_s"],
           "worst_seat_mm": max(seats) if seats else None, "seat_limit_mm": SEAT_LIMIT_MM[kind],
           "attempted": any(t["attempts"] for t in rep["tubes"]),
           "asked": [(q["kind"], q["button"]) for q in j.get("asked", [])],
           "messages": [(m["level"], m["title"]) for m in rep.get("messages", [])],
           "racks_at_start": looks[:1], "park": (rep.get("layout") or {}).get("park"),
           "reported_in": [c.get("phase") for c in rep.get("precheck", []) if c.get("result") == "fix"],
           "worst_seat_any_mm": max([r["seat_xy_mm"] for r in (j.get("scoring") or {}).get("rows", [])
                                     if r.get("seat_xy_mm") is not None], default=None)}
    row["clean"] = bool(row["end"] == "done" and row["moved"] == row["total"] and not row["stops"]
                        and not row["notices"] and (row["worst_seat_mm"] is None
                                                    or row["worst_seat_mm"] <= SEAT_LIMIT_MM[kind]))
    return row


# ---- a: the standard layout gives the job of before ----------------------------------------------------------------

def part_a(out, port, main_root, types):
    res = {}
    srv = server(out / "main", port, root=main_root)
    try:
        ja = {}
        for k in types:
            srv.new()
            ja[k] = srv.job(KINDS[k], None, f"J-A-{k}")
    finally:
        srv.close()
    srv = server(out / "branch", port)
    try:
        builtin = {c: srv.get("/api/layouts")["cells"][c]["builtin"] for c in ("items", "tubes")}
        jb, checks = {}, {}
        for i, k in enumerate(types):
            other = layout_file("other", cell_of(k), drawn(cell_of(k), np.random.default_rng([OPT["draw"], 0, i])))
            checks[k] = {"other": srv.check(other, KINDS[k]).get("result")}   # the cell is rebuilt with another layout
            srv.new()
            jb[k] = srv.job(KINDS[k], builtin[cell_of(k)]["name"], f"J-A-{k}")
    finally:
        srv.close()
    for k in types:
        a, b = ja[k], jb[k]
        if "report" not in a or "report" not in b:
            res[k] = {"pass": False, "main": job_row(a, k), "branch": job_row(b, k)}
            continue
        d = diff(strip(a["report"]), strip(b["report"]))
        res[k] = {"main": job_row(a, k), "branch": job_row(b, k), "other_check": checks[k]["other"],
                  "layout_record": b["report"].get("layout"), "n_differences": len(d), "differences": d[:20],
                  "pass": not d and b["report"].get("layout", {}).get("built_in") is True}
    res["pass_"] = all(res[k]["pass"] for k in types)
    return res


# ---- b: drawn layouts run clean ------------------------------------------------------------------------------------

def part_b(out, port, types, per_type):
    res = {}
    srv = server(out, port)
    try:
        for ti, k in enumerate(types):
            rng = np.random.default_rng([OPT["draw"], 1, ti])
            accepted, refused = [], []
            while len(accepted) < per_type and len(accepted) + len(refused) < MAX_DRAWS:
                places = drawn(cell_of(k), rng)
                name = f"Drawn {k} {len(accepted) + len(refused) + 1}"
                lay = layout_file(name, cell_of(k), places)
                chk = srv.check(lay, KINDS[k])
                if chk.get("result") != "pass":
                    refused.append({"name": name, "places": places, "result": chk.get("result"),
                                    "texts": [p_["text"] for p_ in chk.get("problems", [])],
                                    "check_s": chk.get("seconds")})
                    continue
                srv.post("/api/layout/save", {"layout": lay})
                srv.new()
                j = srv.job(KINDS[k], name, f"J-B-{k}-{len(accepted) + 1}")
                row = {"name": name, "places": places, "check_s": chk.get("seconds"), "park": chk.get("park"),
                       **job_row(j, k)}
                row["pass"] = row["clean"] and row["asked"] == [("ready", "start")]
                accepted.append(row)
                print("b", k, name, row["pass"], row.get("moved"), "/", row.get("total"), flush=True)
            times = [r["check_s"] for r in accepted + refused if r.get("check_s") is not None]
            res[k] = {"accepted": accepted, "refused": refused, "n_accepted": len(accepted), "n_refused": len(refused),
                      "jobs_clean": sum(r["pass"] for r in accepted),
                      "worst_seat_mm": max([r["worst_seat_mm"] for r in accepted if r.get("worst_seat_mm") is not None],
                                           default=None),
                      "check_s": {"min": min(times, default=None), "max": max(times, default=None),
                                  "mean": round(sum(times) / len(times), 1) if times else None},
                      "pass": len(accepted) == per_type and all(r["pass"] for r in accepted)}
    finally:
        srv.close()
    res["pass_"] = all(res[k]["pass"] for k in types)
    return res


# ---- c: bad layouts refused ----------------------------------------------------------------------------------------

def part_c(out, port):
    import re
    res = {"static": [], "dev": []}
    srv = server(out / "rules", port)
    try:
        base = srv.get("/api/layouts")["cells"]["items"]["builtin"]["holders"]
        cases = [
            ("too close", "gap", {**base, "b100_dst": "FL-far"}),               # the source plate's own direction
            ("out of reach", "reach", {**base, "b100_dst": [0.566, -0.566]}),   # BR, 0.80 m from the base
            ("off the spots", "spot", {**base, "b100_dst": [0.40, -0.36]}),     # 5 cm from its spot
        ]
        for title, rule, places in cases:
            lay = layout_file(f"Bad: {title}", "items", places)
            chk = srv.check(lay, "bottle100")
            rules = [p_["rule"] for p_ in chk.get("problems", [])]
            res["static"].append({"case": title, "places": places, "texts": [p_["text"] for p_ in chk.get("problems", [])],
                                  "pass": chk.get("result") == "fail" and rules == [rule]})
        lay = layout_file("Bad: off the spots", "items", cases[2][2])
        saved = srv.post("/api/layout/save", {"layout": lay})
        j = srv.job("bottle100", "Bad: off the spots", "J-C-1")
        res["job_refused"] = {"saved": bool(saved.get("ok")), "texts": [p_["text"] for p_ in
                                                                         (j.get("refused") or {}).get("problems", [])],
                              "pass": "refused" in j and [p_["rule"] for p_ in j["refused"]["problems"]] == ["spot"]
                              and not (out / "rules" / "reports" / "J-C-1").exists()}
    finally:
        srv.close()
    srv = server(out / "dev", port, extra=["--dev-measured-places"])
    try:
        base = srv.get("/api/layouts")["cells"]["items"]["builtin"]["holders"]
        for title, kind, places in (("far left (camera)", "bottle100", {**base, "b100_dst": [-0.70, 0.0]}),
                                    ("left edge of the view (camera)", "bottle100", {**base, "b100_dst": [-0.64, 0.0]}),
                                    ("near the base (paths)", "bottle250", {**base, "b250_dst": [0.0, -0.33]})):
            chk = srv.check(layout_file(f"Dev: {title}", "items", places), kind)
            res["dev"].append({"case": title, "kind": kind, "places": places, "result": chk.get("result"),
                               "texts": [p_["text"] for p_ in chk.get("problems", [])], "check_s": chk.get("seconds")})
    finally:
        srv.close()
    texts = [t for c in res["static"] + res["dev"] + [res["job_refused"]] for t in c["texts"]]
    res["code_words"] = sorted({w for t in texts for w in re.findall(r"\b\w+_\w+\b", t)})
    res["pass_"] = (all(c["pass"] for c in res["static"]) and res["job_refused"]["pass"] and not res["code_words"]
                    and all(c["result"] in ("pass", "fail") for c in res["dev"]))
    return res


# ---- d: a holder off its place at the job start --------------------------------------------------------------------

def part_d(out, port, types, b_res):
    res = {}
    srv = server(out, port, extra=["--dev-offset-per-job"])
    try:
        for ti, k in enumerate(types):
            dst = PAIRS[k][1]
            first = next((r for r in ((b_res or {}).get(k) or {}).get("accepted", [])), None)
            places, layouts = None, [("standard", None)]
            if first is not None:
                places = first["places"]
            else:                                         # b did not run for this type: draw and check here
                rng = np.random.default_rng([OPT["draw"], 1, list(KINDS).index(k)])
                for _ in range(MAX_DRAWS):
                    cand = drawn(cell_of(k), rng)
                    if srv.check(layout_file("probe", cell_of(k), cand), KINDS[k]).get("result") == "pass":
                        places = cand
                        break
            if places is not None:
                name = f"Offset {k}"
                srv.post("/api/layout/save", {"layout": layout_file(name, cell_of(k), places)})
                layouts.append(("drawn", name))
            rows = []
            for dx in OFFSETS_MM:
                for which, name in layouts:
                    srv.new()
                    j = srv.job(KINDS[k], name, f"J-D-{k}-{which}-{'m' if dx < 0 else 'p'}{abs(dx)}",
                                answers={"precheck": "back"}, offset=[dst, dx / 1000, 0.0])
                    row = {"dx_mm": dx, "layout": which, **job_row(j, k)}
                    reported = bool(row.get("racks_at_start") and row["racks_at_start"][0]["result"] == "fix"
                                    and row["racks_at_start"][0].get("off_place") and not row.get("attempted"))
                    row["reported_at_start"] = reported
                    if abs(dx) <= 5:
                        row["pass"] = row["clean"]
                    elif abs(dx) <= 10:
                        row["pass"] = row["clean"] or reported
                    else:
                        row["pass"] = reported
                    rows.append(row)
                    print("d", k, which, dx, row["pass"], row.get("end"), row.get("moved"), flush=True)
            res[k] = {"rows": rows, "drawn_places": places, "pass": all(r["pass"] for r in rows) and len(layouts) == 2}
    finally:
        srv.close()
    res["pass_"] = all(res[k]["pass"] for k in types)
    return res


def main():
    args = sys.argv[1:]
    official = tc.take_flag(args, "--official")
    only = tc.take_option(args, "--only", default="a,b,c,d").split(",")
    port = tc.take_option(args, "--port", int, 8135)
    main_root = Path(tc.take_option(args, "--main", default=str(ROOT.parents[1]) if ROOT.parent.name == ".worktrees"
                                    else str(ROOT)))
    seed_base = tc.take_option(args, "--seed-base", int)
    draw = tc.take_option(args, "--draw-seed", int, DEV_DRAW_SEED)
    types = tc.take_option(args, "--types", default="tube15,tube50,bottle100,bottle250,cryo2").split(",")
    per_type = tc.take_option(args, "--per-type", int, 3)
    offset_types = tc.take_option(args, "--offset-types", default="bottle100,bottle250,cryo2").split(",")
    if len(args) != 1 or any(t not in KINDS for t in types + offset_types):
        sys.exit(__doc__)
    out = Path(args[0]).resolve()
    if official:
        if seed_base is None:
            sys.exit("--official needs --seed-base N")
        if draw == DEV_DRAW_SEED:
            sys.exit(f"draw seed {draw} is the development one: refused with --official")
        if (ROOT / "benchmark" / "runs").resolve() not in out.parents:
            sys.exit("--official: the output must be a new folder under benchmark/runs/")
        if out.exists() and any(out.iterdir()):
            sys.exit("--official: the output folder exists already (never overwrite a run)")
        if tc.git("status", "--porcelain", "--untracked-files=no"):
            sys.exit("--official: the tracked tree is not clean")
        if not (main_root / "operator_ui" / "server.py").is_file():
            sys.exit("--official: --main must name a checkout with operator_ui/server.py")
    seed_base = tc.DEV_SEED_BASE if seed_base is None else seed_base
    tc.check_seed_base(seed_base, official, own=("T035", "T049"))   # T049: the layout check's own protocol
    OPT.update(seed=seed_base, draw=draw)
    out.mkdir(parents=True, exist_ok=True)
    sp = out / "summary.json"
    summary = json.loads(sp.read_text()) if sp.exists() else {}
    summary.setdefault("runs", []).append({**tc.run_record(seed_base, official), "draw_seed": draw, "types": types,
                                           "per_type": per_type, "offset_types": offset_types, "only": only,
                                           "main": str(main_root),
                                           "main_commit": subprocess.run(["git", "-C", str(main_root), "rev-parse",
                                                                          "HEAD"], capture_output=True,
                                                                         text=True).stdout.strip() or None})
    sp.write_text(json.dumps(summary, indent=1, default=str))
    for part in only:
        t0 = time.time()
        f = {"a": lambda: part_a(out / "a", port, main_root, types),
             "b": lambda: part_b(out / "b", port, types, per_type),
             "c": lambda: part_c(out / "c", port),
             "d": lambda: part_d(out / "d", port, offset_types, summary.get("b"))}[part]
        try:
            r = f()
        except Exception as exc:  # noqa: BLE001
            import traceback
            traceback.print_exc()
            r = {"error": f"{type(exc).__name__}: {exc}", "pass_": False}
        r["wall_s"] = round(time.time() - t0, 1)
        summary[part] = r
        sp.write_text(json.dumps(summary, indent=1, default=str))
        print(part, "pass" if r.get("pass_") else "FAIL (see summary.json)", r["wall_s"], "s", flush=True)
    summary["pass_"] = all(summary[p_].get("pass_") for p_ in only)
    sp.write_text(json.dumps(summary, indent=1, default=str))
    print("all pass" if summary["pass_"] else "NOT all pass", flush=True)
    sys.exit(0 if summary["pass_"] else 1)


if __name__ == "__main__":
    main()
