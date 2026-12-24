"""Labware Transfer operator interface (T035 steps 3 and 4): a local web server on 127.0.0.1 that connects the screens to the
job runner (operator_ui/runner.py) on the simulated cell.

  .venv/bin/python operator_ui/server.py [--port 8035] [--reports DIR] [--seed N] [--scenario S1..S6b] [--fps 4]
                                         [--cells tubes,items]

Open http://127.0.0.1:8035/ in a browser. Only the local machine can connect (the address is fixed, no option).

Threads:
  cell thread   builds the cell, then runs one job at a time (every MuJoCo call and every renderer lives here). While
                the cell works it renders the live view (MuJoCo's offscreen renderer, a fixed view from the operator's
                side of the table) at about --fps frames per second of wall time.
  web threads   http.server: the screens (operator_ui/app/), the status (JSON), the live frame (JPEG), the answers,
                the report downloads and the job history (read from the reports folder, so it survives a restart).
The live view has a second, larger frame (BIG_SIZE) for the full-screen view; the cell thread renders it only while a
screen asks for it.
The robot waits for the operator through `WebOperator`: each question (Start, a stop, Tube removed, Area clear, the
rack swap ...) is posted to the status, and the cell thread blocks until the screen answers it.

Step 8 (D78): the item cell. Cryovials and bottles run on the item cell of T034 (controller/items.py, behind
cell_config.ITEM_CELL), whose settings are module switches of its own. It runs in a second process (`item_cell`), with
the same runner, the same live view and the same operator: its status, frames and questions pass through two queues,
and the tube cell stays in this process exactly as before. Each job runs on the cell that holds its item type; one job
at a time. --cells tubes: the tube cell only.

Step L1 (D106, docs/T035-design.md §14): holder layouts. The Layout screen places the cell's holders on the table's
16 marked spots, or picks a saved layout (--layouts folder; the built-in layout of each cell is always offered). The
server checks a layout at once with the rules that need no cell (operator_ui/layout.py static_check); the cell's own
process then builds a cell with the layout (tools/t034_layout.py build_cell, the tool's apply() path) and checks the
park pose and the job's transfers (layout.cell_check). A job names its layout; the cell process rebuilds its cell when
the layout differs from the one it holds, and refuses the job with plain reasons if the layout does not pass.
--dev-holder-offset HOLDER:DX:DY (development only, labelled in the report): a person put that holder DX, DY metres
away from its place in the layout before the job (the job start's camera check finds it, as today).

--scenario: development only. The job conditions use the scenario's development seed, and the simulated person's
scripted changes to the cell (tools/t035_check.py, Person) happen when the operator presses the matching button, as a
real person's would (the tube is taken out of the gripper before Tube removed is pressed, the racks are swapped before
Continue). The answers themselves come from the screen.
"""
import argparse
import io
import json
import mimetypes
import multiprocessing as mp
import queue
import re
import sys
import tempfile
import threading
import time
import traceback
import datetime as dt
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path[:0] = [str(HERE), str(ROOT / "tools")]

import runner as rn  # noqa: E402
import report as rp  # noqa: E402
import layout as lay  # noqa: E402   (step L1, D106: holder layouts)

HOST = "127.0.0.1"
APP = HERE / "app"
STYLE = HERE / "mockups" / "style.css"
DEV_SEED_BASE = 3503500                  # development seeds, as tools/t035_check.py
VIEW = {"azimuth": 90.0, "elevation": -62.0, "distance": 1.95, "lookat": (0.20, 0.05, 0.0)}   # from the -y edge
FRAME_SIZE = (640, 400)
BIG_SIZE = (1152, 720)                   # the full-screen live view (the cell's offscreen buffer is 1280 x 720)
BIG_HOLD_S = 2.0                         # render the big frame while a screen asked for it in the last 2 s
NOMINAL_CYCLE_S = {15: 5.3, 50: 6.5,     # time left before the first tube is done: the robot's working time per tube
                   "cryo2": 5.2, "bottle100": 4.8, "bottle250": 5.8}
                                         # in the development runs (simulated time, steps 2 and 3; the items: step 8)
PHASE_STEP = {"approach": "grasp", "descend": "grasp", "grip": "grasp", "close": "grasp", "lift": "carry",
              "place_transit": "carry", "transit": "carry", "carry_low_wait": "carry", "tilt_show": "carry",
              "tilt_transit": "carry", "place_approach": "place", "lower": "place", "release": "place",
              "retract": "place", "put_back": "place"}
RACK_SIZE = {15: ("r15_src", "r15_dst"), 50: ("r50_src", "r50_dst")}


class Shared:
    """What the web threads see. Written by the cell thread under the lock."""

    def __init__(self):
        self.lock = threading.Lock()
        self.status = {"phase": "starting", "state": "idle"}
        self.frame, self.frame_seq = None, 0
        self.frame_big, self.big_until = None, 0.0
        self.answers = queue.Queue()
        self.jobs = queue.Queue()
        self.flags = {"pause": False, "stop": False}
        self.question_id = 0
        self.active = "tubes"                # step 8: the cell of the job on the screens ("tubes" or "items")
        self.items = None                    # step 8: the item cell's process (ItemCell), if any

    def set(self, **kw):
        with self.lock:
            self.status.update(kw)
            self.status["version"] = self.status.get("version", 0) + 1

    def get(self):
        with self.lock:
            return json.loads(json.dumps(self.status, default=str))

    def put_frame(self, small, big):
        with self.lock:
            self.frame = small
            self.frame_big = big
            self.frame_seq += 1

    def set_cell(self, kind, state, **kw):
        """Step 8: a cell's state for the job screen (starting, ready, error, off) and what it offers."""
        with self.lock:
            cells = dict(self.status.get("cells") or {})
            cells[kind] = state
            self.status["cells"] = cells
            for k, v in kw.items():
                self.status[k] = v
            self.status["version"] = self.status.get("version", 0) + 1


# ---- step 8: the item cell, in its own process -------------------------------------------------------------------

class ChildShared(Shared):
    """The item cell process's side of Shared: the status and the frames go to the server process; the answers, the
    flags, the jobs and the full-screen request come from it (ItemCell)."""

    def __init__(self, outq):
        super().__init__()
        self.outq = outq

    def set(self, **kw):
        super().set(**kw)
        self.outq.put(("status", json.loads(json.dumps(kw, default=str))))

    def put_frame(self, small, big):
        super().put_frame(small, big)
        self.outq.put(("frame", small, big))


def item_cell_main(argd, inq, outq):
    """The item cell process: builds the item cell (runner.configure("items")), then runs one job at a time."""
    try:
        args = argparse.Namespace(**argd)
        sh = ChildShared(outq)

        def reader():
            while True:
                kind, *a = inq.get()
                if kind == "job":
                    sh.jobs.put(a[0])
                elif kind == "check":
                    sh.jobs.put({"_check": a[0]})
                elif kind == "answer":
                    sh.answers.put(a[0])
                elif kind == "flag":
                    sh.flags[a[0]] = True
                elif kind == "big":
                    sh.big_until = time.monotonic() + BIG_HOLD_S
        threading.Thread(target=reader, daemon=True).start()
        lay.DEV_MEASURED = bool(args.dev_measured_places)
        rn.configure("items")
        out = Path(args.reports)
        host = CellHost(sh, args, "items", out / "_item_cell", lambda res: outq.put(("layout", res)))
        outq.put(("ready", {"holders": {r: holder_drawing(r) for r in rn.cfg.RACKS},
                            "types": {k: {"label": v["label"], "word": v["word"], "words": v["words"],
                                          "holder": v["holder"], "racks": list(v["racks"])}
                                      for k, v in rn.ITEM_TYPES.items()}}))
        n = 0
        while True:
            order = sh.jobs.get()
            try:
                if "_check" in order:
                    host.check(order["_check"])
                    continue
                n += 1
                host.job(order, n)
            except Exception as exc:  # noqa: BLE001  shown on the screen and in the log
                traceback.print_exc()
                sh.set(phase="error", error=f"{type(exc).__name__}: {exc}")
    except Exception as exc:  # noqa: BLE001
        traceback.print_exc()
        outq.put(("error", f"{type(exc).__name__}: {exc}"))


class ItemCell:
    """The server process's handle on the item cell process."""

    def __init__(self, shared, args):
        ctx = mp.get_context("spawn")        # a fresh interpreter: the tube cell's module switches stay here
        self.sh, self.inq, self.outq = shared, ctx.Queue(), ctx.Queue()
        self.ready, self.holders, self.types = False, {}, {}
        self.proc = ctx.Process(target=item_cell_main, args=(vars(args), self.inq, self.outq), daemon=True,
                                name="item_cell")
        self.proc.start()
        shared.set_cell("items", "starting")
        threading.Thread(target=self.pump, daemon=True).start()

    def send(self, *msg):
        self.inq.put(msg)

    def pump(self):
        while True:
            try:
                kind, *a = self.outq.get()
            except (EOFError, OSError):
                self.sh.set_cell("items", "error")
                return
            if kind == "ready":
                self.holders, self.types, self.ready = a[0]["holders"], a[0]["types"], True
                self.sh.set_cell("items", "ready", item_holders=self.holders, item_types=self.types)
            elif kind == "error":
                self.sh.set_cell("items", "error", item_error=a[0])
            elif kind == "layout":                   # step L1: a layout check's answer (whatever cell is shown)
                self.sh.set(layout_check=a[0])
            elif kind == "status" and self.sh.active == "items":
                self.sh.set(**a[0])
            elif kind == "frame" and self.sh.active == "items":
                self.sh.put_frame(a[0], a[1])

    def check(self, order):
        """The job order against the item cell's holders (their used slots), before it is sent."""
        t = self.types.get(order["item"])
        if t is None:
            raise ValueError("unknown item type")
        if order["tubes"] != "all":
            used = (set(self.holders[order["from_rack"]]["used"]), set(self.holders[order["to_rack"]]["used"]))
            names = [x["from"] for x in order["tubes"]]
            if not names or len(set(names)) != len(names) or not all(n in used[0] and n in used[1] for n in names):
                raise ValueError("a slot is outside its holder, or used twice")


def holder_drawing(rack):
    """Step 8: one holder for the screens: its parameters (the demo's parameter export, export_cell.holder_params),
    its name, how its slots are named and which are used (an SBS rack: rows A and C)."""
    from demo.export_cell import holder_params
    rt = rn.cfg.RACKS[rack][0]
    rows = rn.row_letters(rack)
    return {**holder_params(rt), "name": rn.RACK_NAMES.get(rack, rack), "naming": "rows" if rows else "letters",
            "letters": rt.ny if rows else rt.nx, "numbers": rt.nx if rows else rt.ny,
            "used": [rn.slot_name(s_, rack) for s_ in rn.rack_slots(rack)],
            "plate": rt.name.startswith("plate"), "od": rt.tube.od, "cap_od": rt.tube.cap_od}


class WebOperator(rn.Operator):
    """The operator at the screen. Each question blocks the cell thread until the screen answers it."""

    def __init__(self, shared, live, person=None):
        self.sh, self.live, self.person = shared, live, person

    def _ask(self, kind, runner, msg=None, buttons=(), extra=None):
        self.sh.question_id += 1
        qid = self.sh.question_id
        while not self.sh.answers.empty():           # answers to older questions are void
            self.sh.answers.get_nowait()
        self.live.publish(runner, question={"id": qid, "kind": kind, "message": msg, "buttons": list(buttons),
                                            **(extra or {})})
        self.live.render(runner, force=True)
        while True:
            a = self.sh.answers.get()
            if a.get("id") == qid and a.get("button") in buttons:
                self.live.publish(runner, question=None)
                return a["button"]

    def before_tube(self, runner, line):
        if self.person is not None:
            self.person.before_tube(runner, line)    # the scripted person's changes to the cell (development)
        if self.sh.flags["stop"]:
            self.sh.flags["stop"] = False
            return "stop"
        if self.sh.flags["pause"]:
            self.sh.flags["pause"] = False
            return "pause"
        return None

    def paused(self, runner):
        return self._ask("paused", runner, None, ("resume", "stop"))

    def ready(self, runner, check):
        return self._ask("ready", runner, None, ("start", "back"), {"check": check})

    def precheck(self, runner, msg):
        if msg["code"] == "rack_not_found_swap":
            return self._ask("attention", runner, msg, ("check_again", "stop"))
        return self._ask("precheck", runner, msg, ("check_again", "start_anyway", "back"),
                         {"check": runner.prechecks[-1] if runner.prechecks else None})

    def stop(self, runner, msg):
        return self._ask("stop", runner, msg, tuple(msg["buttons"]))

    def remove_tube(self, runner, msg):
        a = self._ask("held", runner, msg, ("tube_removed", "stop"))
        if a == "tube_removed" and self.person is not None:
            self.person.remove_tube(runner, msg)     # the person takes the tube out (development)
        return a

    def area_clear(self, runner, msg):
        return self._ask("area_clear", runner, msg, ("continue", "stop")) == "continue"

    def notice(self, runner, msg):
        return "continue"                            # the robot does not wait for a notice

    def swap(self, runner, msg):
        a = self._ask("swap", runner, msg, ("continue", "stop"))
        if a == "continue" and self.person is not None:
            self.person.swap(runner, msg)            # the person swaps the racks (development)
        return a


class Live:
    """The live view and the status for the screens (cell thread only)."""

    def __init__(self, shared, model, fps):
        import mujoco
        self.mujoco, self.sh, self.period = mujoco, shared, 1.0 / fps
        self.renderer = mujoco.Renderer(model, height=FRAME_SIZE[1], width=FRAME_SIZE[0])
        self.model, self.renderer_big = model, None
        cam = mujoco.MjvCamera()
        cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        cam.azimuth, cam.elevation, cam.distance = VIEW["azimuth"], VIEW["elevation"], VIEW["distance"]
        cam.lookat[:] = VIEW["lookat"]
        self.cam, self.next, self.job = cam, 0.0, None

    def close(self):
        for r in (self.renderer, self.renderer_big):
            if r is not None:
                r.close()
        self.renderer = self.renderer_big = None

    def attach(self, runner):
        """Render while the cell works: after every simulation step, at most once per period of wall time."""
        job = runner.job
        self.job = job
        orig = job.ex.step

        def step(*a, **k):
            out = orig(*a, **k)
            if time.monotonic() >= self.next:
                self.render(runner)
            return out
        job.ex.step = step

    def render(self, runner, force=False):
        from PIL import Image
        if self.job is None or (not force and time.monotonic() < self.next):
            return
        self.next = time.monotonic() + self.period
        self.renderer.update_scene(self.job.d, camera=self.cam)
        buf = io.BytesIO()
        Image.fromarray(self.renderer.render()).save(buf, "JPEG", quality=78)
        big = None
        if time.monotonic() < self.sh.big_until:               # a screen shows the full-screen view
            if self.renderer_big is None:
                self.renderer_big = self.mujoco.Renderer(self.model, height=BIG_SIZE[1], width=BIG_SIZE[0])
            self.renderer_big.update_scene(self.job.d, camera=self.cam)
            bb = io.BytesIO()
            Image.fromarray(self.renderer_big.render()).save(bb, "JPEG", quality=80)
            big = bb.getvalue()
        self.sh.put_frame(buf.getvalue(), big)
        self.publish(runner)

    def publish(self, runner, **kw):
        self.sh.set(**{**snapshot(runner), **kw})


def snapshot(r):
    """The screens' view of the job: only the runner's records and the robot's beliefs."""
    job = r.job
    phase = job.watch.phase if job is not None else None
    step = PHASE_STEP.get(phase, "look") if r.current else None
    src_state, dst_state, marks = {}, {}, {"src": {}, "dst": {}}
    sn, dn = (lambda x: rn.slot_name(x, r.src)), (lambda x: rn.slot_name(x, r.dst))
    if job is not None:
        for s in rn.rack_slots(r.src):
            src_state[sn(s)] = "full" if (r.src, s) in job.contents else "empty"
        for s in rn.rack_slots(r.dst):
            dst_state[dn(s)] = "full" if (r.dst, s) in job.contents else "empty"
    chosen = {sn(a) for a, _ in r.pairs}
    load = r.loads[-1]["load"] if r.loads else 1
    for row in r.tubes:
        if row["load"] != load:
            continue
        a, b = sn(row["_slots"][0]), dn(row["_slots"][1])
        end = row.get("end")
        if end == "placed":
            src_state[a], dst_state[b] = "taken", "placed"
        elif end == "returned":
            marks["src"][a], marks["dst"][b] = "notice", "notice"
            dst_state[b] = "foreign"
        elif end in ("skipped", "removed_by_operator"):
            src_state[a] = "empty-notice"
            marks["src"][a] = "notice"
        elif end in ("stopped_here", "held"):
            marks["src"][a] = "stopmark"
    if r.current:
        line, a, b = r.current
        if step in ("carry", "place"):
            src_state[sn(a)] = "taken"
            marks["dst"][dn(b)] = "now"
        else:
            marks["src"][sn(a)] = "now"
    done = sum(1 for t in r.tubes if t.get("end"))
    moved = sum(1 for t in r.tubes if t.get("end") == "placed")
    total = len(r.pairs) * int(r.order.get("loads", 1))
    left = time_left(r, total - done)
    extra = {}
    if r.item:                     # step 8: the item's words, the holders' drawings and the cell's latest recovery step
        extra = {"item": {"type": r.item, **{k: r.kind[k] for k in ("label", "word", "words", "holder")}},
                 "holders": {x: holder_drawing(x) for x in (r.src, r.dst)}, "activity": r.activity}
    return {"phase": "job", "state": r.state, "job": r.order, "src": r.src, "dst": r.dst, **extra,
            "racks": {"src": src_state, "dst": dst_state, "marks": marks, "chosen": sorted(chosen)},
            "current": ({"line": r.current[0], "from": sn(r.current[1]), "to": dn(r.current[2]),
                         "step": step} if r.current else None),
            "progress": {"done": done, "moved": moved, "total": total, "load": load,
                         "loads": int(r.order.get("loads", 1))},
            "clock": r.clock(), "t_job_s": r.t(), "working_s": round(r.working(), 1),
            "waited_s": round(r.waited, 1), "left": left,
            "messages": [{**{k: m.get(k) for k in ("id", "level", "code", "title", "happened", "robot_did", "you_do",
                                                   "buttons", "answer", "answered_wall", "wall", "tube", "where",
                                                   "line")},
                          "type": rp.LEVEL_WORDS.get(m["level"], m["level"]),
                          "operator": rp.operator_words(m) if m.get("answer") is not None else None}
                         for m in r.messages],
            "prechecks": getattr(r, "prechecks", [])}


def time_left(r, n_left):
    """The Run screen's estimate: the tubes not yet done times the mean working time per tube of this job so far
    (the size's nominal time before the first tube is done). It counts working time only: while the robot waits
    for the operator the estimate stands still and the finish moves later, as the job clock does. None while the
    robot is paused, stopped or waits for the operator (the screen shows a dash)."""
    if r.state not in ("running", "checking") or r.start_time is None or n_left <= 0:
        return None
    spans = [t["_work"][1] - t["_work"][0] for t in r.tubes if t.get("_work") and t["_work"][1] is not None
             and t["attempts"]]
    mean = sum(spans) / len(spans) if spans else NOMINAL_CYCLE_S[r.item or int(r.size)]
    now = r.working()
    cur = next((t for t in reversed(r.tubes) if t.get("_work") and t["_work"][1] is None and not t.get("end")), None)
    in_tube = min(now - cur["_work"][0], mean) if cur is not None else 0.0
    left_s = max(0.0, n_left * mean - in_tube)
    finish = r.start_time + dt.timedelta(seconds=r.t() + left_s)
    finish = (finish + dt.timedelta(seconds=30)).strftime("%H:%M")            # to the nearest minute
    return {"s": round(left_s, 1), "min": max(1, round(left_s / 60)), "finish": finish,
            "mean_s": round(mean, 2), "from": "job" if spans else "nominal", "tubes": n_left}


def history(folder):
    """Past jobs, newest first, from the reports folder (one folder per job with its report.json)."""
    out = []
    for p in Path(folder).glob("*/report.json"):
        try:
            rep = json.loads(p.read_text())
            job, s = rep["job"], rep["summary"]
        except (OSError, ValueError, KeyError):
            continue
        out.append({"job_id": job["job_id"], "started": rep.get("started") or job.get("created"),
                    "tube_size_ml": job.get("tube_size_ml"), "item": (rep.get("item") or {}).get("label"),
                    "moved": s.get("moved"), "planned": s.get("planned"),
                    "end": rep.get("end"), "operator": job.get("operator") or "",
                    "development": bool(rep.get("development")), "folder": p.parent.name})
    out.sort(key=lambda h: (h["started"] or "", h["job_id"]), reverse=True)
    return out


def cell_thread(shared, args):
    try:
        rn.configure()
        out = Path(args.reports)
        out.mkdir(parents=True, exist_ok=True)
        host = CellHost(shared, args, "tubes", out / "_cell", lambda res: shared.set(layout_check=res))
        shared.set_cell("tubes", "ready")
        shared.set(phase="idle", state="idle", scenario=args.scenario, question=None)
        n = 0
        while True:
            order = shared.jobs.get()
            if "_check" in order:
                host.check(order["_check"])
                continue
            n += 1
            host.job(order, n)
    except Exception as exc:  # noqa: BLE001  shown on the screen and in the log
        traceback.print_exc()
        shared.set(phase="error", error=f"{type(exc).__name__}: {exc}")


class CellHost:
    """Step L1 (D106): one cell process's cell and its layout. It starts with the cell as configured (the built-in
    layout, built exactly as before), and rebuilds the cell through tools/t034_layout.build_cell (the tool's apply()
    path) when a check or a job names another layout. Cell checks are kept per layout, holder pair and transfer
    order, so a job whose layout was checked for its own transfers is not checked twice."""

    def __init__(self, shared, args, kind, out, answer):
        self.sh, self.args, self.kind, self.out, self.answer = shared, args, kind, Path(out), answer
        self.cell = rn.build_cell(self.out)
        self.t034 = lay.to_t034(lay.resolve(lay.builtin(kind)))
        self.key = lay.key(self.t034)
        self.rec = {"name": "default", "racks": self.t034["racks"], "park": list(rn.tr.PARK_PINCH)}
        self.live = Live(shared, self.cell.model, args.fps)
        self.cache = {}

    def ensure(self, t034):
        """The cell built with this layout (rebuilt only if it differs from the one held)."""
        k = lay.key(t034)
        if k == self.key:
            return False
        L = lay.L
        self.live.close()
        try:
            cell, rec = L.build_cell(t034, self.out, rn.build_cell)
        except Exception:
            # the layout could not be set up (for example a holder outside the camera's view, development places
            # only): the cell goes back to the layout it held, and the caller reports the failure
            self.cell, self.rec = L.build_cell(self.t034, self.out, rn.build_cell)
            self.live = Live(self.sh, self.cell.model, self.args.fps)
            raise
        self.cell, self.rec, self.t034, self.key = cell, rec, t034, k
        self.live = Live(self.sh, self.cell.model, self.args.fps)
        return True

    def cell_check(self, pair, order):
        ck = (self.key, tuple(pair), tuple(map(tuple, order)))
        if ck not in self.cache:
            probs, raw = lay.cell_check(self.cell, self.rec, pair, order)
            self.cache[ck] = (probs, raw)
        return self.cache[ck]

    def check(self, req):
        """A check from the Layout screen: req {id, layout (file), order (a job order of the pair: all positions)}."""
        t0 = time.monotonic()
        try:
            res, probs = lay.static_check(req["layout"])
            if not probs:
                t034 = lay.to_t034(res)
                try:
                    self.ensure(t034)
                except Exception as exc:  # noqa: BLE001
                    traceback.print_exc()
                    probs = [lay.setup_problem(exc)]
            if not probs:
                pairs = rn.tube_pairs(req["order"])
                probs, raw = self.cell_check((req["order"]["from_rack"], req["order"]["to_rack"]),
                                             [p[0] for p in pairs])
            out = {"id": req["id"], "state": "done", "result": "fail" if probs else "pass", "problems": probs,
                   "park": list(rn.tr.PARK_PINCH), "seconds": round(time.monotonic() - t0, 1)}
        except Exception as exc:  # noqa: BLE001  the screen shows it
            traceback.print_exc()
            out = {"id": req["id"], "state": "done", "result": "error", "problems": [
                {"rule": "error", "holders": [], "text": f"The check could not run: {type(exc).__name__}: {exc}"}]}
        self.answer(out)

    def job(self, order, n):
        """A job: its layout (the built-in one if it names none) set up, then checked for the job's own transfers
        (a built-in layout is used as it is, as the random-layout tool uses its default), then run."""
        layout_file = order.get("layout") or lay.builtin(self.kind)
        res, probs = lay.static_check(layout_file)
        t034 = lay.to_t034(res) if not probs else None
        if t034 is not None:
            self.sh.set(phase="job", state="checking", layout_setup=res["name"])
            try:
                self.ensure(t034)
            except Exception as exc:  # noqa: BLE001  refused in plain words; the log has the trace
                traceback.print_exc()
                probs = [lay.setup_problem(exc)]
                t034 = None
        if t034 is not None:
            if t034["name"] != "default":
                pairs = rn.tube_pairs(order)
                probs, _ = self.cell_check((order["from_rack"], order["to_rack"]), [p[0] for p in pairs])
        if probs:
            self.sh.set(phase="idle", state="idle", question=None, layout_setup=None,
                        job_refused={"job_id": order["job_id"], "layout": res["name"], "problems": probs})
            return None
        record = {"name": res["name"], "built_in": lay.is_builtin(res),
                  "places": {h: (lay.spot_number(p) if p in lay.spot_ids() else p) for h, p in res["places"].items()},
                  "racks": self.t034["racks"], "park": list(rn.tr.PARK_PINCH),
                  **({"development_measured_places": True} if lay.DEV_MEASURED else {})}
        self.sh.set(layout_setup=None, job_refused=None)
        return run_one(self.sh, self.cell, self.live, order, self.args, n, layout_record=record)


def run_one(shared, cell, live, order, args, n, layout_record=None):
    import numpy as np
    seed_k = n
    person, cx = None, None
    tc = None
    if args.scenario:
        tc = scenario_module(args.scenario)
        seed_k = tc.SEED_OF[args.scenario]
        person = tc.Person(args.scenario)
    cond = rn.t8.Conditions(cell, np.random.default_rng([args.seed, seed_k, 0]))
    dev_offset = None
    per_job = order.pop("_dev_offset", None)            # --dev-offset-per-job: this job's holder offset (labelled)
    spec = per_job or (args.dev_holder_offset.split(":") if getattr(args, "dev_holder_offset", None) else None)
    if spec:                                            # step L1, development only: a holder put off its place
        h, dx, dy = spec
        if h in rn.cfg.RACKS and (float(dx) or float(dy)):
            dev_offset = (h, (float(dx), float(dy)))
            apply0 = cond.apply
            cond.apply = lambda job, extra_shift=None: apply0(job, dev_offset)
    shared.flags.update(pause=False, stop=False)
    op = WebOperator(shared, live, person)
    r = rn.Runner(cell, order, op, cond)
    job = r.prepare()
    if person is not None:
        person.cellx = cx = tc.Cell(cell, job)
    live.attach(r)
    r.on_change.append(lambda rr: live.publish(rr))
    live.publish(r, question=None, report=None)
    try:
        rep = r.run()
        rep["development"] = {"scenario": args.scenario} if args.scenario else None
        if dev_offset is not None:
            rep["development"] = {**(rep["development"] or {}),
                                  "holder_offset_m": {dev_offset[0]: list(dev_offset[1])}}
        if layout_record is not None and order.get("layout") is not None:
            rep["layout"] = layout_record
        files = rp.write_all(rep, Path(args.reports) / order["job_id"])
        if getattr(args, "score_truth", False):          # scoring only: never in the report, never on a screen
            (Path(args.reports) / order["job_id"] / "scoring.json").write_text(
                json.dumps(score_truth(cell, job, rep), indent=1))
        live.render(r, force=True)
        if rep["end"] == "cancelled" and not any(t["attempts"] for t in rep["tubes"]):
            live.publish(r, question=None, phase="idle", state="idle", report=None)
        else:
            live.publish(r, question=None, phase="report", report=rep, files=sorted(files))
    finally:
        job.close()
        if cx is not None:
            cx.restore()
        cond.restore()


def score_truth(cell, job, rep):
    """Step L1 (--score-truth, the check tool's scoring): where each item of the report stands, from the simulator's
    truth: for every row whose final place is a slot, the item's distance from that slot's true seat (mm, in the
    table plane and in height) and its tilt. Written next to the report as scoring.json; the report and the screens
    never see it (AGENTS.md: simulator truth goes only to scoring)."""
    import numpy as np
    src = rep["job"]["from_rack"]
    rows = []
    for t in rep["tubes"]:
        a = rn.slot_index(t["from"]["slot"], src)
        name = f"tube_{src}_{a[0]}_{a[1]}"
        row = {"line": t["line"], "from": t["from"]["slot"], "result": t["result"], "final": t["final"]}
        if t["final"] and name in cell.tube_body:
            rack, sl = t["final"]["rack"], rn.slot_index(t["final"]["slot"], t["final"]["rack"])
            seat = rn.t7.true_seat(job, rack, sl)
            pos = cell.tube_pos(job.d, name)
            row.update(seat_xy_mm=round(float(np.hypot(pos[0] - seat[0], pos[1] - seat[1])) * 1000, 3),
                       seat_z_mm=round(float(pos[2] - seat[2]) * 1000, 3),
                       tilt_deg=round(float(cell.tube_tilt_deg(job.d, name)), 3))
        rows.append(row)
    return {"scoring_only": True, "rows": rows}


def scenario_module(name):
    """The development scenarios' scripted person: the tube scenarios (tools/t035_check.py) or the item scenarios
    (tools/t035_items_check.py, step 8)."""
    if name.startswith("I-"):
        import t035_items_check as tc
    else:
        import t035_check as tc
    return tc


class Handler(BaseHTTPRequestHandler):
    shared = None
    reports = None                            # the reports folder (Path)
    layouts = None                            # step L1: the saved layouts folder (Path)
    dev_offset_per_job = False                # step L1: --dev-offset-per-job
    protocol_version = "HTTP/1.1"

    def log_message(self, fmt, *a):          # quiet: the status is polled twice a second
        pass

    def send(self, code, body, ctype, extra=()):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        for k, v in extra:
            self.send_header(k, v)
        self.end_headers()
        self.wfile.write(body)

    def json(self, obj, code=200):
        self.send(code, json.dumps(obj, default=str).encode(), "application/json")

    def do_GET(self):
        u = urlparse(self.path)
        sh = self.shared
        if u.path in ("/", "/index.html"):
            return self.file(APP / "index.html")
        if u.path == "/style.css":
            return self.file(STYLE)
        if u.path.startswith("/app/"):
            p = (APP / u.path[len("/app/"):]).resolve()
            if APP in p.parents and p.is_file():
                return self.file(p)
        if u.path == "/api/status":
            return self.json(sh.get())
        if u.path == "/api/frame.jpg":
            big = parse_qs(u.query).get("size") == ["big"]
            if big and sh.active == "items" and sh.items is not None:
                sh.items.send("big")
            with sh.lock:
                if big:
                    sh.big_until = time.monotonic() + BIG_HOLD_S
                f = (sh.frame_big or sh.frame) if big else sh.frame
            if f is None:
                return self.send(404, b"", "text/plain")
            return self.send(200, f, "image/jpeg")
        if u.path == "/api/history":
            return self.json({"jobs": history(self.reports)})
        if u.path == "/api/layouts":             # step L1: the spots, each cell's holders, built-in and saved layouts
            return self.json(layouts_info(self.layouts))
        m = re.fullmatch(r"/reports/([A-Za-z0-9._-]+)/(report\.html|report\.json|[A-Za-z0-9._-]+\.csv)", u.path)
        if m and not m.group(1).startswith("."):
            folder = self.reports / m.group(1)        # every job's files, from the reports folder
            p = folder / m.group(2)
            if (folder / "report.json").is_file() and p.is_file() and p.resolve().parent == folder.resolve():
                dl = parse_qs(u.query).get("download") == ["1"] or p.suffix in (".csv", ".json")
                return self.file(p, (("Content-Disposition", f'attachment; filename="{p.name}"'),) if dl else ())
        return self.send(404, b"not found", "text/plain")

    def do_POST(self):
        u = urlparse(self.path)
        sh = self.shared
        n = int(self.headers.get("Content-Length") or 0)
        body = json.loads(self.rfile.read(n) or b"{}")
        if u.path == "/api/layout/check":
            return self.json(*layout_check(sh, body))
        if u.path == "/api/layout/save":
            try:
                saved = lay.save(self.layouts, body.get("layout"), datetime.now().isoformat(timespec="seconds"))
            except (lay.LayoutError, TypeError) as exc:
                return self.json({"error": str(exc)}, 400)
            return self.json({"ok": True, "layout": saved})
        if u.path == "/api/layout/delete":
            return self.json({"ok": lay.delete(self.layouts, str(body.get("name")))})
        if u.path == "/api/job":
            st = sh.get()
            if st.get("phase") not in ("idle", "report"):
                return self.json({"error": "the cell is busy"}, 409)
            if (st.get("layout_check") or {}).get("state") == "checking":
                return self.json({"error": "a layout check is running"}, 409)
            items = sh.items
            try:
                order = make_order(body)
                if body.get("layout") is not None:        # step L1: the job's layout, by name (built-in or saved)
                    order["layout"] = lay.find(self.layouts, "items" if order.get("item") else "tubes",
                                               str(body["layout"]))
                if order.get("item"):
                    if items is None or not items.ready:
                        return self.json({"error": "the item cell is not ready"}, 409)
                    items.check(order)
                else:
                    rn.tube_pairs(order)
            except (KeyError, ValueError) as exc:
                return self.json({"error": str(exc)}, 400)
            if body.get("dev_holder_offset") is not None:          # development switch, labelled in the report
                if not self.dev_offset_per_job:
                    return self.json({"error": "a holder offset needs --dev-offset-per-job"}, 400)
                h, dx, dy = body["dev_holder_offset"]
                order["_dev_offset"] = [str(h), float(dx), float(dy)]
            sh.set(job_refused=None)
            if (self.reports / order["job_id"]).exists():
                return self.json({"error": "a job with this id is already in the history"}, 409)
            sh.active = "items" if order.get("item") else "tubes"
            sh.set(phase="job", state="checking", report=None, question=None, item=None, holders=None, activity=None)
            if order.get("item"):
                items.send("job", order)
            else:
                sh.jobs.put(order)
            return self.json({"ok": True, "job_id": order["job_id"]})
        to_items = sh.active == "items" and sh.items is not None
        if u.path == "/api/answer":
            a = {"id": body.get("id"), "button": body.get("button")}
            sh.items.send("answer", a) if to_items else sh.answers.put(a)
            return self.json({"ok": True})
        if u.path in ("/api/pause", "/api/stop"):
            flag = u.path.rsplit("/", 1)[1]
            if to_items:
                sh.items.send("flag", flag)
            else:
                sh.flags[flag] = True
            return self.json({"ok": True})
        if u.path == "/api/new":
            st = sh.get()
            if st.get("phase") == "report":
                sh.set(phase="idle", state="idle", report=None, question=None)
            return self.json({"ok": True})
        return self.json({"error": "not found"}, 404)

    def file(self, p, extra=()):
        ctype = mimetypes.guess_type(p.name)[0] or "application/octet-stream"
        if p.suffix == ".csv":
            ctype = "text/csv; charset=utf-8"
        self.send(200, p.read_bytes(), ctype, extra)


def layouts_info(folder):
    """Step L1: what the Layout screen draws and offers."""
    cells = {}
    for c in lay.CELLS:
        cells[c] = {"holders": lay.holders(c), "builtin": lay.builtin(c)}
    cells["items"]["types"] = {k: {"label": v["label"], "racks": list(v["racks"])} for k, v in rn.ITEM_TYPES.items()}
    cells["tubes"]["types"] = {str(k): {"label": v["label"], "racks": list(v["racks"])} for k, v in rn.TUBE_TYPES.items()}
    return {"spots": lay.spots(), "table_half_m": lay.TABLE_HALF_M, "min_gap_mm": lay.L.MIN_GAP_M * 1000,
            "cells": cells, "saved": lay.saved(folder)}


CHECK_N = [0]


def layout_check(sh, body):
    """Step L1: check a layout for one job pair. The rules that need no cell answer at once; otherwise the cell that
    holds the pair checks it in its own process and the answer comes in the status (layout_check)."""
    st = sh.get()
    if st.get("phase") not in ("idle", "report") or (st.get("layout_check") or {}).get("state") == "checking":
        return {"error": "the cell is busy"}, 409
    try:
        order = make_order({k: body[k] for k in ("item", "tube_size_ml") if k in body})
        cell = "items" if order.get("item") else "tubes"
        layout_file = body.get("layout")
        res, probs = lay.static_check(layout_file)
        if res["cell"] != cell:
            raise lay.LayoutError("the layout is for the other cell")
    except (KeyError, ValueError, TypeError) as exc:
        return {"error": str(exc)}, 400
    CHECK_N[0] += 1
    cid = f"L{CHECK_N[0]}"
    if probs:
        out = {"id": cid, "state": "done", "result": "fail", "problems": probs}
        sh.set(layout_check=out)
        return out, 200
    if cell == "items" and (sh.items is None or not sh.items.ready):
        return {"error": "the item cell is not ready"}, 409
    if cell == "tubes" and (st.get("cells") or {}).get("tubes") != "ready":
        return {"error": "the tube cell is not ready"}, 409
    out = {"id": cid, "state": "checking"}
    sh.set(layout_check=out)
    req = {"id": cid, "layout": layout_file, "order": order}
    if cell == "items":
        sh.items.send("check", req)
    else:
        sh.jobs.put({"_check": req})
    return out, 200


def make_order(body):
    item = body.get("item")
    if item:                                         # step 8: an item job (the item cell's holders)
        if item not in rn.ITEM_TYPES:
            raise ValueError("unknown item type")
        src, dst = rn.ITEM_TYPES[item]["racks"]
    else:
        size = int(body["tube_size_ml"])
        src, dst = RACK_SIZE[size]
    tubes = body.get("tubes", "all")
    if tubes != "all":
        tubes = [{"from": str(t), "to": str(t)} for t in tubes]
    stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
    if body.get("job_id") and not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9._-]{0,63}", str(body["job_id"])):
        raise ValueError("a job id has letters, digits, '.', '_' and '-' only")
    loads = int(body.get("loads", 1))
    if loads not in (1, 2):
        raise ValueError("loads is 1 or 2")
    head = {"format": "tube-transfer-job/1", "job_id": body.get("job_id") or f"J-{stamp}",
            "created": datetime.now().isoformat(timespec="seconds")}
    kind = {"item": item} if item else {"tube_size_ml": size}
    return {**head, **kind, "from_rack": src, "to_rack": dst, "tubes": tubes, "slot_map": "same", "order": "rows",
            "loads": loads, "operator": str(body.get("operator") or "")[:40]}


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--port", type=int, default=8035)
    ap.add_argument("--reports", default=str(Path(tempfile.gettempdir()) / "tube_transfer_reports"))
    ap.add_argument("--seed", type=int, default=DEV_SEED_BASE)
    ap.add_argument("--scenario", default=None)
    ap.add_argument("--fps", type=float, default=4.0)
    ap.add_argument("--cells", default="tubes,items", help="the cells to start: tubes, or tubes,items (step 8)")
    ap.add_argument("--layouts", default=str(Path(tempfile.gettempdir()) / "labware_transfer_layouts"),
                    help="the saved layouts folder (step L1)")
    ap.add_argument("--validated-layouts", action="store_true",
                    help="T052j (owner, 19 Dec 2026): add the validated Random layouts (operator_ui/layouts/) to the "
                         "saved layouts folder, where no saved layout of that name and cell exists")
    ap.add_argument("--dev-measured-places", action="store_true",
                    help="development only: a measured place off the 16 spots is not refused (the cell's rules decide)")
    ap.add_argument("--dev-offset-per-job", action="store_true",
                    help="development only: a job may name a holder offset (dev_holder_offset), labelled in its report")
    ap.add_argument("--score-truth", action="store_true",
                    help="scoring only: write each job's scoring.json (simulator truth) next to its report")
    ap.add_argument("--dev-holder-offset", default=None,
                    help="development only: HOLDER:DX:DY, that holder put off its place before each job (m)")
    args = ap.parse_args()
    lay.DEV_MEASURED = args.dev_measured_places
    shared = Shared()
    Handler.shared = shared
    Handler.reports = Path(args.reports).resolve()
    Handler.reports.mkdir(parents=True, exist_ok=True)
    Handler.dev_offset_per_job = args.dev_offset_per_job
    Handler.layouts = Path(args.layouts).resolve()
    Handler.layouts.mkdir(parents=True, exist_ok=True)
    if args.validated_layouts:
        have = {(x.get("cell"), x.get("name")) for x in lay.saved(Handler.layouts)}
        for p in sorted((Path(__file__).resolve().parent / "layouts").glob("*.json")):
            v = json.loads(p.read_text())
            if (v["cell"], v["name"]) not in have:
                (Handler.layouts / p.name).write_text(p.read_text())
    cells = args.cells.split(",")
    shared.set_cell("tubes", "starting")
    shared.set_cell("items", "off")
    if "items" in cells:
        shared.items = ItemCell(shared, args)
    threading.Thread(target=cell_thread, args=(shared, args), daemon=True).start()
    srv = ThreadingHTTPServer((HOST, args.port), Handler)
    print(f"Labware Transfer on http://{HOST}:{args.port}/  (reports in {args.reports})", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
