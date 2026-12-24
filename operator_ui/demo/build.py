"""Build the full interactive demo of the operator interface (T035 step 7b, D77): a static folder with the real
screens, the motion library composed in the page (engine.js), the 3D view of the cell (view3d.js, plain WebGL) and the
report files made in the page.

  .venv/bin/python operator_ui/demo/build.py <library dir> <cell.json> <out dir> [--official]
  .venv/bin/python operator_ui/demo/build.py <tube library>,<item library> <cell.json>,<cell-items.json> <out dir>   (step 9)
      [--own T035,T052]   the run's own protocols: their seed bases pass the seed guard (default T035)
      [--layouts <dir>[,<dir>]]   demo Layout: what tools/t035_demo_layouts.py wrote (layouts.json, lib-<slug>/,
                          cell-<slug>.json), one recording per cell (the item cell's, the tube cell's): the Layout
                          screen's recorded layouts and checks (data-layouts.js: per cell the standard layout and the
                          drawn ones, "Random layout <n>"; the refused examples a recording holds are not listed, D106
                          17 Dec) and each drawn layout's libraries (data-<type>--<slug>.js, key "<type>@<slug>") and
                          scenes (a layout's library has loads 1 and 2, as the standard ones; a one-load
                          chain library, T052c's, is refused). Refused: a recording that did not pass or does not match --official, two recordings of
                          one cell, two layouts of one name in a cell or one slug twice, recordings whose table (spots,
                          table size, gap) differs

<library dir> is what record_library.py wrote; <cell.json> is what export_cell.py wrote (the same seed base; step 11:
the tube and the item library may have different seed bases, each cell drawing that of its own library). The out
dir must be new. It gets, with relative paths only and nothing loaded from outside (works from file:// and any static
host):

  index.html, demo.js, engine.js, view3d.js   operator_ui/demo/
  app.js, app.css, style.css                  the operator interface's screens and styles, unchanged
  data-cell.js, data-15.js, data-50.js        the cell drawing and each size's motion library, packed (gzip, base64);
  data-cryo2.js, data-bottle100.js, ...       step 9: each item type's library too
  report-css.js                               the printable report's style (operator_ui/report.py), for the page's report
  robot-model-licence.txt                     the licence of the robot and gripper models (MuJoCo Menagerie)
  demo-manifest.json                          every file's size and SHA-256, the total, the library's manifest

Bodies: each slot's body is recorded once (from the look pose); each transfer also gets its own correction to it, every
0.1 s (its recorded body less the composed one), so a body that depends a little on the arm state it came from is
still played as recorded.
Packing (the page unpacks with the browser's own gzip stream): joint angles in 1e-4 rad, positions in 1e-4 m,
quaternions in 1e-4, times in ms; every channel as its first value then differences.
The manifest also holds the build's own run record (command, commit, seed base). --official: the library and the cell
drawing must be official (recorded with --official) and the seed base not the development one; without it, an official
library is refused too, so development and official builds never mix.
The build refuses a library file that does not match its manifest, a transfer that would need a message (not a normal
job), a library check that is not all clear, a page file that names an outside address, and a total over 20 MB.
"""
import base64
import gzip
import hashlib
import json
import math
import re
import shutil
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
UI = HERE.parent
ROOT = UI.parent
for p in (str(HERE), str(UI), str(ROOT / "tools")):
    if p not in sys.path:
        sys.path.insert(0, p)

TOTAL_LIMIT_MB = 20.0
PAGE_FILES = {"index.html": HERE / "index.html", "demo.js": HERE / "demo.js", "engine.js": HERE / "engine.js",
              "view3d.js": HERE / "view3d.js", "app.js": UI / "app" / "app.js", "app.css": UI / "app" / "app.css",
              "style.css": UI / "mockups" / "style.css"}
LICENCES = [ROOT / "sim" / "assets" / "universal_robots_ur5e" / "LICENSE", ROOT / "sim" / "assets" / "robotiq_2f85" / "LICENSE"]
OUTSIDE = re.compile(r"""(?:https?:)?//[A-Za-z0-9.-]+\.[A-Za-z]{2,}|url\(\s*['"]?(?:https?:)?//""")
PHASES = []                       # phase names, indexed (the page gets the list)


def sha256(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def fail(msg):
    sys.exit(f"build refused: {msg}")


def enc(rows, scale):
    """rows: list of equal-length number lists -> flat list: the first row's integers, then row differences."""
    out, prev = [], None
    for r in rows:
        q = [int(round(x / scale)) for x in r]
        out.extend(q if prev is None else [a - b for a, b in zip(q, prev)])
        prev = q
    return out


def ph(name):
    if name not in PHASES:
        PHASES.append(name)
    return PHASES.index(name)


def first_descend(rows):
    return next((k for k, r in enumerate(rows) if r[3] == "descend"), None)


BODY_LIMIT_DEG = 90.0              # step 10: the most a composed body may be corrected (the review's limit)
RES_DT = 0.1                      # the body's per-transfer correction, every 0.1 s


def body_residual(rows, i, t0, canon_rows, ic):
    """The engine's composed body (the canonical body over this transfer's own body time, the transit's half turns on
    the last wrist joint, the 0.2 s blend of the join) and this transfer's recorded body: their difference every
    RES_DT s (the engine adds it back). Returns (flat differences, worst before the correction, in degrees)."""
    import numpy as np
    tb, total = rows[i][0] - t0, rows[-1][0] - t0
    bt = np.array([r[0] - canon_rows[ic][0] for r in canon_rows[ic:]])
    bq = np.array([r[1] for r in canon_rows[ic:]])
    et = np.array([r[0] - rows[i][0] for r in rows[i:]])
    eq = np.array([r[1] for r in rows[i:]])
    db = total - tb
    scale = db / bt[-1]
    k = round((rows[i][1][5] - bq[0][5]) / math.pi)
    # step 10: the other joints' full turns as well (engine.js startSeg)
    turns = np.array([round((rows[i][1][j] - bq[0][j]) / (2 * math.pi)) * 2 * math.pi for j in range(5)] + [k * math.pi])
    off = np.array(rows[i][1]) - bq[0] - turns
    grid = list(np.arange(0.0, db, RES_DT)) + [db]
    res, worst = [], 0.0
    for u in grid:
        c = np.array([np.interp(u / scale, bt, bq[:, j]) for j in range(6)])
        c += turns
        c += off * max(0.0, 1 - u / 0.2)
        e = np.array([np.interp(u, et, eq[:, j]) for j in range(6)])
        res.append((e - c).tolist())
        worst = max(worst, float(np.degrees(np.abs(e - c)).max()))
    return enc(res, 1e-4), len(grid), worst


def load_gz(p):
    with gzip.open(p, "rt") as f:
        return json.load(f)


def pack_track(rows, dur):
    """Step 13: a recorded motion [[t, q, g], ...] from t = 0 to dur (the arm still before the first and after the last
    sample) -> the engine's packed segment, as a return."""
    rows = [r for r in rows if 0.0 <= r[0] <= dur + 1e-9]
    pts = [[0.0, rows[0][1], rows[0][2]]] + rows + [[dur, rows[-1][1], rows[-1][2]]]
    pts = [p for k, p in enumerate(pts) if k == 0 or p[0] > pts[k - 1][0] + 1e-9]
    return {"n": len(pts), "t": enc([[p[0]] for p in pts], 1e-3), "q": enc([p[1] for p in pts], 1e-4),
            "g": [round(x, 4) for x in pts[0][2]], "dur": round(dur, 4)}


def per_slot_flags(per, allow_hidden=False):
    """{slot: items of the one-pair check} -> {slot: [source not seen, destination not seen]}; refuses a problem
    (allow_hidden, step 13: except slots not seen, in the swap check's first frame, before its second look)."""
    out = {}
    for slot, items in per.items():
        bad = [it for it in items if it["result"] == "fix" and not (allow_hidden and it["name"] == "not_seen")]
        if bad:
            fail(f"the check finds a problem at {slot}: {bad}")
        ns = next((it for it in items if it["name"] == "not_seen"), None)
        sl = ns["slots"] if ns else []
        out[slot] = [int(slot in sl), int(f"to {slot}" in sl)]
    return out


def pack_lane(d, size, load):
    import runner as rn
    import demo_trace as dtr
    idx = json.loads((d / "index.json").read_text())
    canon = load_gz(d / idx["canonical"])
    src, dst = dtr.RACKS[size]
    item = dtr.is_item(size)
    label = f"{size} mL" if not item else size
    lane = {"bodies": {}, "edges": {}, "returns": {}}

    def body_of(e):
        rows = e["rows"]
        b = rows[first_descend(rows):]
        held = [int(r[4] is not None) for r in b]
        return {"n": len(b), "t": enc([[r[0] - b[0][0]] for r in b], 1e-3), "q": enc([r[1] for r in b], 1e-4),
                "g": enc([r[2] for r in b], 1e-4), "held": held,
                "hp": enc([r[5] if r[5] is not None else [0] * 7 for r in b], 1e-4), "ph": [ph(r[3]) for r in b],
                "tube_end": e["tube_end"], "dur": b[-1][0] - b[0][0]}
    for slot, e in canon["edges"].items():
        lane["bodies"][slot] = body_of(e)
    # step 10: a body that turns a joint a full turn more or less than the canonical one between the descent and its
    # end (the carry going the other way round the base) is its own body variant "<slot>@<joint><turns>", taken from
    # the first transfer that makes it; its transfers are composed on it
    variant_rows = {}
    lane["source_seen"] = canon["source_seen"]
    lane["placed_seen"] = canon["placed_seen"]
    fr = canon.get("final_relook")
    if fr:                                       # step 13: the second look at placements the look pose does not show
        lane["final_relook"] = {"event": fr["event"], "placed_seen": fr["placed_seen"]}
    elif item and any(v == "unclear" for v in canon["placed_seen"].values()):
        fail(f"{label} L{load}: placements the look pose does not show, and no second look recorded")
    lane["tubes0"] = canon["at_boundary"]["tubes"]
    nontrivial, body_worst = [], []
    for key, st in idx["states"].items():
        res = load_gz(d / st["file"])
        for slot, e in res["edges"].items():
            rows = e["rows"]
            if str(e["outcome"]).startswith("operator called"):    # T052i: a demo library has placed transfers only
                fail(f"{label} L{load} {key}>{slot}: the transfer ends with the operator called ({e['outcome']})")
            i = first_descend(rows)
            if i is None:
                fail(f"{label} L{load} {key}>{slot}: no descend")
            a = rn.slot_index(slot, src)
            msg = None
            if item:                     # step 9: the item cell's messages (runner.item_message_for)
                mk = rn.item_message_for(e["outcome"], e["actions"], e.get("held_after", False))
                ap = e.get("after_place") or {}
                if ap.get("state") != "seated":
                    fail(f"{label} L{load} {key}>{slot}: the look after the place says {ap}")
                if mk is not None and mk[1] == "info" and e["outcome"].startswith("placed"):
                    # step 13: an info line (a re-seat after the look): the robot goes on, the page shows the
                    # runner's own message (runner.message, its texts and place), never a stop
                    kind = rn.ITEM_TYPES[size]
                    title, happened, did, todo = rn.message_text(mk[0], src, a, dst, a, None, e["outcome"], kind)
                    msg = {"level": "info", "code": mk[0], "tube": rn.slot_name(a, src),
                           "where": rn.where_of(mk[0], src, a, dst, a, e["outcome"]), "title": title,
                           "happened": happened, "robot_did": did,
                           "you_do": todo if isinstance(todo, str) else list(todo), "buttons": [],
                           "outcome": e["outcome"]}
                    mk = None
            else:
                mk = rn.message_for(e["outcome"], e["actions"], src, a, dst, a, size)
            if mk is not None or not e["outcome"].startswith("placed"):
                fail(f"{label} L{load} {key}>{slot}: {e['outcome']} {e['actions']} needs a message {mk}")
            tr = rows[:i + 1]
            info = idx["edges"][f"{key}>{slot}"]
            crow = canon["edges"][slot]["rows"]
            ic = first_descend(crow)
            turn = lambda a, b: [int(round((a[j] - b[j]) / (2 * math.pi))) for j in range(5)]  # noqa: E731
            var = [x - y for x, y in zip(turn(rows[-1][1], crow[-1][1]), turn(rows[i][1], crow[ic][1]))]
            # T052c: the last wrist joint's half turns too. The symmetric gripper may descend half a turn from the
            # canonical body and turn back during the body (bottle100, a drawn layout): the engine's constant half-turn
            # offset (kturn) cannot compose that, so such a transfer gets its own body, as for the full turns. A lane
            # where this is zero (every lane built so far, which all passed the 90-degree limit) is unchanged.
            half = lambda a, b: int(round((a[5] - b[5]) / math.pi))  # noqa: E731
            var.append(half(rows[-1][1], crow[-1][1]) - half(rows[i][1], crow[ic][1]))
            bkey = slot + "".join(f"@{j}{n:+d}" for j, n in enumerate(var) if n)
            # step 13: a transfer with other recoveries than the canonical one (a re-seat after the look: the item
            # lifted and placed again) has another body; its own variant, as for the turns (items only: the tube
            # lanes stay as reviewed, byte for byte)
            if item and list(e["actions"]) != list(canon["edges"][slot]["actions"]):
                bkey += "~" + ("+".join(e["actions"]) or "plain")
            if bkey != slot:
                if bkey not in lane["bodies"]:
                    lane["bodies"][bkey] = body_of(e)
                    variant_rows[bkey] = rows
                crow = variant_rows[bkey]
                ic = first_descend(crow)
            res_flat, res_n, worst = body_residual(rows, i, e["t0"], crow, ic)
            body_worst.append(worst)
            lane["edges"][f"{key}>{slot}"] = {
                "n": len(tr), "t": enc([[r[0] - e["t0"]] for r in tr], 1e-3), "q": enc([r[1] for r in tr], 1e-4),
                "ph": [ph(r[3]) for r in tr], "g": [round(x, 4) for x in tr[0][2]],
                "total": round(rows[-1][0] - e["t0"], 4), "rc": e["robot_cycle_s"], "outcome": e["outcome"],
                "actions": e["actions"], "placed_at": e["placed_at"], "to": info["to"],
                "k": info["descend_turns"], "res": res_flat, "res_n": res_n, "b": bkey}
            if item:                     # step 9: the look after the place and the screens' line, as recorded
                lane["edges"][f"{key}>{slot}"].update(ap=e["after_place"], acts=e.get("acts", []))
                if msg is not None:
                    lane["edges"][f"{key}>{slot}"]["msg"] = msg
            if info["descend_turns"] != int(info["to"].split("/")[1].split("@")[0]):
                nontrivial.append(f"{key}>{slot}")
        ret = res["return"]
        rr = ret["rows"]
        lane["returns"][key] = {"n": len(rr), "t": enc([[r[0] - rr[0][0]] for r in rr], 1e-3),
                                "q": enc([r[1] for r in rr], 1e-4), "g": [round(x, 4) for x in rr[0][2]],
                                "dur": round(rr[-1][0] - rr[0][0], 4), "to": idx["returns"][key]["to"]}
        rl = ret.get("relook")
        if rl:                           # step 13: the second look after this return, as recorded from this state
            lane["returns"][key]["relook"] = {"track": pack_track([[x[0] - rl["rows"][0][0], x[1], x[2]] for x in rl["rows"]],
                                                                  rl["rows"][-1][0] - rl["rows"][0][0]),
                                              "t_event": rl["t_event"]}
        elif lane.get("final_relook"):
            fail(f"{label} L{load}: no second look recorded after the return from {key}")
    if load == 1:
        ab = canon["at_boundary"]
        smp = [s for s in canon["job_start"]["samples"] if s["t"] <= ab["t"] + 1e-9]
        lane["start"] = {"n": len(smp), "t": enc([[s["t"]] for s in smp], 1e-3), "q": enc([s["q"] for s in smp], 1e-4),
                         "g": enc([s["g"] for s in smp], 1e-4), "dur": ab["t"], "w_end": ab["w"],
                         "look_s": next(p["t_job_s"] for p in ab["prechecks"] if p["phase"] == "look")}
        rest = next(p for p in ab["prechecks"] if p["phase"] == "rest")
        lane["check_fixed"] = {it["name"]: it for it in rest["items"] if it["name"] in ("racks", "gripper", "arm")}
        lane["per_slot"] = {"rest": per_slot_flags(canon["precheck_per_slot"]["rest@0"]),
                            "look": per_slot_flags(canon["precheck_per_slot"]["look@1"])}
        if any(v[0] or v[1] for v in lane["per_slot"]["look"].values()):
            fail(f"{label}: a slot is not seen from the look pose")
    else:
        ab = canon["at_boundary"]
        m = ab["messages"][0]
        lane["swap"] = {"message": {k: m[k] for k in ("level", "code", "title", "happened", "robot_did", "you_do",
                                                      "buttons")},
                        "check_s": round(ab["job_s"] - m["t_job_s"], 4), "racks": ab["swaps"][0]["racks"],
                        "found": [{k: v for k, v in ev.items() if k not in ("t_job_s", "wall")}
                                  for ev in ab["events"] if ev.get("robot") == "rack found"]}
        # step 12: the swap check may look a second time (runner.relook_hidden): its last check is the one that counts
        look_keys = sorted((k for k in canon["precheck_per_slot"] if k.startswith("look@")), key=lambda k: int(k[5:]))
        lane["per_slot"] = {"look": per_slot_flags(canon["precheck_per_slot"][look_keys[-1]])}
        sc = canon.get("swap_check") or {}
        if sc.get("event"):                      # step 13: the swap check's second look, drawn and timed as recorded
            if len(look_keys) >= 3:              # a first check from the look pose before the second look
                fail(f"{label} load 2: the swap check looked twice from the look pose")
            lane["swap"]["track"] = pack_track(sc["rows"], sc["dur"])
            lane["swap"]["t_event"], lane["swap"]["event"] = sc["t_event"], sc["event"]
        if any(v[0] or v[1] for v in lane["per_slot"]["look"].values()):
            fail(f"{label} load 2: a slot is not seen from the look pose")
        lane["p_canon"] = idx.get("canonical_p", "P0")
    lane["branches"] = idx["branches"]
    lane["res_dt"] = RES_DT
    lane["body_deg_before_correction"] = round(max(body_worst), 2)
    # step 10: a large correction means the body was composed from the wrong turn of a joint (the official check of
    # step 9 found 362.6 degrees: the base joint a full turn apart); refuse it
    if max(body_worst) > BODY_LIMIT_DEG:
        fail(f"{label} L{load}: a body needs a correction of {max(body_worst):.1f} degrees (limit {BODY_LIMIT_DEG})")
    return lane, nontrivial


def main():
    args = sys.argv[1:]
    import t035_common as tc
    official = tc.take_flag(args, "--official")
    lay_dir = tc.take_option(args, "--layouts", str, None)
    own = tuple(tc.take_option(args, "--own", str, "T035").split(","))   # the run's own protocols (seed guard)
    # T052j (owner, 19 Dec 2026): leave out drawn layouts by slug (a recorded layout whose library is not clean)
    drop = [x for x in tc.take_option(args, "--drop-layouts", str, "").split(",") if x]
    if len(args) != 3:
        sys.exit(__doc__)
    # step 9: several libraries (the tube library, the item library) and cell drawings (tubes, items), comma separated
    libs = [Path(x).resolve() for x in args[0].split(",")]
    cell_jsons = [Path(x).resolve() for x in args[1].split(",")]
    lay_recs, lay_libs = {}, {}                # demo Layout: recording dir -> layouts.json; library dir -> slug
    for ld in (lay_dir.split(",") if lay_dir else []):
        ld = Path(ld).resolve()
        rec = json.loads((ld / "layouts.json").read_text())
        lay_sum = json.loads((ld / "summary.json").read_text())
        if not lay_sum.get("pass"):
            fail(f"the layout recording {ld} did not pass")
        if any(bool(r.get("official")) != official for r in lay_sum["runs"]):
            fail(f"the layout recording {ld} does not match this build (official {official})")
        rec.setdefault("cell", "items")         # T052c's recording (the item cell) names no cell
        if any(r["cell"] == rec["cell"] for r in lay_recs.values()):
            fail(f"two layout recordings of the {rec['cell']} cell: {ld}")
        names = [rec["standard"]["name"]] + [d["name"] for d in rec["drawn"]]
        if len(set(names)) != len(names):
            fail(f"{ld}: two layouts of one name: {names}")
        if lay_recs:
            first = next(iter(lay_recs.values()))["info"]
            for k in ("spots", "table_half_m", "min_gap_mm"):
                if rec["info"].get(k) != first.get(k):
                    fail(f"{ld}: the table ({k}) differs from the other layout recording's")
        cell_types = sorted(rec["standard"]["checks"])
        kept, dropped = [], [d["slug"] for d in rec["drawn"] if d["slug"] in drop]
        for d in rec["drawn"]:
            if d["slug"] in drop:
                print(f"left out (--drop-layouts): {ld.name} {d['slug']} ({d.get('where', d['name'])})", flush=True)
                continue
            lib_d = ld / f"lib-{d['slug']}"
            got = (sorted(map(str, json.loads((lib_d / "manifest.json").read_text())["sizes"]))
                   if (lib_d / "manifest.json").exists() else [])
            if got != cell_types:            # a development sample (t035_demo_layouts.py --n, --lib-types)
                if official or lay_sum.get("sample") is not True:
                    fail(f"{ld}: {d['name']}'s library holds {got}, not every type {cell_types}")
                if not got:
                    print(f"development sample: {ld.name} {d['name']} has no library and is not listed", flush=True)
                    continue
                print(f"development sample: {ld.name} {d['name']} has libraries for {got} only", flush=True)
            kept.append(d)
        rec["drawn"], rec["dropped"] = kept, dropped
        if official and (len(kept) != 2 - len(dropped) or not kept):
            fail(f"{ld}: {len(kept)} drawn layouts kept, {len(dropped)} left out (2 recorded)")
        for d in rec["drawn"]:
            if d["slug"] in lay_libs.values():
                fail(f"{ld}: the slug {d['slug']} is in two layout recordings")
            lay_libs[ld / f"lib-{d['slug']}"] = d["slug"]
            cell_jsons.append(ld / f"cell-{d['slug']}.json")
        lay_recs[ld] = rec
    out = Path(args[2]).resolve()
    if out.exists() and any(out.iterdir()):
        fail(f"{out} is not empty")
    import runner as rn
    import demo_trace as dtr
    mans = {}
    for lib in libs + list(lay_libs):
        man = json.loads((lib / "manifest.json").read_text())
        for n, f in man["files"].items():
            if sha256(lib / n) != f["sha256"]:
                fail(f"{lib / n} does not match the library's manifest")
        if man["log"]:
            fail(f"the library's recording log is not clear: {man['log']}")
        if bool(man["run"].get("official")) != official:
            fail(f"the library {lib} (official {bool(man['run'].get('official'))}) does not match this build "
                 f"(official {official})")
        tc.check_seed_base(man["run"]["seed_base"], official, own=own)
        mans[lib] = man
    bases = {m["run"]["seed_base"] for m in mans.values()}
    cells = [json.loads(c.read_text()) for c in cell_jsons]
    # step 11 (Addendum 3, option A): the tube and the item library may have their own seed bases (the item part is
    # checked again on the cross-table layout with its own seeds); each cell drawing has its own library's seed base
    base_of = {(f"{z}@{lay_libs[lib]}" if lib in lay_libs else str(z)): m["run"]["seed_base"]
               for lib, m in mans.items() for z in m["sizes"]}
    for c, cj in zip(cells, cell_jsons):
        if any(base_of.get(z, c["seed_base"]) != c["seed_base"] for z in c["scene"]):
            fail(f"the cell drawing {cj} is not of its library's seed base")
    if any(bool(c.get("official")) != official for c in cells):
        fail(f"a cell drawing does not match this build (official {official})")
    cell = cells[0]
    for c in cells[1:]:                          # the item cell's scenes and holders; the robot is the same model
        if [b["name"] for b in c["robot"]] != [b["name"] for b in cell["robot"]]:
            fail("the cell drawings' robots differ")
        cell["scene"].update(c["scene"])
        cell["holders"].update(c["holders"])
    sizes_all = [z for lib, m in mans.items() if lib not in lay_libs for z in m["sizes"]]
    keys_lay = [f"{z}@{lay_libs[lib]}" for lib, m in mans.items() if lib in lay_libs for z in m["sizes"]]
    if len(set(map(str, sizes_all))) != len(sizes_all):
        fail(f"a type is in two libraries: {sizes_all}")
    missing = [z for z in list(map(str, sizes_all)) + keys_lay if z not in cell["scene"]]
    if missing:
        fail(f"no cell drawing for {missing}")
    out.mkdir(parents=True, exist_ok=True)
    for name, src in PAGE_FILES.items():
        text = src.read_text(encoding="utf-8")
        if OUTSIDE.search(text):
            fail(f"{src} names an outside address: {OUTSIDE.search(text).group(0)}")
        shutil.copyfile(src, out / name)
    notes = {}
    # tube libraries first: the item cell's settings (runner.configure("items")) stay once set (one cell per process)
    order_libs = sorted(mans, key=lambda lib_: any(dtr.is_item(z) for z in mans[lib_]["sizes"]))
    for lib in order_libs:
        man = mans[lib]
        if any(dtr.is_item(z) for z in man["sizes"]):
            rn.configure("items")
        if lib in lay_libs and (man.get("chain") or man["loads"] != [1, 2]):     # owner, 17 Dec 2026: the job
            fail(f"{lib}: a layout's library must have loads 1 and 2, not a chain")    # options of the standard layout
        for size in man["sizes"]:
            dkey = f"{size}@{lay_libs[lib]}" if lib in lay_libs else str(size)
            dfile = f"data-{size}--{lay_libs[lib]}.js" if lib in lay_libs else f"data-{size}.js"
            src, dst = dtr.RACKS[size]
            data = {"size": size, "src": src, "dst": dst, "hz": man["hz"],
                    # in the runner's run order (rn.tube_pairs): the SBS rack's A1 ... A6 before C1
                    "slots": [rn.slot_name(s, src) for s in sorted(rn.rack_slots(src), key=lambda s: rn.run_key(src, s))],
                    "lanes": {}}
            if dtr.is_item(size):                    # step 9: the item's words and the holders' drawings (server.py)
                import server as sv
                k = rn.ITEM_TYPES[size]
                data["item"] = {"type": size, **{x: k[x] for x in ("label", "word", "words", "holder")}}
                data["holders"] = {x: sv.holder_drawing(x) for x in (src, dst)}
                data["rack_names"] = {x: rn.RACK_NAMES[x] for x in (src, dst)}
            for load in man["loads"]:
                lane, nontrivial = pack_lane(lib / str(size) / f"L{load}", size, load)
                data["lanes"][str(load)] = lane
                notes[f"{dkey}L{load}"] = {"edges": len(lane["edges"]), "states": len(lane["returns"]),
                                           "body_deg_before_correction": lane["body_deg_before_correction"],
                                           "descend_turns_differ": nontrivial}
            data["phases"] = list(PHASES)
            blob = base64.b64encode(gzip.compress(json.dumps(data, separators=(",", ":")).encode(), 9, mtime=0)).decode()
            (out / dfile).write_text("window.TT_DATA = window.TT_DATA || {};\n"
                                     f"window.TT_DATA[\"{dkey}\"] = \"{blob}\";\n")
    # the page loads every type's data that this build holds (index.html lists the tube sizes' files)
    tags = "\n".join([f'<script src="data-{z}.js"></script>' for z in sizes_all]
                     + [f'<script src="data-{k.replace("@", "--")}.js"></script>' for k in keys_lay]
                     + (['<script src="data-layouts.js"></script>'] if lay_recs else []))
    if lay_recs:                                 # demo Layout: the Layout screen's data, as the server gave it
        recs = list(lay_recs.values())
        info = {k: v for k, v in recs[0]["info"].items() if k != "saved"}
        info["cells"] = dict(info["cells"])
        for r in recs:                           # each cell as its own recording's server gave it
            info["cells"][r["cell"]] = r["info"]["cells"][r["cell"]]
        layd = {"info": info, "layouts": []}
        for r in recs:                           # per cell: the standard layout, then Random layout 1, 2, ...
            layd["layouts"].append({"name": r["standard"]["name"], "cell": r["cell"], "builtin": True,
                                    "holders": r["standard"]["holders"], "checks": r["standard"]["checks"]})
            layd["layouts"] += [{"name": f"Random layout {k + 1}", "cell": r["cell"], "where": d.get("where", d["name"]),
                                 "slug": d["slug"], "holders": d["holders"], "checks": d["checks"]}
                                for k, d in enumerate(r["drawn"])]
        for x in layd["layouts"]:
            for c in x["checks"].values():
                c.pop("seconds", None)
        blob = base64.b64encode(gzip.compress(json.dumps(layd, separators=(",", ":")).encode(), 9, mtime=0)).decode()
        (out / "data-layouts.js").write_text(f"window.TT_DATA = window.TT_DATA || {{}};\nwindow.TT_DATA.layouts = \"{blob}\";\n")
    page = (out / "index.html").read_text(encoding="utf-8")
    two = '<script src="data-15.js"></script>\n<script src="data-50.js"></script>'
    if two not in page:
        fail("index.html does not list the data files as expected")
    (out / "index.html").write_text(page.replace(two, tags), encoding="utf-8")
    import report as rp
    (out / "report-css.js").write_text("window.TT_REPORT_CSS = " + json.dumps(rp.CSS) + ";\n")
    blob = base64.b64encode(gzip.compress(json.dumps(cell, separators=(",", ":")).encode(), 9, mtime=0)).decode()
    (out / "data-cell.js").write_text(f"window.TT_DATA = window.TT_DATA || {{}};\nwindow.TT_DATA.cell = \"{blob}\";\n")
    lic = ["The robot arm and gripper models drawn in this page are from MuJoCo Menagerie (commit 526cc49), reduced in "
           "detail and drawn in neutral grey. Their licences follow.\n"]
    for p in LICENCES:
        lic.append(f"\n===== {p.parent.name} =====\n\n" + p.read_text(encoding="utf-8"))
    (out / "robot-model-licence.txt").write_text("".join(lic), encoding="utf-8")
    files = sorted(p for p in out.rglob("*") if p.is_file())
    total = sum(p.stat().st_size for p in files)
    base = next(iter(bases)) if len(bases) == 1 else sorted(bases)
    libraries = [{"dir": str(lib), "manifest_sha256": sha256(lib / "manifest.json"), "run": m["run"], "sizes": m["sizes"],
                  "states": m["states"], "edges": m["edges"], "max_branches": m["max_branches"]}
                 for lib, m in mans.items()]
    manifest = {"format": "tube-transfer-demo/1", "run": tc.run_record(base, official),
                "library": libraries[0], "libraries": libraries, "types": [str(z) for z in sizes_all],
                "cell": {"sha256": sha256(cell_jsons[0]), "mesh_faces": cell["mesh_faces"]},
                "cells": [{"file": str(c), "sha256": sha256(c)} for c in cell_jsons], "lanes": notes,
                "layouts": ([{"dir": str(ld), "cell": r["cell"], "layouts_sha256": sha256(ld / "layouts.json"),
                              "summary_sha256": sha256(ld / "summary.json"),
                              "names": [f"Random layout {k + 1}" for k in range(len(r["drawn"]))],
                              "where": [d.get("where", d["name"]) for d in r["drawn"]],
                              "left_out": r.get("dropped", [])}
                             for ld, r in lay_recs.items()] if lay_recs else None),
                "total_bytes": total,
                "files": {str(p.relative_to(out)): {"bytes": p.stat().st_size, "sha256": sha256(p)} for p in files}}
    (out / "demo-manifest.json").write_text(json.dumps(manifest, indent=1))
    mb = total / 1e6
    print(f"demo built in {out}: {len(files)} files, {mb:.2f} MB; " + json.dumps(notes))
    if mb > TOTAL_LIMIT_MB:
        fail(f"{mb:.2f} MB is over {TOTAL_LIMIT_MB} MB")


if __name__ == "__main__":
    main()
