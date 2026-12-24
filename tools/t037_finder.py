"""T037 step 1 (development check, not evidence): the holder finder, the rack check and the mark reader of v4 against
v5 on T037 development scenes (tools/t037_scene.py) under the D455 (sim/camera_stream.py, noise "d455"), and the two
ways of combining the cameras.

Usage:
  .venv/bin/python tools/t037_finder.py run <out dir> --range 0-49 [--split dev] [--k 1] [--variants v4,v4f,o,c,first,max,o_raw]
      [--coverage]
  .venv/bin/python tools/t037_finder.py merge <out dir> <part dir> ...
  .venv/bin/python tools/t037_finder.py floors <out dir> --split val --range A-B [--full rack15]
      step 2 (Main Reviewer's decision a): the tuning of the "agree" rule's per-type floors on a split that is not the
      step 1 dev scenes. v5 "first" with every floor at 0, so the search's agreement alone decides; for each holder
      found: its check ratio at the agreed pose, the agreement, the arm, and whether it is a right one (the right type,
      centre within 5 mm of the truth) or not. "floors-summary <out dir>" proposes floors from that record.

Variants (each on the same frames of the same scenes):
  v4      the frozen v4 agent (supervisor/agent_id.py, its model), as the cell runs it, on the overhead D455 alone: its
          own holder types (the tube racks and the T024 test racks; it does not know the A000280 rack or the plates)
  v4f     v4's finder and check (find_racks, rack_check) given the new holder types, as T034 section 14.6 measured
          them; no mark read for the new holders (v4 reads the L only)
  o, c    v5 (supervisor/agent_id_v5.py locate) on one camera: the overhead (o) or the corner (c)
  first   v5 on the fused map of both cameras, the overhead first (the corner fills what the overhead lacks)
  max     v5 on the fused map, the highest point of both cameras per cell
  o_raw   v5 on the overhead alone, without the height smoothing
  first_ratio  "first" with v4's check rule (ratio2 >= 0.88, a second search only if not) in place of v5's "agree"
Every variant masks the robot from its joint readings (RobotMask, per camera).
--coverage: also, per object, what each map shows of it (the share of a 6 mm disc at its top seen, and the error of
the highest cell there against the object's top), for the per-camera and fused maps.

Truth (scoring only): holders found (the right type, centre within 20 mm), wrong type at a holder's place, checked,
orientation correct (within 90 degrees of the full yaw) / wrong / unread; holders found where none is (extra). A
holder counts as "next to the arm" when the arm hides more than 5 % of it from the overhead camera (truth: the
segmentation with and without the robot).
"""
import json
import math
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "sim"), str(ROOT / "controller"), str(ROOT / "supervisor"), str(ROOT / "tools")]

import numpy as np  # noqa: E402

import agent_id as ag4  # noqa: E402
import agent_id_v5 as ag5  # noqa: E402
import t037_scene as t5  # noqa: E402

VARIANTS = ("v4", "v4f", "o", "c", "first", "max", "o_raw", "first_ratio")
ARM_SHARE = 0.05
CAM_O, CAM_C = t5.CAMERAS


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def score_holders(truth, found):
    """found: [{"type", "centre", "checked", "orientation", "yaw_full"}]."""
    used, rows = set(), []
    for t in truth["racks"]:
        arm = t["arm_hidden"][CAM_O] or 0.0
        row = {"type": t["type"], "half_turn": t["half_turn"], "arm": arm > ARM_SHARE, "arm_share": arm}
        near = [(math.hypot(f["centre"][0] - t["centre_true"][0], f["centre"][1] - t["centre_true"][1]), k)
                for k, f in enumerate(found) if k not in used]
        near = [n for n in near if n[0] < 0.02]
        same = [n for n in near if found[n[1]]["type"] == t["type"]]
        if not same:
            row["found"] = False
            if near:
                row["wrong_type"] = found[min(near)[1]]["type"]
                used.add(min(near)[1])
            rows.append(row)
            continue
        dist, k = min(same)
        used.add(k)
        f = found[k]
        row.update(found=True, centre_err_mm=round(dist * 1000, 2), checked=bool(f.get("checked", True)),
                   ratio2=(f.get("check") or {}).get("ratio2"))
        if f.get("orientation") == "read":
            e = math.degrees(wrap(f["yaw_full"] - t["yaw_true"]))
            row["orientation"] = "correct" if abs(e) < 90 else "wrong"
            row["yaw_err_deg"] = round(e, 3)
        elif "orientation" in f:
            row["orientation"] = "unread"
            row["reason"] = (f.get("mark") or {}).get("reason")
        rows.append(row)
    extra = [{"type": f["type"], "centre": f["centre"], "checked": bool(f.get("checked", True))}
             for k, f in enumerate(found) if k not in used]
    return {"holders": rows, "extra": extra}


def obj_top(o, sc_obj):
    it = t5.ITEMS.get(o["class"])
    if o["class"] == "other":
        size = sc_obj["size"]
        if sc_obj["shape"] == "box":
            return 2 * size[2]
        return 2 * size[1] if o["pose"] == "standing" else 2 * size[0]
    if o["pose"] == "standing":
        return o["xyz"][2] + it.length
    if o["pose"] == "lying":
        return 2 * max(p[2] for p in it.parts if p[3] != "cap")
    return None


def coverage(om, truth, scene):
    """Per object (visible in either camera): the share of a 6 mm disc at its top xy the map has a height for, and the
    highest cell there against the object's top."""
    objs = {o["name"]: o for o in scene["objects"]}
    out = []
    for o in truth["objects"]:
        if all(o["hidden"].values()):
            continue
        top = obj_top(o, objs[o["name"]])
        xy = o["xyz"][:2] if o["where"] == "rack" or o["pose"] == "standing" else o["centre"][:2]
        a, b = np.clip(om.cell(np.asarray(xy) - 0.007), 0, ag5.N), np.clip(om.cell(np.asarray(xy) + 0.007) + 1, 0, ag5.N)
        ii, jj = np.meshgrid(np.arange(a[0], b[0]), np.arange(a[1], b[1]), indexing="ij")
        disc = np.hypot(ii * ag5.RES - ag5.HALF + ag5.RES / 2 - xy[0], jj * ag5.RES - ag5.HALF + ag5.RES / 2 - xy[1]) <= 0.006
        z = om.Z[ii, jj][disc]
        fin = np.isfinite(z)
        rec = {"name": o["name"], "class": o["class"], "where": o["where"], "arm_o": o["arm_hidden"][CAM_O],
               "arm_c": o["arm_hidden"][CAM_C], "hidden_o": o["hidden"][CAM_O], "hidden_c": o["hidden"][CAM_C],
               "seen": round(float(fin.mean()), 3) if len(z) else 0.0}
        if top is not None and fin.any():
            rec["top_err_mm"] = round(float(z[fin].max() - top) * 1000, 2)
        out.append(rec)
    return out


def run(out, split, a, b, k, variants, cover):
    t5.check_split(split)
    out.mkdir(parents=True, exist_ok=True)
    (out / "setup.json").write_text(json.dumps({"split": split, "seed_base": t5.SPLITS[split], "range": [a, b], "k": k,
                                                "variants": list(variants), "coverage": cover,
                                                "v4_checkpoint": str(ag4.CHECKPOINT)}, indent=1))
    cal = t5.calibs()
    import camera_stream as cs
    cal4 = {sp.name: ag4.CameraCalib.from_mount(sp.pos, sp.target, sp.fovy_deg, sp.size, sp.roll_deg)
            for sp in (cs.d455_overhead_spec(), cs.d455_second_spec())}
    net4 = ag4.shared_net() if "v4" in variants else None
    with open(out / "scenes.jsonl", "w") as fh:
        for i in range(a, b + 1):
            t0 = time.perf_counter()
            sc = t5.draw(t5.SPLITS[split] + i, split, i)
            s = t5.Scene(sc)
            fr = s.frames(k, seed=t5.SPLITS[split] + i)
            ide = s.ideal()
            truth = s.truth(ide)
            robot = ag5.RobotMask(s.model)
            q = robot.joint_reading(s.data)
            views = []
            for name in t5.CAMERAS:
                f = fr[name][0]
                views.append({"name": name, "calib": cal[name], "depth": f.depth, "rgb": f.rgb,
                              "mask": robot.mask(cal[name], q)})
            res = {"index": i, "seed": sc["seed"], "arm_mode": sc["arm"]["mode"], "variants": {}, "timing_s": {},
                   "truth_holders": [{"type": r["type"], "arm_o": r["arm_hidden"][CAM_O], "arm_c": r["arm_hidden"][CAM_C]}
                                     for r in truth["racks"]]}
            vo = views[0]
            for v in variants:
                tv = time.perf_counter()
                with np.errstate(all="ignore"):
                    if v == "v4":
                        rep = ag4.IdentificationAgent(cal4[CAM_O], net=net4).look(vo["rgb"], vo["depth"],
                                                                                  robot_mask=vo["mask"])
                        found = rep["racks"]
                    elif v == "v4f":
                        P = cal4[CAM_O].points(vo["depth"]).reshape(-1, 3)
                        P[vo["mask"].reshape(-1)] = np.nan
                        P, _ = ag4.level(P)
                        om4 = ag4.Ortho(P, vo["rgb"])
                        sel = np.isfinite(P[:, 2]) & (P[:, 2] < ag4.ROBOT_ABOVE_M)
                        found = ag4.find_racks(P[sel], types=ag5.RACK_TYPES)
                        col = vo["rgb"].reshape(-1, 3)[sel]
                        for r in found:
                            rt = ag5.RACK_TYPES[r["type"]]
                            r["check"] = ag4.rack_check(om4, rt, r["centre"], r["yaw"])
                            r["checked"] = r["check"]["ratio2"] >= ag4.CHECK_MIN
                            if r["type"] in ("rack15", "rack50"):
                                r["mark"] = ag4.read_mark(P[sel], col, rt, r["centre"], r["yaw"])
                                r["orientation"] = "read" if r["mark"]["status"] == "ok" else "unread"
                                r["yaw_full"] = r["mark"].get("yaw", r["yaw"])
                    else:
                        vs = {"o": [views[0]], "c": [views[1]], "first": views, "max": views, "o_raw": [views[0]],
                              "first_ratio": views}[v]
                        ag5.CHECK_MODE = "ratio" if v == "first_ratio" else "agree"
                        om, found = ag5.locate(vs, mode="max" if v == "max" else "first", smooth=v != "o_raw")
                        ag5.CHECK_MODE = "agree"
                        if cover and v in ("o", "c", "first", "max"):
                            res.setdefault("coverage", {})[v] = coverage(om, truth, sc)
                res["timing_s"][v] = round(time.perf_counter() - tv, 3)
                sh = score_holders(truth, found)
                sh["found_raw"] = [{"type": f["type"], "centre": f["centre"], "check": f.get("check"),
                                    "checked": f.get("checked"), "orientation": f.get("orientation"),
                                    "refit": {kk: f["refit"][kk] for kk in ("moved_mm", "turned_deg", "accepted")
                                              if kk in f["refit"]} if f.get("refit") else None,
                                    "mark": {kk: vv for kk, vv in (f.get("mark") or {}).items()}} for f in found]
                res["variants"][v] = sh
            fh.write(json.dumps(res, default=float) + "\n")
            fh.flush()
            line = []
            for v in variants:
                h = res["variants"][v]["holders"]
                line.append(f"{v} {sum(r['found'] for r in h)}/{len(h)} or {sum(r.get('orientation') == 'correct' for r in h)}"
                            f" w{sum(r.get('orientation') == 'wrong' for r in h)} x{len(res['variants'][v]['extra'])}")
            print(f"{split} {i} ({sc['arm']['mode']}): " + "; ".join(line) + f" ({time.perf_counter() - t0:.1f} s)",
                  flush=True)


def summarise(rows, variants):
    S = {"scenes": len(rows)}
    types = list(t5.HOLDERS)
    for v in variants:
        V = {}
        for group, pick in (("all", lambda r: True), ("arm", lambda r: r["arm"]), ("clear", lambda r: not r["arm"])):
            for ty in ["all"] + types:
                hs = [h for s in rows for h in s["variants"][v]["holders"] if pick(h) and (ty == "all" or h["type"] == ty)]
                if not hs:
                    continue
                f = [h for h in hs if h["found"]]
                V[f"{group}/{ty}"] = {
                    "holders": len(hs), "found": len(f), "wrong_type": sum("wrong_type" in h for h in hs),
                    "checked": sum(h.get("checked", False) for h in f),
                    "correct": sum(h.get("orientation") == "correct" for h in f),
                    "wrong": sum(h.get("orientation") == "wrong" for h in f),
                    "unread": sum(h.get("orientation") == "unread" for h in f),
                    "half_turns": sum(h["half_turn"] for h in hs),
                    "half_turns_correct": sum(h["half_turn"] and h.get("orientation") == "correct" for h in f)}
        ex = [e for s in rows for e in s["variants"][v]["extra"]]
        V["extra"] = {"total": len(ex), "checked": sum(e["checked"] for e in ex),
                      "by_type": {t: sum(e["type"] == t for e in ex) for t in sorted({e["type"] for e in ex})}}
        tm = [s["timing_s"][v] for s in rows]
        V["time_s"] = {"median": round(float(np.median(tm)), 3), "p95": round(float(np.percentile(tm, 95)), 3),
                       "worst": round(float(max(tm)), 3)}
        S[v] = V
    cov = [s for s in rows if "coverage" in s]
    if cov:
        C = {}
        for v in cov[0]["coverage"]:
            for group, pick in (("all", lambda o: True), ("arm_o>0.3", lambda o: (o["arm_o"] or 0) > 0.3),
                                ("hidden_o", lambda o: o["hidden_o"])):
                ob = [o for s in cov for o in s["coverage"][v] if pick(o)]
                if not ob:
                    continue
                err = np.array([abs(o["top_err_mm"]) for o in ob if "top_err_mm" in o])
                C[f"{v}/{group}"] = {"objects": len(ob), "seen_mean": round(float(np.mean([o["seen"] for o in ob])), 3),
                                     "top_seen": int(len(err)), "seen_none": sum(o["seen"] == 0 for o in ob),
                                     "abs_top_err_mm_median": round(float(np.median(err)), 2) if len(err) else None,
                                     "abs_top_err_mm_p90": round(float(np.percentile(err, 90)), 2) if len(err) else None,
                                     "top_err_over_10mm": int((err > 10).sum())}
        S["coverage"] = {"scenes": len(cov), **C}
    return S


FLOOR_MARGIN = 0.03         # a proposed floor: the lowest ratio of a right holder clear of the arm, less this
RIGHT_M = 0.005             # a right holder for the floors: the right type, centre within this of the truth
WRONG_FAR_M = 0.010         # a wrong pose that matters: centre more than this off (a slot or more; 5 to 10 mm: the right
                            # holder just past RIGHT_M). The floor stays above every such pose the search agreed with,
                            # clear of the arm, by WRONG_MARGIN
WRONG_MARGIN = 0.01


def floors(out, split, a, b, full=()):
    t5.check_split(split)
    if split in ("dev", "test"):
        sys.exit("floors: tune on train or val scenes (dev was step 1's set, test is held out)")
    out.mkdir(parents=True, exist_ok=True)
    cal = t5.calibs()
    saved = dict(ag5.CHECK_FLOOR)
    for t in ag5.CHECK_FLOOR:
        ag5.CHECK_FLOOR[t] = 0.0
    try:
        with open(out / "floors.jsonl", "w") as fh:
            for i in range(a, b + 1):
                seed = t5.SPLITS[split] + i
                sc = t5.draw(seed, split, i, full=full)
                if full and not any(h["type"] in full for h in sc["racks"]):
                    continue
                s = t5.Scene(sc)
                fr = s.frames(1, seed=seed)
                truth = s.truth(s.ideal())
                robot = ag5.RobotMask(s.model)
                q = robot.joint_reading(s.data)
                views = [{"name": n, "calib": cal[n], "depth": fr[n][0].depth, "rgb": fr[n][0].rgb,
                          "mask": robot.mask(cal[n], q)} for n in t5.CAMERAS]
                with np.errstate(all="ignore"):
                    _, found = ag5.locate(views)
                rows = []
                for f in found:
                    near = [(math.hypot(f["centre"][0] - t["centre_true"][0], f["centre"][1] - t["centre_true"][1]), t)
                            for t in truth["racks"] if t["type"] == f["type"]]
                    d, t = min(near, key=lambda x: x[0]) if near else (1.0, None)
                    rows.append({"type": f["type"], "ratio2": f["check"]["ratio2"], "agreed": bool(f["checked"]),
                                 "under_arm": bool(f["under_arm"]), "centre_err_mm": round(d * 1000, 2),
                                 "right": d <= RIGHT_M,
                                 "moved_mm": (f.get("refit") or {}).get("moved_mm"),
                                 "turned_deg": (f.get("refit") or {}).get("turned_deg"),
                                 "second": (f.get("refit") or {}).get("second"), "edges": f.get("edges")})
                fh.write(json.dumps({"index": i, "seed": seed, "arm_mode": sc["arm"]["mode"], "holders": rows}) + "\n")
                fh.flush()
                print(f"{split} {i}: " + "; ".join(f"{r['type']} {r['ratio2']:.3f} {'ok' if r['agreed'] else 'no'}"
                                                   f"{' arm' if r['under_arm'] else ''} {r['centre_err_mm']} mm"
                                                   for r in rows), flush=True)
    finally:
        ag5.CHECK_FLOOR.update(saved)


def floors_summary(out):
    rows = [h for p in sorted(Path(out).glob("**/floors.jsonl")) for l in open(p) for h in json.loads(l)["holders"]]
    S = {}
    for t in ag5.RACK_TYPES:
        hs = [h for h in rows if h["type"] == t]
        right = [h["ratio2"] for h in hs if h["right"] and h["agreed"] and not h["under_arm"]]
        wrong = [h["ratio2"] for h in hs if not h["right"] and h["agreed"]]
        far = [h["ratio2"] for h in hs if h["agreed"] and not h["under_arm"] and h["centre_err_mm"] > WRONG_FAR_M * 1000]
        lo = min(right) - FLOOR_MARGIN if right else None
        hi = max(far) + WRONG_MARGIN if far else None
        S[t] = {"right_agreed_clear": len(right), "right_min": min(right) if right else None,
                "right_p05": round(float(np.percentile(right, 5)), 4) if right else None,
                "wrong_agreed": len(wrong), "wrong_max": max(wrong) if wrong else None,
                "wrong_ratios": sorted(wrong)[-10:],
                "right_under_arm": [h["ratio2"] for h in hs if h["right"] and h["under_arm"]][:20],
                "wrong_far_agreed_clear": sorted(far),
                "floor_proposed": (None if lo is None else
                                   round(math.ceil(max(lo, hi or 0.0) * 100 - 1e-9) / 100, 2))}
    (Path(out) / "floors_summary.json").write_text(json.dumps(S, indent=1))
    print(json.dumps(S, indent=1))


def main():
    args = sys.argv[1:]
    if args[0] == "floors-summary":
        floors_summary(Path(args[1]))
        return
    if args[0] == "floors":
        floors(Path(args[1]), args[args.index("--split") + 1], *(int(x) for x in args[args.index("--range") + 1].split("-")),
               full=tuple(args[args.index("--full") + 1].split(",")) if "--full" in args else ())
        return
    if args[0] == "merge":
        out = Path(args[1])
        rows = [json.loads(l) for p in args[2:] for l in open(Path(p) / "scenes.jsonl")]
        rows.sort(key=lambda r: r["index"])
        variants = [v for v in VARIANTS if all(v in r["variants"] for r in rows)]
        out.mkdir(parents=True, exist_ok=True)
        S = summarise(rows, variants)
        (out / "summary.json").write_text(json.dumps(S, indent=1))
        print(json.dumps(S, indent=1))
        return
    out = Path(args[1])
    split = args[args.index("--split") + 1] if "--split" in args else "dev"
    a, b = (int(x) for x in args[args.index("--range") + 1].split("-"))
    k = int(args[args.index("--k") + 1]) if "--k" in args else 1
    variants = args[args.index("--variants") + 1].split(",") if "--variants" in args else list(VARIANTS)
    run(out, split, a, b, k, variants, "--coverage" in args)
    rows = [json.loads(l) for l in open(out / "scenes.jsonl")]
    (out / "summary.json").write_text(json.dumps(summarise(rows, variants), indent=1))


if __name__ == "__main__":
    main()
