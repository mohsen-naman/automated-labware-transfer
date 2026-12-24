"""T024 development validation of the AI agent on held-out scenes (tools/t024_scene.py, split "test").

Usage:
  .venv/bin/python tools/t024_eval.py stress <out dir> --range 0-99 [--split stress|stress2] [--images 4]
      [--conditions clean,depth2,...] [--checkpoint path]
  .venv/bin/python tools/t024_eval.py stress-merge <out dir> <part dir> ...
  .venv/bin/python tools/t024_eval.py merge <out dir> <part dir> ...     (summarise parts run in parallel)
  .venv/bin/python tools/t024_eval.py <out dir> [--split test] [--range 0-149] [--images 12] [--checkpoint path]
      [--threads N] [--depth-noise-mm S] [--no-mark]
T028 registered splits (benchmark/protocols/T028-protocol.md): --split official (150 scenes, 0-149) and, for stress,
--split official_stress (100 scenes, 0-99, every condition of CONDITIONS). With them only --range (a part of the
registered scenes) and --images are allowed; the merges refuse anything but every registered scene exactly once.
--no-rack-check: the agent without T029's rack check (as registered in T028), for the paired comparison.
T029 registered splits (benchmark/protocols/T029-protocol.md): t029 (150) and t029_stress (100), each run with and
without --no-rack-check.
--no-mark: the same scenes with unmarked racks (a safety check: the mark reader must read none of them).
Writes <out dir>/scenes.jsonl (one line per scene: the agent's report against the truth), summary.json and, for the
first --images scenes, <out dir>/images/<split>_<index>.png (the camera view with the agent's labels drawn on).

The agent sees only the rendered colour and depth images and the camera calibration (supervisor/agent_id.py). The
truth (scene draw and simulator poses after settling) is used here only to score:
  racks     found (same type, centre within 20 mm), orientation read correctly (within 5 degrees of the full yaw),
            read wrongly (the unsafe outcome), or not read
  objects   each visible object against the agent's proposal at its place: a slot proposal at its slot (within
            10 mm), or the nearest free proposal (within 60 mm of its centre); a slot or object the agent lists
            nothing for counts as "none" (missed)
  out of place  found: a truth out-of-place object whose matched proposal is flagged out of place; false alarm: a
            flagged proposal matched to an object in place, or to nothing
"""
import json
import math
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "sim"), str(ROOT / "controller"), str(ROOT / "supervisor"), str(ROOT / "tools")]

import numpy as np  # noqa: E402

import agent_id as ag  # noqa: E402
import labware as lw  # noqa: E402
import t024_scene as ts  # noqa: E402

TRUTH_CLASSES = ("tube15", "tube50", "bottle100", "bottle250", "cryovial", "other")
SHORT = {"tube15": "15 mL", "tube50": "50 mL", "bottle100": "100 mL bottle", "bottle250": "250 mL bottle",
         "cryovial": "cryovial", "other": "unexpected", "none": "none", "hidden": "not visible"}


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def score_scene(sc, truth, rep):
    racks_t, racks_a = truth["racks"], rep["racks"]
    used, rk = set(), []
    for t in racks_t:
        cand = [(math.hypot(a["centre"][0] - t["centre_true"][0], a["centre"][1] - t["centre_true"][1]), k)
                for k, a in enumerate(racks_a) if a["type"] == t["type"] and k not in used]
        cand = [c for c in cand if c[0] < 0.02]
        r = {"type": t["type"], "turned": t["turned"], "half_turn": t["half_turn"],
             "yaw_true_deg": round(math.degrees(t["yaw_true"]), 2)}
        if not cand:
            r["found"] = False
            rk.append(r)
            continue
        dist, k = min(cand)
        used.add(k)
        a = racks_a[k]
        r.update(found=True, agent=k, centre_err_mm=round(dist * 1000, 2), check=a.get("check"), checked=a.get("checked", True),
                 yaw_err_mod_pi_deg=round(math.degrees((a["yaw"] - t["yaw_true"] + math.pi / 2) % math.pi - math.pi / 2), 3))
        if a["orientation"] == "read":
            e = math.degrees(wrap(a["yaw_full"] - t["yaw_true"]))
            r["orientation"] = "correct" if abs(e) < 90 else "wrong"      # the half turn: the mark's decision
            r["yaw_off_5deg"] = abs(e) >= 5                                 # the rack finder's own yaw error
            r["yaw_err_deg"] = round(e, 3)
        else:
            r["orientation"] = "unread"
            r["reason"] = a["mark"].get("reason")
        rk.append(r)
    extra_racks = [k for k in range(len(racks_a)) if k not in used]
    rack_of_agent = {r["agent"]: i for i, r in enumerate(rk) if r.get("found")}
    # objects
    dets = rep["objects"]
    taken = set()
    rows = []
    tr_racks = {r["name"]: i for i, r in enumerate(sc["racks"])}
    for o in truth["objects"]:
        row = {"name": o["name"], "class": o["class"], "pose": o["pose"], "where": o["where"],
               "out_of_place": o["out_of_place"], "reason": o.get("reason"), "hidden": o["hidden"]}
        if o["hidden"]:
            rows.append(row)
            continue
        best = None
        if o["where"] == "rack":
            ti = tr_racks[o["rack"]]
            found = rk[ti].get("found")
            row["rack_found"] = bool(found)
            if found:
                for k, d in enumerate(dets):
                    if d["kind"] != "slot" or k in taken or d["rack"] != rk[ti]["agent"]:
                        continue
                    dist = math.hypot(d["centre"][0] - o["slot_xy"][0], d["centre"][1] - o["slot_xy"][1])
                    if dist < 0.010 and (best is None or dist < best[0]):
                        best = (dist, k)
        else:
            for k, d in enumerate(dets):
                if d["kind"] != "free" or k in taken:
                    continue
                dist = math.hypot(d["centre"][0] - o["centre"][0], d["centre"][1] - o["centre"][1])
                if dist < 0.06 and (best is None or dist < best[0]):
                    best = (dist, k)
        if best is None:
            row.update(pred="none", flagged=False)
        else:
            taken.add(best[1])
            d = dets[best[1]]
            row.update(pred=d["class"], conf=round(d["conf"], 4), pred_pose=d.get("pose"), flagged=d["out_of_place"],
                       agent_reason=d["reason"], det=best[1])
        rows.append(row)
    false_dets = [{"kind": d["kind"], "class": d["class"], "conf": round(d["conf"], 3), "flagged": d["out_of_place"],
                   "reason": d["reason"], "centre": [round(x, 3) for x in d["centre"]],
                   **({"rack_type": d["rack_type"]} if d["kind"] == "slot" else {})}
                  for k, d in enumerate(dets) if k not in taken and d["class"] not in ("none", "hidden")]
    # the fixed rules' work (v3): for each proposal a rule overrode, what the network said against the truth there
    gates = []
    for g in rep.get("gates", []):
        truth_cls = "none"
        for o in truth["objects"]:
            if g["kind"] == "slot" and "slot_xy" in o and o["where"] == "rack":
                if math.hypot(o["slot_xy"][0] - g["centre"][0], o["slot_xy"][1] - g["centre"][1]) < 0.010:
                    truth_cls = o["class"]
            elif g["kind"] == "free" and o["where"] != "rack":
                if math.hypot(o["centre"][0] - g["centre"][0], o["centre"][1] - g["centre"][1]) < 0.06:
                    truth_cls = o["class"]
        rule = "empty hole" if g["gate"] == "empty" else ("does not fit the hole" if "fit" in g["gate"] else "height")
        gates.append({"rule": rule, "net_class": g["net_class"], "truth": truth_cls,
                      "caught": g["net_class"] != truth_cls})
    return {"racks": rk, "extra_racks": [{"type": racks_a[k]["type"], "centre": racks_a[k]["centre"],
                                          "check": racks_a[k].get("check"), "checked": racks_a[k].get("checked", True)}
                                         for k in extra_racks],
            "objects": rows, "false_detections": false_dets, "rack_of_agent": rack_of_agent, "gates": gates}


def draw_labels(rgb, calib, rep, scored, path):
    from PIL import Image, ImageDraw, ImageFont
    img = Image.fromarray(rgb)
    dr = ImageDraw.Draw(img)
    try:
        font = ImageFont.truetype("/System/Library/Fonts/Supplemental/Arial.ttf", 13)
    except OSError:
        font = ImageFont.load_default()
    for k, r in enumerate(rep["racks"]):
        rt = lw.RACK_TYPES[r["type"]]
        w, d = rt.size_xy
        R = np.array([[math.cos(r["yaw_full"]), -math.sin(r["yaw_full"])], [math.sin(r["yaw_full"]), math.cos(r["yaw_full"])]])
        corners = [np.asarray(r["centre"]) + R @ np.array(c) for c in ((-w / 2, -d / 2), (w / 2, -d / 2), (w / 2, d / 2), (-w / 2, d / 2))]
        uv = [calib.project([c[0], c[1], rt.grid_z]) for c in corners]
        col = (30, 160, 60) if r["orientation"] == "read" else (230, 140, 0)
        dr.line(uv + [uv[0]], fill=col, width=2)
        if r["orientation"] == "read":
            u, v = uv[0]
            dr.ellipse([u - 6, v - 6, u + 6, v + 6], outline=(0, 90, 255), width=3)
        u, v = calib.project([r["centre"][0], r["centre"][1], rt.grid_z + 0.03])
        label = f"{SHORT.get(lw.RACK_EXPECTS[r['type']], r['type'])} rack" + ("" if r["orientation"] == "read" else ", A1 not read")
        dr.text((uv[1][0] + 4, uv[1][1] + 2), label, fill=col, font=font)
    tops = {"tube15": 0.125, "tube50": 0.12, "bottle100": 0.115, "bottle250": 0.16, "cryovial": 0.05}
    for k, o in enumerate(rep["objects"]):
        it_top = tops.get(o["class"], 0.05)
        h = it_top if (o["kind"] == "slot" or o.get("pose") == "standing") else 0.02
        u, v = calib.project([o["centre"][0], o["centre"][1], h])
        if o["class"] == "hidden":      # under the arm this look: no label
            dr.ellipse([u - 5, v - 5, u + 5, v + 5], outline=(130, 130, 130), width=2)
            continue
        oop = o["out_of_place"]
        col = (220, 30, 30) if oop else (20, 130, 220)
        if o["kind"] == "free" or oop:
            dr.rectangle([u - 14, v - 14, u + 14, v + 14], outline=col, width=2)
            if o["kind"] == "slot":
                txt = SHORT[o["class"]] + " in a " + SHORT[lw.RACK_EXPECTS[o["rack_type"]]] + " slot"
            else:
                txt = SHORT[o["class"]] + f" {o['pose']} on the table"
            if o["conf"] < ag.CONF_MIN:
                txt = f"unidentified ({SHORT[o['class']]}?)"
            dr.text((u + 16, v - 8), f"{txt} {o['conf']:.2f}", fill=col, font=font)
        else:
            dr.ellipse([u - 3, v - 3, u + 3, v + 3], fill=col)
    dr.rectangle([8, 8, 720, 30], fill=(255, 255, 255))
    dr.text((14, 12), "blue dot: identified, in place    red box: out of place    blue ring: A1 mark read    grey ring: not visible",
            fill=(40, 40, 40), font=font)
    img.save(path)


def summarise(rows):
    S = {}
    rk = [r for s in rows for r in s["racks"]]
    found = [r for r in rk if r["found"]]
    S["racks"] = {"total": len(rk), "found": len(found), "turned": sum(r["turned"] for r in rk),
                  "half_turns": sum(r["half_turn"] for r in rk),
                  "orientation_correct": sum(r.get("orientation") == "correct" for r in rk),
                  "orientation_wrong": sum(r.get("orientation") == "wrong" for r in rk),
                  "orientation_unread": sum(r.get("orientation") == "unread" for r in rk),
                  "turned_correct": sum(r.get("orientation") == "correct" for r in rk if r["turned"]),
                  "half_turns_correct": sum(r.get("orientation") == "correct" for r in rk if r["half_turn"]),
                  "half_turns_found": sum(r["found"] for r in rk if r["half_turn"]),
                  "extra_racks": sum(len(s["extra_racks"]) for s in rows),
                  "yaw_off_5deg": sum(bool(r.get("yaw_off_5deg")) for r in rk),
                  "centre_err_mm_max": max((r["centre_err_mm"] for r in found), default=None),
                  "centre_err_mm_mean": round(float(np.mean([r["centre_err_mm"] for r in found])), 3) if found else None,
                  "by_type": {t: {"total": sum(r["type"] == t for r in rk), "found": sum(r["type"] == t and r["found"] for r in rk),
                                  "correct": sum(r["type"] == t and r.get("orientation") == "correct" for r in rk)}
                              for t in lw.RACK_TYPES}}
    ob = [o for s in rows for o in s["objects"]]
    vis = [o for o in ob if not o["hidden"]]
    cols = list(lw.CLASSES) + ["hidden"]
    conf = np.zeros((len(TRUTH_CLASSES), len(cols)), int)
    for o in vis:
        conf[TRUTH_CLASSES.index(o["class"]), cols.index(o["pred"])] += 1
    per = {}
    for i, c in enumerate(TRUTH_CLASSES):
        n = int(conf[i].sum())
        per[c] = {"objects": n, "correct": int(conf[i, cols.index(c)]),
                  "accuracy": round(conf[i, cols.index(c)] / n, 5) if n else None}
    correct = sum(o["pred"] == o["class"] for o in vis)
    S["objects"] = {"total": len(ob), "hidden": len(ob) - len(vis), "scored": len(vis), "correct": correct,
                    "accuracy": round(correct / len(vis), 5) if vis else None, "per_class": per,
                    "confusion": {"rows_truth": list(TRUTH_CLASSES), "columns_predicted": cols, "counts": conf.tolist()},
                    "in_missed_racks": sum(1 for o in vis if o["where"] == "rack" and not o.get("rack_found", True)),
                    "unidentified": sum(1 for o in vis if o.get("conf") is not None and o["conf"] < ag.CONF_MIN)}
    pairs = {"15 vs 50 mL": ("tube15", "tube50"), "small vs large bottle": ("bottle100", "bottle250"),
             "cryovial vs 15 mL": ("cryovial", "tube15")}
    S["objects"]["size_confusions"] = {k: {f"{a} as {b}": int(conf[TRUTH_CLASSES.index(a), cols.index(b)]),
                                           f"{b} as {a}": int(conf[TRUTH_CLASSES.index(b), cols.index(a)])}
                                       for k, (a, b) in pairs.items()}
    # standing or lying, for the five known classes on the table (an unexpected box has no defined pose)
    free = [o for o in vis if o["where"] != "rack" and o["class"] != "other" and o.get("pred_pose")]
    S["objects"]["pose_free"] = {"scored": len(free), "correct": sum(o["pred_pose"] == ("standing" if o["pose"] == "standing" else "lying") for o in free)}
    oop = [o for o in vis if o["out_of_place"]]
    kinds = {}
    for o in oop:
        k = ("unexpected object" if o["class"] == "other" else "on the table" if o["where"] == "table"
             else "fell out of a slot" if o["where"] == "fallen" else "wrong slot")
        kinds.setdefault(k, [0, 0])
        kinds[k][0] += 1
        kinds[k][1] += bool(o["flagged"])
    fa_inplace = sum(1 for o in vis if not o["out_of_place"] and o["flagged"])
    fa_unmatched = sum(1 for s in rows for d in s["false_detections"] if d["flagged"])
    n_sc = len(rows)
    S["out_of_place"] = {"cases": len(oop), "found": sum(bool(o["flagged"]) for o in oop),
                         "found_rate": round(sum(bool(o["flagged"]) for o in oop) / len(oop), 5) if oop else None,
                         "by_kind": {k: {"cases": v[0], "found": v[1]} for k, v in kinds.items()},
                         "false_alarms": fa_inplace + fa_unmatched, "false_alarms_in_place_objects": fa_inplace,
                         "false_alarms_no_object": fa_unmatched, "scenes": n_sc,
                         "false_alarms_per_scene": round((fa_inplace + fa_unmatched) / n_sc, 4) if n_sc else None,
                         "scenes_with_a_false_alarm": sum(1 for s in rows if any(d["flagged"] for d in s["false_detections"])
                                                          or any(not o["hidden"] and not o["out_of_place"] and o["flagged"]
                                                                 for o in s["objects"]))}
    S["false_detections"] = sum(len(s["false_detections"]) for s in rows)
    t = [s["timing_s"]["total"] for s in rows]
    S["runtime_s"] = {"looks": len(t), "median": round(float(np.median(t)), 3), "p95": round(float(np.percentile(t, 95)), 3),
                      "max": round(float(np.max(t)), 3),
                      "parts_median": {k: round(float(np.median([s["timing_s"][k] for s in rows])), 3)
                                       for k in rows[0]["timing_s"]}}
    return S


def rescore(row):
    """Rows scored before 02:45 on 10 December counted a read as wrong when the full yaw was 5 degrees or more off,
    which mixed the rack finder's yaw error into the mark's half-turn decision. Score the decision (within 90
    degrees) and count the finder's yaw error apart (yaw_off_5deg)."""
    for r in row["racks"]:
        if "yaw_err_deg" in r:
            r["orientation"] = "correct" if abs(r["yaw_err_deg"]) < 90 else "wrong"
            r["yaw_off_5deg"] = abs(r["yaw_err_deg"]) >= 5
    if "safety" in row:
        row["safety"] = safety_counts(row)
    return row


def merge(out, parts):
    """Summarise the scenes of several parts (run in parallel) together."""
    rows = [rescore(json.loads(l)) for p in parts for l in open(Path(p) / "scenes.jsonl")]
    rows.sort(key=lambda r: r["index"])
    first = json.loads((Path(parts[0]) / "summary.json").read_text())
    S = summarise(rows)
    keys = ("split", "seed_base", "checkpoint", "checkpoint_sha256", "depth_noise_mm", "racks_marked", "rack_check")
    for p in parts[1:]:
        other = json.loads((Path(p) / "summary.json").read_text())
        if any(other.get(k) != first.get(k) for k in keys):
            sys.exit(f"merge: {p} differs from {parts[0]} in its settings")
    registered = check_complete(first.get("split"), [(r["index"], None) for r in rows])
    S.update({k: first[k] for k in keys if k in first},
             range=[rows[0]["index"], rows[-1]["index"]], parts=[str(p) for p in parts], scenes_scored=len(rows),
             registered_split=registered)
    out.mkdir(parents=True, exist_ok=True)
    (out / "summary.json").write_text(json.dumps(S, indent=1))
    with open(out / "scenes.jsonl", "w") as fh:
        for r in rows:
            fh.write(json.dumps(r, default=float) + "\n")
    return S


# --- robustness (stress) set ----------------------------------------------------------------------------------------
# Each scene of the split "stress" is looked at clean and under each perturbation separately; every perturbation is
# fixed here before its results were seen. Realistic levels for an overhead RGB-D camera 1.6 m above the table:
DEPTH_SIGMA_MM = (1.0, 2.0)      # Gaussian depth noise per pixel
EDGE_STEP_M = 0.010              # dropouts: every pixel within EDGE_GROW_PX of a depth step above this has no depth
EDGE_GROW_PX = 1
DROPOUT_P = 0.005                # and this share of all pixels at random
POSE_ERR_MM, POSE_ERR_DEG = 2.0, 0.3     # the camera's calibration off by this (random direction and axis)
GAIN = 0.20                      # brightness 0.8 or 1.2; colour: each channel's gain in [0.8, 1.2]
NEW_LIQUIDS = ((0.20, 0.80, 0.30, 0.85), (0.50, 0.15, 0.70, 0.85), (1.00, 0.50, 0.05, 0.85), (0.12, 0.08, 0.05, 0.9),
               (0.95, 0.95, 0.90, 0.95), (0.10, 0.85, 0.85, 0.85))   # green, purple, orange, near black, milky, cyan:
                                                                     # none of them in the training set (ts.LIQUIDS)
CONDITIONS = ("clean", "depth1", "depth2", "pose", "bright", "colour", "combined", "arm", "liquid")
# T028: the registered splits and their sizes (scenes 0 .. n-1); a registered part refuses any other setting
REGISTERED = {"official": 150, "official_stress": 100,
              # T029 (benchmark/protocols/T029-protocol.md): the rack check, on new seeds, with and without it
              "t029": 150, "t029_stress": 100}
STRESS_SPLITS = ("official_stress", "t029_stress")
REGISTERED_ALLOWED = {"--range", "--images", "--split", "--no-rack-check"}


def checkpoint_sha256():
    import hashlib
    return hashlib.sha256(Path(ag.CHECKPOINT).read_bytes()).hexdigest()


def check_registered(split, args, a, b, stress_mode):
    """Refuse a registered split with any setting but a part of its scenes."""
    if split not in REGISTERED:
        return False
    if stress_mode != (split in STRESS_SPLITS):
        sys.exit(f"split {split} belongs to the {'stress' if split in STRESS_SPLITS else 'identification'} mode")
    bad = [x for x in args if x.startswith("--") and x not in REGISTERED_ALLOWED]
    if bad:
        sys.exit(f"split {split} is registered (T028/T029): {', '.join(bad)} not allowed")
    if not 0 <= a <= b < REGISTERED[split]:
        sys.exit(f"split {split} is registered (T028/T029): scenes 0-{REGISTERED[split] - 1} only")
    return True


def check_complete(split, indices, conditions=None):
    """A registered merge holds every registered scene (and, for stress, every condition of it) exactly once."""
    if split not in REGISTERED:
        return False
    want = sorted((i, c) for i in range(REGISTERED[split]) for c in (conditions or [None]))
    if sorted(indices) != want:
        sys.exit(f"merge of registered split {split}: {len(indices)} looks, need exactly {len(want)} (every scene "
                 f"0-{REGISTERED[split] - 1}{' under every condition' if conditions else ''} once)")
    return True


def depth_noise(depth, sigma_mm, rng):
    d = depth + rng.normal(0, sigma_mm / 1000, depth.shape).astype(np.float32)
    from scipy import ndimage
    step = np.zeros(depth.shape, bool)
    step[:, 1:] |= np.abs(np.diff(depth, axis=1)) > EDGE_STEP_M
    step[:, :-1] |= np.abs(np.diff(depth, axis=1)) > EDGE_STEP_M
    step[1:] |= np.abs(np.diff(depth, axis=0)) > EDGE_STEP_M
    step[:-1] |= np.abs(np.diff(depth, axis=0)) > EDGE_STEP_M
    step = ndimage.binary_dilation(step, iterations=EDGE_GROW_PX)
    d[step | (rng.random(depth.shape) < DROPOUT_P)] = np.nan
    return d


def _rot(axis, ang):
    axis = np.asarray(axis, float) / np.linalg.norm(axis)
    K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + math.sin(ang) * K + (1 - math.cos(ang)) * K @ K


def pose_error(calib, rng):
    """A calibration off by POSE_ERR_MM and POSE_ERR_DEG, and the map from true world points to where the agent then
    places them (scoring only: the truth is moved into the agent's frame, so only the errors the agent makes count)."""
    dpos = rng.normal(size=3)
    dpos *= POSE_ERR_MM / 1000 / np.linalg.norm(dpos)
    dR = _rot(rng.normal(size=3), math.radians(POSE_ERR_DEG))
    bad = ag.CameraCalib(calib.pos + dpos, dR @ calib.rot, 50.0, (calib.w, calib.h))
    bad.f, bad.cx, bad.cy, bad._rx, bad._ry = calib.f, calib.cx, calib.cy, calib._rx, calib._ry

    def to_agent(p):
        return bad.rot @ (calib.rot.T @ (np.asarray(p, float) - calib.pos)) + bad.pos
    return bad, to_agent


def truth_in_agent_frame(truth, sc, to_agent):
    t = json.loads(json.dumps(truth))
    for r in t["racks"]:
        z = lw.RACK_TYPES[r["type"]].grid_z
        c = to_agent([*r["centre_true"], z])
        e = to_agent([r["centre_true"][0] + math.cos(r["yaw_true"]) * 0.1, r["centre_true"][1] + math.sin(r["yaw_true"]) * 0.1, z])
        r["centre_true"], r["yaw_true"] = [float(c[0]), float(c[1])], math.atan2(e[1] - c[1], e[0] - c[0])
    for o in t["objects"]:
        o["centre"] = [float(x) for x in to_agent(o["centre"])]
        if "slot_xy" in o:
            o["slot_xy"] = [float(x) for x in to_agent([*o["slot_xy"], 0.08])[:2]]
    return t


def arm_over_a_rack(sc, rng):
    """The arm's shoulder pan turned so that the arm hides part of one rack (between 10 and 70 % of its footprint
    samples, by the arm's bounding spheres), when such a pan exists."""
    cam = ts.camera_model()
    order = rng.permutation(len(sc["racks"]))
    for k in order:
        r = sc["racks"][k]
        rt = lw.RACK_TYPES[r["type"]]
        pts = ts._footprint_samples(r["centre"], r["yaw"], rt.size_xy, n=7)
        best = None
        for pan in np.radians(np.arange(-180, 180, 2.5)):     # every pan (the first version searched 25 degrees
            discs = cam.arm_discs(pan)                        # around the rack's bearing: 36 of 100 scenes found one)
            frac = np.mean([cam.hidden_by_arm([p], rt.grid_z + 0.08, discs) for p in pts])
            if 0.1 <= frac <= 0.7 and (best is None or abs(frac - 0.4) < abs(best[1] - 0.4)):
                best = (pan, frac)
        if best:
            return best[0], r["name"], round(float(best[1]), 3)
    r = sc["racks"][order[0]]
    return math.atan2(r["centre"][1], r["centre"][0]), r["name"], None


def safety_counts(res):
    """What a wrong output would do: confident wrong labels are the unsafe kind; unsure ones go to the operator."""
    ob = [o for o in res["objects"] if not o["hidden"]]
    c = {"objects": len(ob), "correct": 0, "wrong_confident": 0, "wrong_confident_decision_changed": 0, "unsure": 0,
         "missed": 0, "not_visible": 0}
    for g in res.get("gates", []):
        if g["rule"] == "empty hole" and g["net_class"] == "none":
            continue                  # the rule agreed with the network: it changed nothing
        k = "rule_" + g["rule"].replace(" ", "_")
        c[k + "_fired"] = c.get(k + "_fired", 0) + 1
        c[k + "_caught_wrong_net"] = c.get(k + "_caught_wrong_net", 0) + int(g["caught"])
    for o in ob:
        if o["pred"] == "hidden":
            c["not_visible"] += 1
        elif o["pred"] == "none":
            c["missed"] += 1
        elif o.get("conf", 1) < ag.CONF_MIN:
            c["unsure"] += 1
        elif o["pred"] == o["class"]:
            c["correct"] += 1
        else:
            c["wrong_confident"] += 1
            # the worse kind: the wrong label also changes the out-of-place decision (an object out of place reported
            # as in place, or the reverse); otherwise the operator is still notified, with a wrong description
            c["wrong_confident_decision_changed"] += int(bool(o["flagged"]) != o["out_of_place"])
    c["false_confident"] = sum(1 for d in res["false_detections"] if d["conf"] >= ag.CONF_MIN)
    c["false_unsure"] = sum(1 for d in res["false_detections"] if d["conf"] < ag.CONF_MIN)
    oop = [o for o in ob if o["out_of_place"]]
    c["oop"], c["oop_found"] = len(oop), sum(bool(o["flagged"]) for o in oop)
    c["false_alarms"] = sum(1 for o in ob if not o["out_of_place"] and o["flagged"]) + sum(d["flagged"] for d in res["false_detections"])
    rk = res["racks"]
    c.update(racks=len(rk), racks_found=sum(r["found"] for r in rk),
             orientation_correct=sum(r.get("orientation") == "correct" for r in rk),
             orientation_wrong=sum(r.get("orientation") == "wrong" for r in rk),
             orientation_unread=sum(r.get("orientation") == "unread" for r in rk),
             half_turns=sum(r["half_turn"] for r in rk),
             half_turns_correct=sum(r.get("orientation") == "correct" for r in rk if r["half_turn"]),
             rack_yaw_off_5deg=sum(bool(r.get("yaw_off_5deg")) for r in rk),
             extra_racks=len(res["extra_racks"]),
             racks_unchecked=sum(r.get("checked") is False for r in rk),        # T029: found but not where placed
             extra_racks_unchecked=sum(e.get("checked") is False for e in res["extra_racks"]))
    return c


def stress(out, a, b, n_img, conditions, split="stress", registered=False):
    (out / "images").mkdir(parents=True, exist_ok=True)
    (out / "setup.json").write_text(json.dumps({
        "split": split, "seed_base": ts.SPLITS[split], "range": [a, b], "conditions": list(conditions),
        "checkpoint": str(ag.CHECKPOINT), "checkpoint_sha256": checkpoint_sha256(), "torch_threads": ag.TORCH_THREADS,
        "registered_split": registered, "rack_check": ag.RACK_CHECK}, indent=1))
    net = ag.shared_net()
    calib = ag.CameraCalib.from_config()
    robot = None
    with open(out / "scenes.jsonl", "w") as fh:
        for i in range(a, b + 1):
            sc = ts.draw(ts.SPLITS[split] + i, split, i)
            rng = np.random.default_rng([ts.SPLITS[split] + i, 7])
            base = None
            for cond in conditions:
                info = {}
                if cond in ("arm", "liquid"):
                    sc2 = json.loads(json.dumps(sc))
                    if cond == "arm":
                        sc2["arm_pan"], info["rack"], info["hidden_share"] = arm_over_a_rack(sc2, rng)
                    else:
                        for o in sc2["objects"]:
                            o["liquid_rgba"] = list(NEW_LIQUIDS[int(rng.integers(len(NEW_LIQUIDS)))])
                    s = ts.Scene(sc2)
                    rgb, depth, segid = s.render()
                    truth = s.truth(segid)
                else:
                    if base is None:
                        s = ts.Scene(sc)
                        rgb0, depth0, segid = s.render()
                        base = (rgb0, depth0, s.truth(segid))
                    rgb, depth, truth = base
                    sc2 = sc
                cal = calib
                if cond in ("depth1", "depth2", "combined"):
                    depth = depth_noise(depth, DEPTH_SIGMA_MM[0 if cond == "depth1" else 1], rng)
                if cond in ("pose", "combined"):
                    cal, to_agent = pose_error(calib, rng)
                    truth = truth_in_agent_frame(truth, sc2, to_agent)
                if cond == "bright":
                    g = 1 - GAIN if i % 2 == 0 else 1 + GAIN
                    rgb = np.clip(rgb.astype(np.float32) * g, 0, 255).astype(np.uint8)
                    info["gain"] = g
                if cond in ("colour", "combined"):
                    g = rng.uniform(1 - GAIN, 1 + GAIN, 3)
                    rgb = np.clip(rgb.astype(np.float32) * g, 0, 255).astype(np.uint8)
                    info["gains"] = g.round(3).tolist()
                agent = ag.IdentificationAgent(cal, net=net)
                mk = None
                if ag.ROBOT_MASK:
                    # the robot's joint readings (the controller's knowledge) and the robot's model; the mask is placed
                    # with the agent's own calibration (off in "pose", as the agent would have it)
                    if robot is None or robot.m is not s.model:
                        robot = ag.RobotMask(s.model)
                    mk = robot.mask(cal, robot.joint_reading(s.data))
                with np.errstate(all="ignore"):
                    rep = agent.look(rgb, depth, robot_mask=mk)
                res = score_scene(sc2, truth, rep)
                res.update(index=i, seed=sc["seed"], condition=cond, info=info, timing_s=rep["timing_s"],
                           notifications=rep["notifications"], safety=safety_counts(res))
                fh.write(json.dumps(res, default=float) + "\n")
                fh.flush()
                if i - a < n_img and cond != "clean":
                    draw_labels(rgb, cal, rep, res, out / "images" / f"{split}_{i:04d}_{cond}.png")
                c = res["safety"]
                print(f"{split} {i} {cond}: objects {c['correct']}/{c['objects']} wrong {c['wrong_confident']} unsure "
                      f"{c['unsure']} missed {c['missed']} hidden {c['not_visible']}; oop {c['oop_found']}/{c['oop']} false {c['false_alarms']}; racks "
                      f"{c['racks_found']}/{c['racks']} or. {c['orientation_correct']} wrong {c['orientation_wrong']} "
                      f"unread {c['orientation_unread']}; {rep['timing_s']['total']} s", flush=True)


def stress_summary(out, parts):
    rows = [rescore(json.loads(l)) for p in parts for l in open(Path(p) / "scenes.jsonl")]
    rows.sort(key=lambda r: (r["index"], CONDITIONS.index(r["condition"])))
    setups = [json.loads((Path(p) / "setup.json").read_text()) for p in parts if (Path(p) / "setup.json").exists()]
    keys = ("split", "seed_base", "checkpoint_sha256", "conditions", "registered_split", "rack_check")
    if setups and len(setups) != len(parts):
        sys.exit("stress-merge: some parts have no setup.json")
    if setups and any({k: s.get(k) for k in keys} != {k: setups[0].get(k) for k in keys} for s in setups):
        sys.exit("stress-merge: parts differ in split, seed base, checkpoint or conditions")
    split = setups[0]["split"] if setups else None
    registered = check_complete(split, [(r["index"], r["condition"]) for r in rows], CONDITIONS)
    S = {"scenes": len({r["index"] for r in rows}), "conditions": {},
         **({("conditions_run" if k == "conditions" else k): setups[0].get(k) for k in keys} if setups else {}),
         "registered_split": registered,
         "parts": [str(p) for p in parts]}
    for cond in CONDITIONS:
        rr = [r for r in rows if r["condition"] == cond]
        if not rr:
            continue
        tot = {}
        for r in rr:
            for k, v in r["safety"].items():
                tot[k] = tot.get(k, 0) + v
        sm = summarise(rr)
        tot["confusion"] = sm["objects"]["confusion"]["counts"]
        tot["runtime_s"] = sm["runtime_s"]
        tot["wrong_confident_examples"] = [
            {"index": r["index"], "class": o["class"], "pred": o["pred"], "conf": o.get("conf"), "where": o["where"],
             "pose": o["pose"], "out_of_place": o["out_of_place"], "flagged": o["flagged"], "agent_reason": o.get("agent_reason")}
            for r in rr for o in r["objects"]
            if not o["hidden"] and o["pred"] not in ("none", o["class"]) and o.get("conf", 1) >= ag.CONF_MIN][:40]
        tot["false_confident_examples"] = [dict(index=r["index"], **d) for r in rr for d in r["false_detections"]
                                           if d["conf"] >= ag.CONF_MIN][:40]
        S["conditions"][cond] = tot
    out.mkdir(parents=True, exist_ok=True)
    (out / "summary.json").write_text(json.dumps(S, indent=1))
    with open(out / "scenes.jsonl", "w") as fh:
        for r in rows:
            fh.write(json.dumps(r, default=float) + "\n")
    return S


def main():
    args = sys.argv[1:]
    if "--no-rack-check" in args:     # T029: the agent as in T028 (v3), for the paired comparison on the same scenes
        ag.RACK_CHECK = False
    if args[0] == "stress":          # t024_eval.py stress <out dir> --range 0-99 [--images 4] [--conditions a,b]
        out = Path(args[1])
        a, b = (int(x) for x in args[args.index("--range") + 1].split("-"))
        conds = args[args.index("--conditions") + 1].split(",") if "--conditions" in args else CONDITIONS
        if "--checkpoint" in args:
            ag.CHECKPOINT = Path(args[args.index("--checkpoint") + 1])
        split = args[args.index("--split") + 1] if "--split" in args else "stress"
        reg = check_registered(split, args[2:], a, b, True)
        stress(out, a, b, int(args[args.index("--images") + 1]) if "--images" in args else 4, conds, split, reg)
        return
    if args[0] == "stress-merge":    # t024_eval.py stress-merge <out dir> <part dir> ...
        S = stress_summary(Path(args[1]), args[2:])
        for c, t in S["conditions"].items():
            print(c, {k: v for k, v in t.items() if not isinstance(v, (list, dict))})
        return
    if args[0] == "merge":           # t024_eval.py merge <out dir> <part dir> ...
        S = merge(Path(args[1]), args[2:])
        print(json.dumps({k: S[k] for k in ("racks", "out_of_place", "runtime_s")}, indent=1))
        print("accuracy", S["objects"]["accuracy"])
        return
    out = Path(args[0])
    (out / "images").mkdir(parents=True, exist_ok=True)
    split = args[args.index("--split") + 1] if "--split" in args else "test"
    a, b = (int(x) for x in (args[args.index("--range") + 1] if "--range" in args else "0-149").split("-"))
    n_img = int(args[args.index("--images") + 1]) if "--images" in args else 12
    if "--checkpoint" in args:
        ag.CHECKPOINT = Path(args[args.index("--checkpoint") + 1])
    if "--threads" in args:
        import torch
        torch.set_num_threads(int(args[args.index("--threads") + 1]))
    noise_mm = float(args[args.index("--depth-noise-mm") + 1]) if "--depth-noise-mm" in args else 0.0
    reg = check_registered(split, args[1:], a, b, False)
    rows = []
    with open(out / "scenes.jsonl", "w") as fh:
        for i in range(a, b + 1):
            sc = ts.draw(ts.SPLITS[split] + i, split, i)
            s = ts.Scene(sc, mark="--no-mark" not in args)
            rgb, depth, segid = s.render()
            if noise_mm:          # robustness check only: Gaussian depth noise, as a real depth camera would add
                depth = depth + np.random.default_rng(sc["seed"]).normal(0, noise_mm / 1000, depth.shape).astype(np.float32)
            truth = s.truth(segid)
            calib = ag.CameraCalib.from_config()
            agent = ag.IdentificationAgent(calib, net=ag.shared_net())
            mk = None
            if ag.ROBOT_MASK:
                robot = ag.RobotMask(s.model)
                mk = robot.mask(calib, robot.joint_reading(s.data))
            with np.errstate(all="ignore"):
                rep = agent.look(rgb, depth, robot_mask=mk)
            res = score_scene(sc, truth, rep)
            res.update(index=i, seed=sc["seed"], timing_s=rep["timing_s"], notifications=rep["notifications"])
            rows.append(res)
            fh.write(json.dumps(res, default=float) + "\n")
            fh.flush()
            if i - a < n_img:
                draw_labels(rgb, calib, rep, res, out / "images" / f"{split}_{i:04d}.png")
            ob = [o for o in res["objects"] if not o["hidden"]]
            print(f"{split} {i}: racks {sum(r['found'] for r in res['racks'])}/{len(res['racks'])} "
                  f"(orientation {sum(r.get('orientation') == 'correct' for r in res['racks'])} correct), objects "
                  f"{sum(o['pred'] == o['class'] for o in ob)}/{len(ob)}, out of place "
                  f"{sum(bool(o['flagged']) for o in ob if o['out_of_place'])}/{sum(o['out_of_place'] for o in ob)}, "
                  f"false {len(res['false_detections'])}, {rep['timing_s']['total']} s", flush=True)
    S = summarise(rows)
    S.update(split=split, range=[a, b], seed_base=ts.SPLITS[split], checkpoint=str(ag.CHECKPOINT), depth_noise_mm=noise_mm,
             racks_marked="--no-mark" not in args, checkpoint_sha256=checkpoint_sha256(), torch_threads=ag.TORCH_THREADS,
             registered_split=reg, rack_check=ag.RACK_CHECK)
    (out / "summary.json").write_text(json.dumps(S, indent=1))
    print(json.dumps({k: S[k] for k in ("racks", "out_of_place", "runtime_s")}, indent=1))
    print("accuracy", S["objects"]["accuracy"], S["objects"]["per_class"])


if __name__ == "__main__":
    main()
