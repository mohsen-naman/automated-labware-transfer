"""T037 step 2: development evaluation of the AI agent v5 against v4 on the same held-out scenes. Development checks only:
never evidence (official runs come from a registered protocol).

Usage:
  .venv/bin/python tools/t037_eval.py d455 <out dir> --range A-B [--checkpoint path] [--input k1|n10] [--full rack15]
      [--agents v4,v5] [--threads 1] [--seed-base N]
      T037 scenes of the split "test" (37 400 000; never used for the dataset), one D455 frame per camera (noise
      "d455", the scene's seed). v4: the frozen agent (supervisor/agent_id.py with its model) on the overhead D455 with
      its robot mask, as it would run on the new camera. v5: IdentificationAgentV5 on both cameras.
      --input n10: instead of one frame, the table map's input (T033 step 3): per camera the nearest reading of 10
      frames, the newest colour (both agents get it; v5 then drops flying pixels and smooths, as the map does).
      --full rack15: every position of every 15 mL rack filled (t037_scene.draw's full; scenes without one are
      skipped): T033 step 3's full 15 mL rack, whose check never passed with v4 under the noise.
      --seed-base N (both modes): scene i is drawn from seed N + i instead of the split's base (T029C_BASE for t029),
      for an official run on seeds chosen at registration (the scene's draw is otherwise the test split's).
  .venv/bin/python tools/t037_eval.py t029 <out dir> --range A-B [--conditions clean,arm,...] [--checkpoint path]
      The T029 stress conditions (tools/t024_eval.py CONDITIONS, each at its T028 level) on T024-world scenes (one
      overhead camera rack_rgbd, the T024 racks and objects), drawn from the T037 seed base T029C_BASE (inside the test
      block, beyond every T037 scene index; not T029's registered seeds). v4 as in T029; v5 with the T024 world's holder
      table (lw.RACK_TYPES: v4's five racks, their L marks) on that one camera. Comparable in method with v4's published
      T029 stress numbers, not in seeds.
  .venv/bin/python tools/t037_eval.py merge <out dir> <part dir> ...

Scoring (t024_eval.score_scene and safety_counts, unchanged; truth only here):
  an object is "visible" to an agent unless it is hidden in every camera that agent uses (v4: the overhead camera;
  v5: both); racks found (same type, centre within 20 mm), orientation correct, wrong or not read; each visible object
  against the agent's proposal at its place; out of place found or missed; false alarms.
  Per object also: under the arm (the arm hides more than ARM_SHARE of it in the overhead camera, or of its holder).
Look time: wall and process CPU seconds of the agent's look (torch with --threads threads, default 1: the shared
machine; v5's own default is TORCH_THREADS). Run with OMP_NUM_THREADS, OPENBLAS_NUM_THREADS, VECLIB_MAXIMUM_THREADS
and MKL_NUM_THREADS at 1 (the Coordinator's limit on the shared machine).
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
import cell  # noqa: E402
import labware as lw  # noqa: E402
import t024_eval as te  # noqa: E402
import t024_scene as ts  # noqa: E402
import t037_dataset as tds  # noqa: E402
import t037_scene as t5  # noqa: E402

CAM_O, CAM_C = t5.CAMERAS
ARM_SHARE = 0.05
T029C_BASE = t5.SPLITS["test"] + 50_000
CLASSES = te.TRUTH_CLASSES


def sha256(p):
    import hashlib
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def for_agent(truth, cams):
    """The truth as one agent is scored: an object is hidden when it is hidden in every camera the agent uses."""
    t = json.loads(json.dumps(truth))
    for o in t["objects"]:
        h = o["hidden"]
        o["hidden"] = all(h[c] for c in cams) if isinstance(h, dict) else bool(h)
    for r in t["racks"]:
        r.setdefault("turned", False)
    return t


def timed(fn):
    w0, c0 = time.perf_counter(), time.process_time()
    with np.errstate(all="ignore"):
        rep = fn()
    return rep, round(time.perf_counter() - w0, 3), round(time.process_time() - c0, 3)


def for_scoring(rep):
    """t024_eval's scoring compares a class with the truth's: v5's "lying object" (step 3: the shape, no size) is
    scored as an unsure object of the network's class (confidence 0: flagged for the operator, never a confident wrong
    class). The report itself is unchanged; the judge's reason (LYING_REASON) marks it in the rows."""
    objs = [({**o, "class": o.get("net_class", "other"), "conf": 0.0} if o.get("class") == ag5.LYING_CLASS else o)
            for o in rep["objects"]]
    return {**rep, "objects": objs}


def object_rows(res, truth):
    """Per visible object: class, prediction, confidence, out of place, flagged, under the arm."""
    by_name = {o["name"]: o for o in truth["objects"]}
    racks = {r["name"]: r for r in truth["racks"]}
    out = []
    for o in res["objects"]:
        if o["hidden"]:
            continue
        t = by_name[o["name"]]
        arm = (t["arm_hidden"][CAM_O] or 0.0) if isinstance(t.get("arm_hidden"), dict) else 0.0
        holder_arm = 0.0
        if t.get("rack") in racks and isinstance(racks[t["rack"]].get("arm_hidden"), dict):
            holder_arm = racks[t["rack"]]["arm_hidden"][CAM_O] or 0.0
        out.append({"class": o["class"], "pred": o["pred"], "conf": o.get("conf"), "where": o["where"],
                    "pose": t["pose"], "fill": t.get("fill"), "rack": t.get("rack"),
                    "oop": o["out_of_place"], "flagged": bool(o["flagged"]), "used": t.get("used", True),
                    "reason": o.get("reason"), "agent_reason": o.get("agent_reason"),
                    "lying_object": o.get("agent_reason") == ag5.LYING_REASON,
                    "arm": arm > ARM_SHARE or holder_arm > ARM_SHARE, "arm_share": round(max(arm, holder_arm), 3),
                    "hidden_o": bool(t["hidden"][CAM_O]) if isinstance(t["hidden"], dict) else bool(t["hidden"])})
    return out


def rack_fill(rk, truth):
    """Each holder row (t024_eval.score_scene's order: the truth's) with its positions, the objects standing in them
    (fill) and its empty positions."""
    for r, t in zip(rk, truth["racks"]):
        rt = t5.HOLDERS[t["type"]]
        n = len(cell.holder_slots(rt))
        f = sum(1 for o in truth["objects"] if o["where"] == "rack" and o.get("rack") == t["name"])
        ah = t.get("arm_hidden")
        r.update(name=t["name"], positions=n, fill=f, empty=n - f,
                 arm_share=round(max(v or 0.0 for v in ah.values()), 3) if isinstance(ah, dict) else None)
    return rk


def run_d455(out, a, b, ckpt, vinput="k1", full=(), agents=("v4", "v5"), seed_base=None):
    split = "test"
    base = t5.SPLITS[split] if seed_base is None else seed_base
    cal = t5.calibs()
    import camera_stream as cs
    sp = cs.d455_overhead_spec()
    cal4 = ag4.CameraCalib.from_mount(sp.pos, sp.target, sp.fovy_deg, sp.size, sp.roll_deg)
    net4 = ag4.shared_net()
    v5 = ag5.IdentificationAgentV5(checkpoint=ckpt)
    import torch
    torch.set_num_threads(ag5.TORCH_THREADS)          # set from --threads in main()
    (out / "setup.json").write_text(json.dumps({
        "mode": "d455", "split": split, "seed_base": base, "range": [a, b],
        "frames_per_camera": tds.VIEW_K[vinput],
        "v4_checkpoint": str(ag4.CHECKPOINT), "v4_sha256": sha256(ag4.CHECKPOINT), "v5_checkpoint": str(ckpt),
        "v5_sha256": sha256(ckpt), "torch_threads": ag5.TORCH_THREADS, "input": vinput, "full": sorted(full)},
        indent=1))
    with open(out / "scenes.jsonl", "w") as fh:
        for i in range(a, b + 1):
            seed = base + i
            sc = t5.draw(seed, split, i, full=full)
            if full and not any(r["type"] in full for r in sc["racks"]):
                continue
            s = t5.Scene(sc)
            fr = s.frames(tds.VIEW_K[vinput], seed=seed)
            truth = s.truth(s.ideal())
            robot = ag5.RobotMask(s.model)
            q = robot.joint_reading(s.data)
            views = []
            for n in t5.CAMERAS:
                depth, rgb, ns = tds.view_input(fr[n], vinput)
                views.append({"name": n, "calib": cal[n], "depth": depth, "rgb": rgb, "mask": robot.mask(cal[n], q),
                              **({"noise_scale": ns} if vinput != "k1" else {})})
            row = {"index": i, "seed": seed, "arm_mode": sc["arm"]["mode"], "agents": {}}
            for name in agents:
                if name == "v4":
                    mk4 = ag4.RobotMask(s.model).mask(cal4, q)
                    rep, wall, cpu = timed(lambda: ag4.IdentificationAgent(cal4, net=net4).look(
                        views[0]["rgb"], views[0]["depth"], robot_mask=mk4))
                    tr = for_agent(truth, [CAM_O])
                else:
                    rep, wall, cpu = timed(lambda: v5.look(views))
                    tr = for_agent(truth, list(t5.CAMERAS))
                res = te.score_scene(sc, tr, for_scoring(rep))
                row["agents"][name] = {"safety": te.safety_counts(res), "objects": object_rows(res, truth),
                                       "racks": rack_fill(res["racks"], truth), "extra_racks": res["extra_racks"],
                                       "false_detections": res["false_detections"], "wall_s": wall, "cpu_s": cpu,
                                       "timing_s": rep["timing_s"], "proposals": rep.get("proposal_counts")}
            fh.write(json.dumps(row, default=float) + "\n")
            fh.flush()
            line = []
            for name, r in row["agents"].items():
                c = r["safety"]
                line.append(f"{name}: obj {c['correct']}/{c['objects']} wrong {c['wrong_confident']} unsure {c['unsure']} "
                            f"missed {c['missed']} hid {c['not_visible']}; oop {c['oop_found']}/{c['oop']} fa "
                            f"{c['false_alarms']}; racks {c['racks_found']}/{c['racks']} or {c['orientation_correct']} "
                            f"w{c['orientation_wrong']}; {r['wall_s']} s")
            print(f"test {i} ({sc['arm']['mode']}): " + " | ".join(line), flush=True)


def t029_arm_flags(sc, truth):
    """D85: the arm condition's items under the arm, by name (truth geometry, scoring only): an object the arm hides
    from the camera (its centre at its height, the arm's bounding spheres), or one in a holder the arm hides more than
    ARM_SHARE of (its footprint samples at the grid's height plus 8 cm, as te.arm_over_a_rack)."""
    cam = ts.camera_model()
    discs = cam.arm_discs(sc["arm_pan"])
    rack_arm = {}
    for r in sc["racks"]:
        rt = lw.RACK_TYPES[r["type"]]
        pts = ts._footprint_samples(r["centre"], r["yaw"], rt.size_xy, n=7)
        rack_arm[r["name"]] = float(np.mean([cam.hidden_by_arm([q], rt.grid_z + 0.08, discs) for q in pts])) > ARM_SHARE
    return {o["name"]: bool(cam.hidden_by_arm([o["centre"][:2]], o["centre"][2], discs)) or rack_arm.get(o.get("rack"), False)
            for o in truth["objects"]}


def run_t029(out, a, b, ckpt, conditions, agents=("v4", "v5"), seed_base=None):
    sbase = T029C_BASE if seed_base is None else seed_base
    calib = ag4.CameraCalib.from_config()
    net4 = ag4.shared_net()
    v5 = ag5.IdentificationAgentV5(checkpoint=ckpt, types=lw.RACK_TYPES, expects=lw.RACK_EXPECTS)
    import torch
    torch.set_num_threads(ag5.TORCH_THREADS)          # set from --threads in main()
    (out / "setup.json").write_text(json.dumps({
        "mode": "t029", "seed_base": sbase, "range": [a, b], "conditions": list(conditions),
        "v4_checkpoint": str(ag4.CHECKPOINT), "v4_sha256": sha256(ag4.CHECKPOINT), "v5_checkpoint": str(ckpt),
        "v5_sha256": sha256(ckpt), "torch_threads": ag5.TORCH_THREADS}, indent=1))
    robot = None
    with open(out / "scenes.jsonl", "w") as fh:
        for i in range(a, b + 1):
            seed = sbase + i
            sc = ts.draw(seed, "t037_t029c", i)
            rng = np.random.default_rng([seed, 7])
            base = None
            for cond in conditions:
                info, arm_of = {}, {}
                if cond in ("arm", "liquid"):
                    sc2 = json.loads(json.dumps(sc))
                    if cond == "arm":
                        sc2["arm_pan"], info["rack"], info["hidden_share"] = te.arm_over_a_rack(sc2, rng)
                    else:
                        for o in sc2["objects"]:
                            o["liquid_rgba"] = list(te.NEW_LIQUIDS[int(rng.integers(len(te.NEW_LIQUIDS)))])
                    s = ts.Scene(sc2)
                    rgb, depth, segid = s.render()
                    truth = s.truth(segid)
                    if cond == "arm":
                        arm_of = t029_arm_flags(sc2, truth)
                else:
                    if base is None:
                        s = ts.Scene(sc)
                        rgb0, depth0, segid = s.render()
                        base = (rgb0, depth0, s.truth(segid), s)
                    rgb, depth, truth, s = base
                    sc2 = sc
                cal = calib
                if cond in ("depth1", "depth2", "combined"):
                    depth = te.depth_noise(depth, te.DEPTH_SIGMA_MM[0 if cond == "depth1" else 1], rng)
                if cond in ("pose", "combined"):
                    cal, to_agent = te.pose_error(calib, rng)
                    truth = te.truth_in_agent_frame(truth, sc2, to_agent)
                if cond == "bright":
                    g = 1 - te.GAIN if i % 2 == 0 else 1 + te.GAIN
                    rgb = np.clip(rgb.astype(np.float32) * g, 0, 255).astype(np.uint8)
                if cond in ("colour", "combined"):
                    g = rng.uniform(1 - te.GAIN, 1 + te.GAIN, 3)
                    rgb = np.clip(rgb.astype(np.float32) * g, 0, 255).astype(np.uint8)
                if robot is None or robot.m is not s.model:
                    robot = ag4.RobotMask(s.model)
                mk = robot.mask(cal, robot.joint_reading(s.data))
                cal5 = ag5.CameraCalib(cal.pos, cal.rot, 50.0, (cal.w, cal.h))
                cal5.f, cal5.cx, cal5.cy, cal5._rx, cal5._ry = cal.f, cal.cx, cal.cy, cal._rx, cal._ry
                row = {"index": i, "seed": seed, "condition": cond, "info": info, "agents": {}}
                for name in agents:
                    if name == "v4":
                        rep, wall, cpu = timed(lambda: ag4.IdentificationAgent(cal, net=net4).look(rgb, depth,
                                                                                                   robot_mask=mk))
                    else:
                        rep, wall, cpu = timed(lambda: v5.look([{"name": "rack_rgbd", "calib": cal5, "depth": depth,
                                                                 "rgb": rgb, "mask": mk, "v4_calib": cal}]))
                    res = te.score_scene(sc2, truth, for_scoring(rep))
                    row["agents"][name] = {"safety": te.safety_counts(res), "wall_s": wall, "cpu_s": cpu,
                                           "objects": [{"class": o["class"], "pred": o["pred"], "conf": o.get("conf"),
                                                        "where": o["where"], "oop": o["out_of_place"],
                                                        "flagged": bool(o["flagged"]),
                                                        "arm": bool(arm_of.get(o["name"], False))}
                                                       for o in res["objects"] if not o["hidden"]],
                                           "racks": [{k: x.get(k) for k in ("type", "found", "checked", "centre_err_mm",
                                                                            "orientation", "half_turn")}
                                                     for x in res["racks"]],
                                           "extra_racks": res["extra_racks"]}
                fh.write(json.dumps(row, default=float) + "\n")
                fh.flush()
                print(f"t029c {i} {cond}: " + " | ".join(
                    f"{n} obj {c['correct']}/{c['objects']} wrong {c['wrong_confident']} oop {c['oop_found']}/{c['oop']} "
                    f"fa {c['false_alarms']}" for n, c in ((n, row["agents"][n]["safety"]) for n in agents)), flush=True)


# --- summaries -------------------------------------------------------------------------------------------------------
def _rate(n, d):
    return round(n / d, 5) if d else None


def summarise_agent(rows, name, cond=None):
    R = [r["agents"][name] for r in rows if cond is None or r.get("condition") == cond]
    tot = {}
    for r in R:
        for k, v in r["safety"].items():
            tot[k] = tot.get(k, 0) + v
    S = {"looks": len(R), "totals": tot}
    obs = [o for r in R for o in r["objects"]]
    per = {}
    for c in CLASSES:
        oc = [o for o in obs if o["class"] == c]
        conf_ok = [o for o in oc if o["pred"] not in ("none", "hidden") and (o["conf"] or 0) >= ag5.CONF_MIN]
        per[c] = {"objects": len(oc), "correct": sum(o["pred"] == c and (o["conf"] or 0) >= ag5.CONF_MIN for o in oc),
                  "wrong": sum(o["pred"] != c for o in conf_ok),
                  "unknown": sum(o["pred"] not in ("none", "hidden") and (o["conf"] or 0) < ag5.CONF_MIN for o in oc),
                  "missed": sum(o["pred"] == "none" for o in oc), "not_visible": sum(o["pred"] == "hidden" for o in oc)}
    S["per_class"] = per
    vis = len(obs)
    S["objects"] = {"visible": vis, "correct": sum(per[c]["correct"] for c in CLASSES),
                    "correct_rate": _rate(sum(per[c]["correct"] for c in CLASSES), vis)}
    oop = [o for o in obs if o["oop"]]
    S["out_of_place"] = {"cases": len(oop), "flagged": sum(o["flagged"] for o in oop),
                         "rate": _rate(sum(o["flagged"] for o in oop), len(oop)),
                         "false_alarms": tot.get("false_alarms", 0),
                         "false_alarms_per_look": _rate(tot.get("false_alarms", 0), len(R))}
    if obs and "arm" in obs[0]:
        for grp, sel in (("arm", lambda o: o["arm"]), ("clear", lambda o: not o["arm"])):
            g = [o for o in obs if sel(o)]
            go = [o for o in g if o["oop"]]
            S[f"objects_{grp}"] = {"visible": len(g), "correct": sum(o["pred"] == o["class"] and (o["conf"] or 0) >= ag5.CONF_MIN for o in g),
                                   "oop": len(go), "oop_flagged": sum(o["flagged"] for o in go),
                                   "oop_rate": _rate(sum(o["flagged"] for o in go), len(go))}
    if obs and "reason" in obs[0]:              # the D455 rows (the T029 rows have no reasons)
        kinds = {}
        for o in oop:
            k = o["reason"] or "?"
            k = ("unused position" if "unused" in k else "on the table" if "table" in k else
                 "fell out" if "fell" in k else "wrong holder")
            kinds.setdefault(k, [0, 0])
            kinds[k][0] += 1
            kinds[k][1] += o["flagged"]
        S["out_of_place"]["by_kind"] = {k: {"cases": v[0], "flagged": v[1]} for k, v in kinds.items()}
        hid_o = [o for o in obs if o["hidden_o"]]
        S["seen_only_by_corner"] = {"objects": len(hid_o), "correct": sum(o["pred"] == o["class"] and (o["conf"] or 0) >= ag5.CONF_MIN for o in hid_o),
                                    "oop": sum(o["oop"] for o in hid_o), "oop_flagged": sum(o["oop"] and o["flagged"] for o in hid_o)}
    if R and "racks" in R[0]:
        rk = [x for r in R for x in r["racks"]]
        by = {}
        for x in rk:
            b = by.setdefault(x["type"], {"total": 0, "found": 0, "checked": 0, "correct": 0, "wrong": 0, "unread": 0,
                                          "half_turns": 0, "half_turns_correct": 0})
            b["total"] += 1
            b["found"] += bool(x["found"])
            b["checked"] += bool(x.get("found") and x.get("checked", True))
            b["correct"] += x.get("orientation") == "correct"
            b["wrong"] += x.get("orientation") == "wrong"
            b["unread"] += x.get("orientation") == "unread"
            b["half_turns"] += bool(x["half_turn"])
            b["half_turns_correct"] += bool(x["half_turn"] and x.get("orientation") == "correct")
        S["holders"] = by
        S["extra_holders"] = sum(len(r["extra_racks"]) for r in R)
        # step 3 (D84 target 3): holders the agent confirmed (checked) at a pose more than 10 mm from the truth, or
        # where no holder of that type is (within 20 mm: t024_eval's extra holders), and marks read wrong
        S["confirmed_poses"] = {
            "checked": sum(1 for x in rk if x.get("found") and x.get("checked", True)),
            "off_5_to_10_mm": sum(1 for x in rk if x.get("found") and x.get("checked", True)
                                  and 5 < (x.get("centre_err_mm") or 0) <= 10),
            "off_over_10_mm": sum(1 for x in rk if x.get("found") and x.get("checked", True)
                                  and (x.get("centre_err_mm") or 0) > 10),
            "extra_checked": sum(1 for r in R for e in r["extra_racks"] if e.get("checked", True)),
            "marks_wrong": sum(1 for x in rk if x.get("orientation") == "wrong")}
        if "false_detections" in R[0]:          # d455 rows (the T029 rows keep only the holders)
            S["false_detections"] = {"total": sum(len(r["false_detections"]) for r in R),
                                     "confident": sum(1 for r in R for d in r["false_detections"]
                                                      if d["conf"] >= ag5.CONF_MIN)}
        if rk and "empty" in rk[0]:
            S.update(t033_rows(R, obs, rk))
    w = [r["wall_s"] for r in R]
    c = [r["cpu_s"] for r in R]
    S["look_s"] = {"wall_median": round(float(np.median(w)), 3), "wall_p95": round(float(np.percentile(w, 95)), 3),
                   "wall_max": round(float(np.max(w)), 3), "cpu_median": round(float(np.median(c)), 3),
                   "cpu_p95": round(float(np.percentile(c, 95)), 3), "cpu_max": round(float(np.max(c)), 3)}
    return S


def t033_rows(R, obs, rk):
    """T033 step 3's rows (the Coordinator's input to step 2): empty positions read as an object, table ghosts per look,
    lying tubes on the table, and 15 mL racks by how full they are."""
    S = {}
    fd = [d for r in R for d in r["false_detections"] if d["conf"] >= ag5.CONF_MIN or d.get("reason") == ag5.LYING_REASON]
    empty = sum(x["empty"] for x in rk if x["found"])
    slot_fd = [d for d in fd if d["kind"] == "slot"]
    S["empty_slots"] = {"empty_in_found_holders": empty, "read_as_object": len(slot_fd),
                        "rate": _rate(len(slot_fd), empty),
                        "by_class": {c: sum(d["class"] == c for d in slot_fd) for c in sorted({d["class"] for d in slot_fd})},
                        "by_holder": {t: sum(d.get("rack_type") == t for d in slot_fd)
                                      for t in sorted({str(d.get("rack_type")) for d in slot_fd})}}
    free_fd = [d for d in fd if d["kind"] != "slot"]
    S["ghosts"] = {"looks": len(R), "total": len(free_fd), "per_look": _rate(len(free_fd), len(R)),
                   "by_class": {c: sum(d["class"] == c for d in free_fd) for c in sorted({d["class"] for d in free_fd})}}
    ly = [o for o in obs if o["where"] == "table" and o.get("pose") == "lying" and o["class"] in ("tube15", "tube50")]
    S["lying_tubes_on_table"] = {}
    for grp, sel in (("empty", lambda o: not o.get("fill")), ("with_liquid", lambda o: bool(o.get("fill")))):
        g = [o for o in ly if sel(o)]
        S["lying_tubes_on_table"][grp] = {
            "visible": len(g), "proposed": sum(o["pred"] not in ("none", "hidden") for o in g),
            "correct": sum(o["pred"] == o["class"] and (o["conf"] or 0) >= ag5.CONF_MIN for o in g),
            "flagged": sum(o["flagged"] for o in g),
            "lying_object": sum(bool(o.get("lying_object")) for o in g)}
    tab = [o for o in obs if o["where"] == "table" and o["pred"] not in ("none", "hidden")]
    S["lying_object_class"] = {                      # step 3: v5 reports "lying object" when the shape says lying
        "lying_on_table_proposed": sum(o.get("pose") == "lying" for o in tab),
        "reported_lying_object": sum(o.get("pose") == "lying" and bool(o.get("lying_object")) for o in tab),
        "standing_reported_lying_object": sum(o.get("pose") != "lying" and bool(o.get("lying_object")) for o in tab),
        "lying_right_class": sum(o.get("pose") == "lying" and o["pred"] == o["class"] and (o["conf"] or 0) >= ag5.CONF_MIN
                                 for o in tab)}
    full_by = {}
    for x in rk:
        if x["type"] != "rack15":
            continue
        share = x["fill"] / max(x["positions"], 1)
        grp = "full" if x["fill"] >= x["positions"] else "at_least_85pc" if share >= 0.85 else "less"
        b = full_by.setdefault(grp, {"total": 0, "found": 0, "checked": 0, "read_correct": 0, "ratios": []})
        b["total"] += 1
        b["found"] += bool(x["found"])
        b["checked"] += bool(x["found"] and x.get("checked", True))
        b["read_correct"] += x.get("orientation") == "correct"
        if x["found"] and x.get("check"):
            b["ratios"].append(x["check"].get("ratio2", x["check"].get("ratio")))
    for b in full_by.values():
        r_ = sorted(v for v in b.pop("ratios") if v is not None)
        b["check_ratio_min"] = r_[0] if r_ else None
        b["check_ratio_median"] = round(float(np.median(r_)), 4) if r_ else None
    S["rack15_by_fill"] = full_by
    return S


def merge(out, parts):
    rows = [json.loads(l) for p in parts for l in open(Path(p) / "scenes.jsonl") if l.startswith("{")]
    setups = [json.loads((Path(p) / "setup.json").read_text()) for p in parts]
    keys = ("mode", "v4_sha256", "v5_sha256", "seed_base", "input", "full")
    if any({k: s.get(k) for k in keys} != {k: setups[0].get(k) for k in keys} for s in setups):
        sys.exit("merge: parts differ in mode, seed base or checkpoints")
    mode = setups[0]["mode"]
    names = [n for n in ("v4", "v5") if all(n in r["agents"] for r in rows)]
    S = {"setup": {k: setups[0].get(k) for k in keys + ("v5_checkpoint", "torch_threads")},
         "parts": [str(p) for p in parts]}
    if mode == "d455":
        rows.sort(key=lambda r: r["index"])
        S["scenes"] = len(rows)
        S["arm_modes"] = {m: sum(r["arm_mode"] == m for r in rows) for m in ("home", "over", "reach")}
        for name in names:
            S[name] = summarise_agent(rows, name)
            arm_rows = [r for r in rows if r["arm_mode"] != "home"]
            if arm_rows:
                S[name + "_arm_scenes"] = summarise_agent(arm_rows, name)
    else:
        rows.sort(key=lambda r: (r["index"], te.CONDITIONS.index(r["condition"])))
        S["scenes"] = len({r["index"] for r in rows})
        for cond in te.CONDITIONS:
            if any(r["condition"] == cond for r in rows):
                S[cond] = {name: summarise_agent(rows, name, cond) for name in names}
    out.mkdir(parents=True, exist_ok=True)
    (out / "summary.json").write_text(json.dumps(S, indent=1))
    with open(out / "scenes.jsonl", "w") as fh:
        for r in rows:
            fh.write(json.dumps(r, default=float) + "\n")
    return S


def main():
    args = sys.argv[1:]
    mode, out = args[0], Path(args[1])
    if mode == "merge":
        merge(out, [Path(p) for p in args[2:]])
        return
    out.mkdir(parents=True, exist_ok=True)
    a, b = (int(x) for x in args[args.index("--range") + 1].split("-"))
    ckpt = Path(args[args.index("--checkpoint") + 1]) if "--checkpoint" in args else ag5.CHECKPOINT
    ag5.TORCH_THREADS = int(args[args.index("--threads") + 1]) if "--threads" in args else 1
    agents = tuple(args[args.index("--agents") + 1].split(",")) if "--agents" in args else ("v4", "v5")
    base = int(args[args.index("--seed-base") + 1]) if "--seed-base" in args else None
    import torch
    torch.set_num_threads(ag5.TORCH_THREADS)
    if mode == "d455":
        vinput = args[args.index("--input") + 1] if "--input" in args else "k1"
        full = tuple(args[args.index("--full") + 1].split(",")) if "--full" in args else ()
        run_d455(out, a, b, ckpt, vinput, full, agents, base)
    elif mode == "t029":
        conds = args[args.index("--conditions") + 1].split(",") if "--conditions" in args else te.CONDITIONS
        run_t029(out, a, b, ckpt, conds, agents, base)
    else:
        sys.exit(f"unknown mode {mode}")


if __name__ == "__main__":
    main()
