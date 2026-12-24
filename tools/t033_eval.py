"""T033 step 2 (development, not evidence): scores the table map's records from tools/t033_scenarios.py.

Usage:  .venv/bin/python tools/t033_eval.py <dir with the <kind>_<index>.json records> [--json out.json]

Per scenario kind, and over all jobs:
  detection delay   from the first frame on which an object put (or the place of an object taken, or a moved or
                    shifted rack) is visible, by the truth's segmentation render, to the map's event for it
                    (out_of_place or unidentified for an object out of place, object_new for one in place,
                    object_gone for one taken, rack_moved / rack_shifted for a rack). Target: within 1 s.
                    A tube lying across a rack top (kind "lying"): out_of_place or unidentified at the table or at a
                    slot within half its length + 2 cm; its further alerts and changes there are the same item.
  misses            a due event that never came, without a hidden_too_long for its area (its slot, the table tile
                    under it, or a pending object within 6 cm) after the action. Target: none.
  false alerts      out_of_place, unidentified, rack_moved, rack_shifted events that no action explains. Clean jobs:
                    target 0 (T029 v4: no false alert in a clean look).
  spurious changes  object_new / object_gone events that neither the robot's transfers nor an action explain.
  hidden notices    hidden_too_long events (coverage notices, scored apart from alerts): per clean job, the nuisance
                    rate (development target 0 in a clean job outside the base zone, which the map never watches).
  identification    at the end of each job, every slot of every rack and every object on the table, the map against
                    the simulator: agree, wrong, unknown (the map has no class: hidden or not judged).
  memory (D82)      every 0.5 s, the map's slots not in view against the truth: correct, wrong, unknown (never
                    identified), uncertain. Rule 13 (protocol Addendum 3): correct / (correct + wrong); unknown is
                    a never-seen slot, excluded from the denominator and reported apart.
  rack pose         at the end: each rack's centre (mm) and yaw (deg, mod 180) error, the moved and shifted ones apart.
  compute           wall-clock time per frame (mean, p95, worst) and per re-identification; the first full look.
                    Indicative only: the machine was shared with other agents' runs.
Truth (simulator) is used here only, for scoring.
"""
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "sim"), str(ROOT / "controller"), str(ROOT / "supervisor"), str(ROOT / "tools")]

import numpy as np  # noqa: E402

import cell_config as cfg  # noqa: E402
import cell  # noqa: E402
import t008_study as t8  # noqa: E402

ALERTS = ("out_of_place", "unidentified", "rack_moved", "rack_shifted")
SLOT_MATCH_M = 0.012        # an event's slot centre within this of the truth slot centre
TABLE_MATCH_M = 0.06        # an event's table position within this of the truth object's centre
RACK_MATCH_M = 0.08         # a rack event's pose within this of the truth rack
VISIBLE_SHARE = 0.8         # put: visible when it shows this share of its most pixels seen
CLEAR_SHARE = 0.2           # taken away: its old place is visible when at most this share of it shows the robot
DELAY_TARGET_S = 1.0
TILE_M, HALF = 0.05, 0.80


def rack_at(series, t):
    """The truth's rack poses at time t (the last change at or before t)."""
    cur = series[0][1]
    for ts, poses in series:
        if ts <= t + 1e-9:
            cur = poses
        else:
            break
    return cur


def slot_centre(poses, rack, i, j):
    rt = cfg.RACKS[rack][0]
    (cx, cy), yaw = poses[rack]
    lx, ly = cell.slot_xy(rt, (0.0, 0.0), i, j)
    return cx + math.cos(yaw) * lx - math.sin(yaw) * ly, cy + math.sin(yaw) * lx + math.cos(yaw) * ly


def slot_of(poses, xy, rack_type=None):
    """The truth slot (rack, i, j) within SLOT_MATCH_M of a point, or None."""
    for r, (rt, _, _) in cfg.RACKS.items():
        if rack_type is not None and rt.name != rack_type:
            continue
        (cx, cy), _ = poses[r]
        if abs(xy[0] - cx) > 0.2 or abs(xy[1] - cy) > 0.2:
            continue
        for i in range(rt.nx):
            for j in range(rt.ny):
                sx, sy = slot_centre(poses, r, i, j)
                if math.hypot(xy[0] - sx, xy[1] - sy) <= SLOT_MATCH_M:
                    return (r, i, j)
    return None


def ev_xy(e):
    w = e["where"]
    if "centre" in w:
        return w["centre"]
    if w.get("kind") == "rack":
        to = e["detail"].get("to") or {}
        return to.get("centre") or e["detail"].get("centre")
    return None


def tile_of(xy):
    return (int((xy[0] + HALF) // TILE_M), int((xy[1] + HALF) // TILE_M))


def visible_from(item):
    """The first time the truth shows the item (or its old place) to the camera, or None."""
    s = item.get("series") or []
    if not s:
        return None
    if item["action"] == "remove":
        for t, share in s:
            if share <= CLEAR_SHARE:
                return t
        return None
    top = max(e[1] for e in s)
    if top <= 0:
        return None
    for e in s:
        if e[1] >= VISIBLE_SHARE * top:
            return e[0]
    return None


def column_clear_from(item, t0):
    """Step 3 (decision 1 of the step 2 review): the first time at or after t0 when no robot part covers the put object's
    column in the map's camera (the truth's segmentation, sampled as agent_id.hidden_by_mask samples a column). None
    when the record has no column truth (step 2 records) or it never clears."""
    for e in item.get("series") or []:
        if len(e) < 3:
            return None
        if e[0] >= t0 - 1e-9 and not e[2]:
            return e[0]
    return None


def item_place(rec, item):
    """(xy, truth slot or None) of an action's object, at the action's time (for a put, where it was put)."""
    poses = rack_at(rec["rack_series"], item["t"] + 1e-3)
    if item.get("where") == "slot" and item.get("slot") is not None and item.get("rack"):
        i, j = item["slot"]
        return slot_centre(poses, item["rack"], i, j), (item["rack"], i, j)
    if item["action"] == "remove":
        xy = item["xy"]
        return xy, slot_of(poses, xy)
    if item.get("xy"):                       # where it was put (the scenario records it)
        return item["xy"], None
    later = [it for it in rec.get("truth_items", []) if it["action"] == "remove" and it["name"] == item["name"]
             and it["t"] > item["t"]]
    if later:                                # taken away later: where it was then
        return later[0]["xy"], None
    end = {o["name"]: o for o in rec["objects_end"]}
    if item["name"] in end:
        return end[item["name"]]["centre"], None
    return None, None


def expected(rec):
    """The events the actions make due: [{item, kind(s), xy, slot, rack, t, visible_t}]."""
    due = []
    for it in rec.get("truth_items", []):
        if it["action"] == "put":
            xy, slot = item_place(rec, it)
            kinds = ("out_of_place", "unidentified") if it["out_of_place"] else ("object_new",)
            if it.get("where") == "across":      # a tube lying across a rack top: at the table or a slot under it
                due.append({"what": f"put {it['class']} lying across {it['rack']}", "action": it, "kinds": kinds,
                            "xy": xy, "slot": None, "across_m": it["match_m"], "visible_t": visible_from(it)})
                continue
            due.append({"what": f"put {it['class']} on {'slot of ' + it['rack'] if slot else 'table'}",
                        "action": it, "kinds": kinds, "xy": xy, "slot": slot, "visible_t": visible_from(it)})
        elif it["action"] == "remove":
            xy, slot = item_place(rec, it)
            due.append({"what": f"took {it['class']} from {'slot of ' + slot[0] if slot else 'table'}",
                        "action": it, "kinds": ("object_gone",), "xy": xy, "slot": slot,
                        "visible_t": visible_from(it)})
        elif it["action"] == "shift" and it.get("expect"):
            due.append({"what": f"shifted {it['name']} {it['shift_mm']} mm", "action": it, "kinds": ("rack_shifted",),
                        "xy": it["to"], "rack": it["name"], "visible_t": rack_visible(rec, it["name"], it["t"])})
    for a in rec.get("actions", []):
        if a.get("action") == "move":
            due.append({"what": f"moved {a['name']}", "action": a, "kinds": ("rack_moved",), "xy": a["to"],
                        "rack": a["name"], "visible_t": rack_visible(rec, a["name"], a["t"])})
    return due


def rack_visible(rec, rack, t):
    """A rack's first moment in view after t: the map's own record of when it saw the rack is not truth, so the
    action time is used (the scenario moves racks while the arm works elsewhere)."""
    return t


def matches(rec, d, e):
    if e["kind"] not in d["kinds"] or e["t"] < d["action"]["t"] - 1e-6:
        return False
    xy = ev_xy(e)
    if xy is None:
        return False
    if d.get("across_m"):                    # the lying tube: an event at the table or a slot within its reach
        return e["where"].get("kind") in ("table", "slot") and \
            math.hypot(xy[0] - d["xy"][0], xy[1] - d["xy"][1]) <= d["across_m"]
    if d.get("rack"):
        return math.hypot(xy[0] - d["xy"][0], xy[1] - d["xy"][1]) <= RACK_MATCH_M and \
            e["where"].get("type") == cfg.RACKS[d["rack"]][0].name
    if d.get("slot"):
        if e["where"].get("kind") != "slot":
            return False
        poses = rack_at(rec["rack_series"], e["t"])
        return slot_of(poses, xy, e["where"].get("type")) == d["slot"]
    return e["where"].get("kind") == "table" and math.hypot(xy[0] - d["xy"][0], xy[1] - d["xy"][1]) <= TABLE_MATCH_M


def covered_by_hidden(rec, d, events):
    """A hidden_too_long after the action for the due item's area."""
    for e in events:
        if e["kind"] != "hidden_too_long" or e["t"] < d["action"]["t"]:
            continue
        for w in e["detail"].get("slots") or [e["where"]]:      # step 3: one notice per hidden region, its areas listed
            if area_covers(rec, d, e, w):
                return True
    return False


def area_covers(rec, d, e, w):
    """Whether a hidden area (a slot or a table tile or position) is the due item's."""
    if d.get("slot") and w.get("kind") == "slot":
        poses = rack_at(rec["rack_series"], e["t"])
        return slot_of(poses, w["centre"], w.get("type")) == d["slot"]
    if d.get("xy") is not None and w.get("kind") == "table":
        if "tile" in w and tuple(w["tile"]) == tile_of(d["xy"]):
            return True
        return math.hypot(w["centre"][0] - d["xy"][0], w["centre"][1] - d["xy"][1]) <= TABLE_MATCH_M
    return False


def robot_slots(rec):
    """The slots the robot's transfers emptied or filled: {(rack, i, j)}."""
    out = set()
    end = {o["name"]: o for o in rec["objects_end"]}
    for row in rec.get("job", []):
        n = row.get("tube")
        if not n:
            continue
        parts = n.split("_")            # tube_<rack>_<src|dst|aux>_<i>_<j>
        out.add(("_".join(parts[1:3]), int(parts[3]), int(parts[4])))
        if row.get("placed_at"):
            r, (i, j) = row["placed_at"]
            out.add((r, int(i), int(j)))
        o = end.get(n)
        if o and o.get("where") == "slot":
            out.add((o["rack"], *o["slot"]))
    return out


def score_job(rec):
    events = rec["events"]
    due = expected(rec)
    used = set()
    rows = []
    for d in due:
        hit = None
        for k, e in enumerate(events):
            if k not in used and matches(rec, d, e):
                hit = k
                break
        r = {"what": d["what"], "action_t": d["action"]["t"], "visible_t": d["visible_t"]}
        if hit is not None:
            used.add(hit)
            e = events[hit]
            r.update(event=e["kind"], event_t=e["t"], cls=e["detail"].get("cls"))
            if e["detail"].get("changed_while_hidden"):     # D82: the map says it changed while hidden
                r["hidden_window"] = e["detail"]["changed_while_hidden"]
            if d["visible_t"] is not None:
                r["delay_s"] = round(e["t"] - d["visible_t"], 3)
                r["on_time"] = r["delay_s"] <= DELAY_TARGET_S
                col_t = column_clear_from(d["action"], d["visible_t"]) if d["action"]["action"] == "put" else None
                if col_t is not None and col_t > d["visible_t"] + 1e-6:
                    # under the arm (decision 1 of the step 2 review): on time within 1 s of the column clearing
                    r.update(under_arm=True, column_clear_t=col_t, delay_after_clear_s=round(e["t"] - col_t, 3),
                             on_time=e["t"] - col_t <= DELAY_TARGET_S)
            if e["kind"] == "rack_shifted" and d["action"].get("shift_mm") is not None:
                r["shift_mm"] = {"truth": d["action"]["shift_mm"], "reported": e["detail"].get("shift_mm")}
        else:
            r["covered_by_hidden"] = covered_by_hidden(rec, d, events)
            r["miss"] = not r["covered_by_hidden"]
        if d["kinds"][0] == "object_new" and hit is not None:
            # no alert is due here: an out_of_place for the same slot is false (counted below)
            pass
        rows.append(r)
    # alerts and state changes no action explains
    explained_slots = robot_slots(rec)
    for d in due:
        if d.get("slot"):
            explained_slots.add(d["slot"])
    moved = {a["name"] for a in rec.get("actions", []) if a.get("action") == "move"}

    def across(e, xy):
        """An event within a lying tube's reach, after it was laid: the same item (a repeat, not a false alert)."""
        return xy is not None and any(d.get("across_m") and e["t"] >= d["action"]["t"] - 1e-6 and math.hypot(
            xy[0] - d["xy"][0], xy[1] - d["xy"][1]) <= d["across_m"] for d in due)
    false_alerts, spurious = [], []
    for k, e in enumerate(events):
        if k in used:
            continue
        xy = ev_xy(e)
        if e["kind"] in ALERTS:
            # a second alert for an item already reported (the same place) is a repeat, not a new false alert
            same = any(k2 in used and events[k2]["kind"] in ALERTS and ev_xy(events[k2]) is not None and xy is not None
                       and math.hypot(xy[0] - ev_xy(events[k2])[0], xy[1] - ev_xy(events[k2])[1]) <= SLOT_MATCH_M
                       for k2 in range(len(events)))
            if e["kind"] == "rack_moved" and e["where"].get("type") in {cfg.RACKS[r][0].name for r in moved}:
                same = True     # the move's other events ("not here" before "elsewhere")
            if e["kind"] in ("out_of_place", "unidentified") and across(e, xy):
                same = True     # a lying tube reported again at another slot under it
            if not same:
                false_alerts.append({"t": e["t"], "kind": e["kind"], "where": e["where"],
                                     "reason": e["detail"].get("reason")})
        elif e["kind"] in ("object_new", "object_gone"):
            if e["detail"].get("first_seen"):
                continue            # an area seen for the first time (or a rack checked late): no change
            if across(e, xy):
                continue            # a slot under a lying tube changes look
            w = e["where"]
            if w.get("kind") == "rack":
                if e["detail"].get("first_seen"):
                    continue
                c = e["detail"].get("centre")
                if c is not None and any(d.get("rack") and e["t"] >= d["action"]["t"] - 1e-6 and math.hypot(
                        c[0] - d["xy"][0], c[1] - d["xy"][1]) <= RACK_MATCH_M for d in due):
                    continue    # a moved rack seen at its new place (its rack_moved is the move's event)
                spurious.append({"t": e["t"], "kind": e["kind"], "where": w})
                continue
            if w.get("kind") == "slot":
                poses = rack_at(rec["rack_series"], e["t"])
                s = slot_of(poses, xy, w.get("type"))
                if s in explained_slots or (s and s[0] in moved):
                    continue
            elif any(d["xy"] is not None and math.hypot(xy[0] - d["xy"][0], xy[1] - d["xy"][1]) <= TABLE_MATCH_M
                     for d in due):
                continue
            spurious.append({"t": e["t"], "kind": e["kind"], "where": w, "cls": e["detail"].get("cls"),
                             "was": e["detail"].get("was")})
    hidden = [e for e in events if e["kind"] == "hidden_too_long"]
    return {"due": rows, "false_alerts": false_alerts, "spurious": spurious,
            "hidden_notices": len(hidden), "hidden_pending": sum(1 for e in hidden if e["detail"].get("pending")),
            "identification": identification(rec), "rack_pose": rack_pose_errors(rec), "memory": memory(rec)}


def memory(rec):
    """D82: the map's memory of the slots it cannot see (hidden from every camera), against the truth at the same
    instant, from the samples (every SAMPLE_S). A single look labels such a slot "hidden": it identifies none of
    them. The map's memory: correct, wrong, unknown (never seen), or uncertain (the arm went in, no transfer of the
    controller's explains it; its class still counted). Also the robot's transfers the map matched to a slot."""
    out = {"samples": 0, "hidden_slot_samples": 0, "correct": 0, "wrong": 0, "unknown": 0, "uncertain": 0,
           "seen_slot_samples": 0, "wrong_list": []}
    for smp in rec.get("memory_samples", []):
        out["samples"] += 1
        out["seen_slot_samples"] += smp["seen"]
        names = {}
        for k, c in enumerate(smp["map_racks"]):        # map rack -> truth rack: nearest within RACK_MATCH_M
            if c is None:
                continue
            best = min(((math.hypot(c[0] - v[0][0], c[1] - v[0][1]), n) for n, v in smp["truth_racks"].items()))
            if best[0] <= RACK_MATCH_M:
                names[k] = best[1]
        for k, i, j, cls, state in smp["map"]:
            if k not in names:
                continue
            out["hidden_slot_samples"] += 1
            want = smp["truth"].get(f"{names[k]}:{i}:{j}", "none")
            if state == "uncertain":
                out["uncertain"] += 1
            if cls is None:
                out["unknown"] += 1
            elif cls == want:
                out["correct"] += 1
            else:
                out["wrong"] += 1
                if len(out["wrong_list"]) < 20:
                    out["wrong_list"].append({"t": smp["t"], "rack": names[k], "slot": [i, j], "truth": want,
                                              "map": cls, "state": state})
    # rule 13 of the T033 protocol (Addendum 3): correct among the judged samples; "unknown" (the map has never
    # identified the slot: hidden at the first look, or a holder found later whose slots wait for their first
    # accepted look) is a never-seen slot, excluded from the denominator and reported apart
    out["judged"] = out["correct"] + out["wrong"]
    robot = [e for e in rec["final_map"].get("robot_events", []) if e["kind"] in ("pick", "place")]
    out["never_seen_slot_samples_end"] = sum(1 for s_ in rec["final_map"]["slots"] if s_["class"] is None)
    out["robot_events"] = len(robot)
    out["robot_matched"] = sum(1 for e in robot if e.get("slot") is not None)
    return out


def match_racks(rec):
    """Truth rack name -> the map's rack (same type, nearest present centre within RACK_MATCH_M)."""
    out, taken = {}, set()
    for name, ((cx, cy), _) in rec["racks_end"].items():
        best = None
        for k, r in enumerate(rec["final_map"]["racks"]):
            if k in taken or not r["present"] or r["type"] != rec["rack_types"][name]:
                continue
            dd = math.hypot(r["centre"][0] - cx, r["centre"][1] - cy)
            if dd <= RACK_MATCH_M and (best is None or dd < best[0]):
                best = (dd, k)
        if best is not None:
            taken.add(best[1])
            out[name] = best[1]
    return out


def identification(rec):
    """The map at the end against the simulator: every slot of every rack, every object on the table."""
    m = match_racks(rec)
    truth = {}
    for o in rec["objects_end"]:
        if o["where"] == "slot":
            truth[(o["rack"], *o["slot"])] = o["class"]
    slots = {(s["rack"], *s["slot"]): s for s in rec["final_map"]["slots"]}
    agree = wrong = unknown = 0
    wrong_list = []
    by_class = {}

    def tally(kind, cls, outcome):
        by_class.setdefault(kind, {}).setdefault(cls, {}).setdefault(outcome, 0)
        by_class[kind][cls][outcome] += 1
    for name, k in m.items():
        rt = cfg.RACKS[name][0]
        for i in range(rt.nx):
            for j in range(rt.ny):
                want = truth.get((name, i, j), "none")
                got = slots.get((k, i, j), {}).get("class")
                if got is None:
                    unknown += 1
                    tally("slots", want, "unknown")
                elif got == want:
                    agree += 1
                    tally("slots", want, "correct")
                else:
                    wrong += 1
                    tally("slots", want, "wrong")
                    wrong_list.append({"rack": name, "slot": [i, j], "truth": want, "map": got})
    missing_racks = [n for n in rec["racks_end"] if n not in m]
    table = [o for o in rec["objects_end"] if o["where"] == "table"]      # "held" (in the gripper) is listed apart
    held = [{"name": o["name"], "class": o["class"], "centre": o["centre"]} for o in rec["objects_end"]
            if o["where"] == "held"]
    free = list(rec["final_map"]["free_objects"])
    f_ok = f_wrong = f_none = 0
    used = set()
    for o in table:
        best = None
        for k, f in enumerate(free):
            dd = math.hypot(f["centre"][0] - o["centre"][0], f["centre"][1] - o["centre"][1])
            if k not in used and dd <= TABLE_MATCH_M and (best is None or dd < best[0]):
                best = (dd, k)
        if best is None:
            f_none += 1
            tally("table", o["class"], "missed")
            wrong_list.append({"table": o["centre"], "truth": o["class"], "map": None})
        else:
            used.add(best[1])
            if free[best[1]]["class"] == o["class"]:
                f_ok += 1
                tally("table", o["class"], "correct")
            else:
                f_wrong += 1
                tally("table", o["class"], "wrong")
                wrong_list.append({"table": o["centre"], "truth": o["class"], "map": free[best[1]]["class"]})
    ghosts = [f for k, f in enumerate(free) if k not in used]
    for g in ghosts:
        tally("table_ghosts", g["class"], "ghost")
    for name in missing_racks:          # a rack the map lost: its slots are unknown to it
        rt = cfg.RACKS[name][0]
        for i in range(rt.nx):
            for j in range(rt.ny):
                tally("slots", truth.get((name, i, j), "none"), "unknown (rack not in the map)")
    return {"by_class": by_class,
            "slots_agree": agree, "slots_wrong": wrong, "slots_unknown": unknown, "racks_missing": missing_racks,
            "table_agree": f_ok, "table_wrong": f_wrong, "table_missed": f_none, "table_ghosts": len(ghosts),
            "wrong": wrong_list + [{"ghost": g["centre"], "map": g["class"]} for g in ghosts], "held": held}


def rack_pose_errors(rec):
    m = match_racks(rec)
    out = {}
    for name, k in m.items():
        (cx, cy), yaw = rec["racks_end"][name]
        r = rec["final_map"]["racks"][k]
        dy = (r["yaw"] - yaw + math.pi / 2) % math.pi - math.pi / 2
        out[name] = {"centre_mm": round(math.hypot(r["centre"][0] - cx, r["centre"][1] - cy) * 1000, 2),
                     "yaw_deg": round(math.degrees(abs(dy)), 2)}
    return out


def stats(v):
    if not v:
        return None
    a = np.asarray(v) * 1000
    return {"n": len(a), "mean_ms": round(float(a.mean()), 1), "p95_ms": round(float(np.percentile(a, 95)), 1),
            "max_ms": round(float(a.max()), 1)}


def merge_classes(parts):
    out = {}
    for bc in parts:
        for kind, classes in bc.items():
            for cls, outcomes in classes.items():
                for o, n in outcomes.items():
                    out.setdefault(kind, {}).setdefault(cls, {}).setdefault(o, 0)
                    out[kind][cls][o] += n
    return out


def main():
    args = sys.argv[1:]
    out_json = None
    if "--json" in args:
        k = args.index("--json")
        out_json = Path(args[k + 1])
        del args[k:k + 2]
    if len(args) != 1:
        sys.exit(__doc__)
    recs = []
    for p in sorted(Path(args[0]).glob("*_*.json")):
        r = json.loads(p.read_text())
        if "kind" in r and "index" in r:
            recs.append(r)
    if any(r.get("seed_base") in set(t8.STUDIES.values()) for r in recs):
        sys.exit("a record uses a registered seed base: development scores use development data only")
    per_job, kinds = [], {}
    frame_t, reid_t, initial, cpu_t, loads, initial_cpu = [], [], [], [], [], []
    reid_cpu, extra_t, extra_cpu = [], [], []
    for r in recs:
        if "error" in r and "events" not in r:
            per_job.append({"job": f"{r['kind']}_{r['index']}", "error": r["error"]})
            continue
        s = score_job(r)
        s.update(job=f"{r['kind']}_{r['index']}", kind=r["kind"], frames=r["frames"], sim_s=r["sim_s"],
                 outcomes=[j.get("outcome") or j.get("error") for j in r["job"]])
        per_job.append(s)
        kinds.setdefault(r["kind"], []).append(s)
        frame_t += r["frame_times_s"]
        reid_t += r["reidentify_times_s"]
        cpu_t += r.get("frame_cpu_s", [])
        reid_cpu += r.get("reidentify_cpu_s", [])
        extra_t += r.get("extra_times_s", [])
        extra_cpu += r.get("extra_cpu_s", [])
        if r.get("load_avg"):
            loads.append(r["load_avg"][0])
        initial.append(r["timing_s"].get("initial_s"))
        if r["timing_s"].get("initial_cpu_s") is not None:
            initial_cpu.append(r["timing_s"]["initial_cpu_s"])
    summary = {}
    for kind, js in kinds.items():
        due = [d for j in js for d in j["due"]]
        delays = [d["delay_s"] for d in due if "delay_s" in d]
        ident = {k: sum(j["identification"][k] for j in js) for k in
                 ("slots_agree", "slots_wrong", "slots_unknown", "table_agree", "table_wrong", "table_missed",
                  "table_ghosts")}
        frames = sum(j["frames"] for j in js)
        summary[kind] = {
            "jobs": len(js), "frames": frames, "due": len(due), "detected": sum(1 for d in due if "event" in d),
            "delay_s": {"n": len(delays), "max": max(delays, default=None),
                        "median": round(float(np.median(delays)), 3) if delays else None,
                        "within_1s": sum(1 for x in delays if x <= DELAY_TARGET_S)},
            "on_time": sum(1 for d in due if d.get("on_time")), "under_arm": sum(1 for d in due if d.get("under_arm")),
            "misses": sum(1 for d in due if d.get("miss")),
            "covered_by_hidden": sum(1 for d in due if d.get("covered_by_hidden")),
            "false_alerts": sum(len(j["false_alerts"]) for j in js),
            "spurious_changes": sum(len(j["spurious"]) for j in js),
            "hidden_notices": sum(j["hidden_notices"] for j in js),
            "hidden_notices_per_job": round(sum(j["hidden_notices"] for j in js) / len(js), 2),
            "identification": ident,
            "by_class": merge_classes([j["identification"]["by_class"] for j in js]),
            "racks_missing": sum(len(j["identification"]["racks_missing"]) for j in js),
            "held_end": [{"job": j["job"], **h} for j in js for h in j["identification"].get("held", [])],
            "memory": {k: sum(j["memory"][k] for j in js) for k in
                       ("samples", "hidden_slot_samples", "correct", "wrong", "unknown", "uncertain",
                        "seen_slot_samples", "robot_events", "robot_matched", "never_seen_slot_samples_end",
                        "judged")}}
        m = summary[kind]["memory"]
        m["correct_pct_judged"] = round(100 * m["correct"] / m["judged"], 3) if m["judged"] else None
    moved_err = []
    for j, r in zip([j for j in per_job if "error" not in j], [r for r in recs if "events" in r]):
        seen = set()
        for a in r.get("actions", []) + r.get("truth_items", []):
            if a.get("action") in ("move", "shift") and a.get("name") in j["rack_pose"] and a["name"] not in seen:
                seen.add(a["name"])
                moved_err.append({"job": j["job"], "rack": a["name"], "action": a["action"],
                                  **({"shift_mm": a["shift_mm"]} if "shift_mm" in a else {}), **j["rack_pose"][a["name"]]})
    all_pose = [v for j in per_job if "rack_pose" in j for v in j["rack_pose"].values()]
    compute = {"label": "indicative only: wall-clock on a machine shared with other agents' runs",
               "per_frame": stats(frame_t), "per_frame_cpu": stats(cpu_t), "reidentify": stats(reid_t),
               "reidentify_cpu": stats(reid_cpu), "second_camera_frame": stats(extra_t),
               "second_camera_frame_cpu": stats(extra_cpu),
               "load_avg_1min_at_job_end": [min(loads), max(loads)] if loads else None,
               "initial_full_look_s": {"max": max(initial) if initial else None,
                                       "mean": round(float(np.mean(initial)), 3) if initial else None,
                                       "cpu_max": max(initial_cpu) if initial_cpu else None}}
    # P.5 (step 5): the rate one core sustains, R = 1 / (CPU p95 per overhead frame + CPU p95 per corner frame), and
    # the cores the fed rate needs (fps / R), at p95 and at the mean
    fps = sorted({float(r["fps"]) for r in recs if r.get("fps")})
    keeps = None
    if cpu_t and extra_cpu:
        p95 = float(np.percentile(cpu_t, 95)) + float(np.percentile(extra_cpu, 95))
        mean = float(np.mean(cpu_t)) + float(np.mean(extra_cpu))
        keeps = {"fps_fed": fps, "R_p95_pairs_per_s": round(1 / p95, 3), "R_mean_pairs_per_s": round(1 / mean, 3),
                 "cores_p95": [round(f * p95, 2) for f in fps], "cores_mean": [round(f * mean, 2) for f in fps]}
    compute["keeps_up_one_core"] = keeps
    all_due = [d for j in per_job for d in j.get("due", [])]
    delays = [d["delay_s"] for d in all_due if "delay_s" in d]
    clean = summary.get("clean", {})
    shifts = [d["shift_mm"] for d in all_due if d.get("shift_mm")]
    on_time = sum(1 for d in all_due if d.get("on_time"))
    targets = [
        ("detection within 1 s of visibility", f"{sum(1 for x in delays if x <= DELAY_TARGET_S)}/{len(delays)} "
         f"within 1 s; max {max(delays, default=None)} s, median "
         f"{round(float(np.median(delays)), 3) if delays else None} s"),
        ("on time (within 1 s of visibility; under the arm, of the column clearing)",
         f"{on_time}/{len(delays)} ({sum(1 for d in all_due if d.get('under_arm'))} under the arm)"),
        ("reported shift within 0.5 mm of the truth", "; ".join(f"{x['truth']} -> {x['reported']}" for x in shifts)
         or "none"),
        ("no miss without a hidden alert", f"{sum(1 for d in all_due if d.get('miss'))} misses of {len(all_due)} due "
         f"({sum(1 for d in all_due if d.get('covered_by_hidden'))} covered by hidden_too_long)"),
        ("false alerts (clean: 0)", f"clean {clean.get('false_alerts')} in {clean.get('jobs')} jobs; all kinds "
         f"{sum(s['false_alerts'] for s in summary.values())} in {sum(s['jobs'] for s in summary.values())} jobs"),
        ("hidden_too_long per clean job outside the base zone (dev target 0)", f"{clean.get('hidden_notices_per_job')}"),
        ("identification at the end", "; ".join(f"{k}: slots {v['identification']['slots_agree']}/"
                                                f"{v['identification']['slots_agree'] + v['identification']['slots_wrong'] + v['identification']['slots_unknown']}"
                                                f" agree, {v['identification']['slots_wrong']} wrong, "
                                                f"{v['identification']['slots_unknown']} unknown; table "
                                                f"{v['identification']['table_agree']} agree, "
                                                f"{v['identification']['table_wrong']} wrong, "
                                                f"{v['identification']['table_missed']} missed, "
                                                f"{v['identification']['table_ghosts']} ghosts"
                                                for k, v in summary.items())),
        ("D82 slots hidden from every camera: a look identifies none; the map's memory",
         "; ".join(f"{k}: {v['memory']['correct']}/{v['memory']['hidden_slot_samples']} correct, "
                   f"{v['memory']['wrong']} wrong, {v['memory']['unknown']} unknown ({v['memory']['uncertain']} "
                   f"uncertain); robot transfers matched {v['memory']['robot_matched']}/{v['memory']['robot_events']}"
                   for k, v in summary.items())),
        ("rule 13 memory: correct / (correct + wrong), unknown (never identified) excluded and reported",
         (lambda c, w, u: f"{c}/{c + w} = {round(100 * c / (c + w), 3) if c + w else None} %; unknown {u} "
                          f"(with unknown counted: {round(100 * c / (c + w + u), 3) if c + w + u else None} %)")(
             sum(v['memory']['correct'] for v in summary.values()), sum(v['memory']['wrong'] for v in summary.values()),
             sum(v['memory']['unknown'] for v in summary.values()))),
        ("D82 changes made while hidden (under the arm), caught on reveal",
         f"{sum(1 for d in all_due if d.get('under_arm') and 'event' in d)}/"
         f"{sum(1 for d in all_due if d.get('under_arm'))} caught; delay after the column cleared "
         f"{[d.get('delay_after_clear_s') for d in all_due if d.get('under_arm')]} s; with the hidden window "
         f"{sum(1 for d in all_due if d.get('under_arm') and d.get('hidden_window'))}"),
        ("rack pose after a move or shift", "; ".join(f"{e['job']} {e['rack']}: {e['centre_mm']} mm, {e['yaw_deg']} deg"
                                                       for e in moved_err) or "none"),
        ("tracking p95 <= 100 ms per frame (indicative)", f"wall {compute['per_frame']}; process CPU "
         f"{compute['per_frame_cpu']}; load {compute['load_avg_1min_at_job_end']}"),
        ("full re-identification <= 2 s (indicative)", f"first full look max {compute['initial_full_look_s']['max']} s wall, "
                                                        f"{compute['initial_full_look_s']['cpu_max']} s process CPU"),
        ("re-identification (indicative)", f"wall {compute['reidentify']}; process CPU {compute['reidentify_cpu']}"),
        ("second camera's frame (indicative)", f"wall {compute['second_camera_frame']}; process CPU "
                                               f"{compute['second_camera_frame_cpu']}"),
    ]
    if keeps:
        targets.append(("keeps up: R on one core (CPU p95; mean), cores at the fed rate",
                        f"R {keeps['R_p95_pairs_per_s']} ({keeps['R_mean_pairs_per_s']}) frame pairs/s; fed "
                        f"{keeps['fps_fed']} fps: {keeps['cores_p95']} cores at p95 ({keeps['cores_mean']} at the mean)"))
    result = {"summary": summary, "targets": targets, "rack_pose_moved": moved_err,
              "rack_pose_all": {"centre_mm_max": max((v["centre_mm"] for v in all_pose), default=None),
                                "yaw_deg_max": max((v["yaw_deg"] for v in all_pose), default=None)},
              "compute": compute, "jobs": per_job}
    for name, val in targets:
        print(f"{name:72s} {val}")
    print()
    for kind, s in summary.items():
        print(kind, json.dumps({k: v for k, v in s.items() if k not in ("identification", "by_class")}))
    print("by class (all jobs):", json.dumps(merge_classes([s["by_class"] for s in summary.values()])))
    result["by_class_all"] = merge_classes([s["by_class"] for s in summary.values()])
    for j in per_job:
        if j.get("error"):
            print("ERROR", j["job"], j["error"])
            continue
        bad = [d for d in j["due"] if "event" not in d or not d.get("on_time", True)]
        if bad or j["false_alerts"] or j["spurious"] or j["identification"]["wrong"] or j["identification"].get("held"):
            print("--", j["job"], "outcomes", j["outcomes"])
            for d in bad:
                print("   due", d)
            for f in j["false_alerts"]:
                print("   false alert", f)
            for f in j["spurious"]:
                print("   spurious", f)
            for w in j["identification"]["wrong"]:
                print("   ident", w)
            for h in j["identification"].get("held", []):
                print("   held in the gripper at the end (not a table object)", h)
    if out_json:
        out_json.write_text(json.dumps(result, indent=1, default=float))


if __name__ == "__main__":
    main()
