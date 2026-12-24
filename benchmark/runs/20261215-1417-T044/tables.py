# Coordinator, read-only over the merged summaries and scenes of this run; prints the report tables.
import json, sys
from pathlib import Path
D = Path(sys.argv[1] if len(sys.argv) > 1 else ".")
def pct(a, b): return f"{a}/{b} ({100*a/b:.1f} %)" if b else f"{a}/0"
T = json.load(open(D/"t029/summary.json"))
conds = [c for c in T if isinstance(T[c], dict) and "v5" in T[c]]
print("## T029 (200 scenes)\ncond | v4 oop flagged | v5 oop flagged | v4 FA | v5 FA | v4 wrong conf | v5 wrong conf | v5 conf. poses checked/5-10/>10/extra/marks wrong | v5 look median/p95/max s")
for c in conds:
    a, b = T[c]["v4"], T[c]["v5"]
    cp = b["confirmed_poses"]
    print(c, "|", pct(a["out_of_place"]["flagged"], a["out_of_place"]["cases"]), "|", pct(b["out_of_place"]["flagged"], b["out_of_place"]["cases"]),
          "|", a["out_of_place"]["false_alarms"], "|", b["out_of_place"]["false_alarms"], "|", a["totals"]["wrong_confident"], "|", b["totals"]["wrong_confident"],
          "|", f'{cp["checked"]}/{cp["off_5_to_10_mm"]}/{cp["off_over_10_mm"]}/{cp["extra_checked"]}/{cp["marks_wrong"]}',
          "|", f'{b["look_s"]["wall_median"]}/{b["look_s"]["wall_p95"]}/{b["look_s"]["wall_max"]}')
    if a["confirmed_poses"]["off_over_10_mm"] or a["confirmed_poses"]["marks_wrong"]: print("  v4 cp", a["confirmed_poses"])
for k in ("depth1", "depth2"): pass
f = sum(T[c]["v5"]["out_of_place"]["flagged"] for c in ("depth1","depth2","combined")); n = sum(T[c]["v5"]["out_of_place"]["cases"] for c in ("depth1","depth2","combined"))
print("v5 depth1+depth2+combined pooled", pct(f, n))
easy = ("clean","pose","bright","colour","liquid")
for a in ("v4","v5"):
    f = sum(T[c][a]["out_of_place"]["flagged"] for c in easy); n = sum(T[c][a]["out_of_place"]["cases"] for c in easy)
    print(a, "easy pooled", pct(f, n))
for st in ("k1","n10","f15"):
    S = json.load(open(D/st/"summary.json"))
    print(f"\n## {st} ({S['scenes']} scenes, arm modes {S['arm_modes']})")
    for a in ("v4","v5"):
        x = S[a]; oc = x["objects_clear"]; oa = x["objects_arm"]; cp = x["confirmed_poses"]; ls = x["look_s"]
        print(a, "clear: oop flagged", pct(oc["oop_flagged"], oc["oop"]), "read right", pct(oc["correct"], oc["visible"]),
              "| arm: oop", pct(oa["oop_flagged"], oa["oop"]), "read right", pct(oa["correct"], oa["visible"]),
              "| FA", x["out_of_place"]["false_alarms"], "wrong conf", x["totals"]["wrong_confident"],
              "| cp", cp, "| look", ls["wall_median"], ls["wall_p95"], ls["wall_max"])
# list every confirmed pose > 5 mm, extra checked and marks wrong (v5), with scene and holder
print("\n## v5 confirmed poses > 5 mm, extra holders checked, marks wrong")
def rows(p):
    for l in open(p):
        yield json.loads(l)
for st in ("t029","k1","n10","f15"):
    for r in rows(D/st/"scenes.jsonl"):
        ag = r.get("agents", {})
        items = []
        if "v5" in ag: items.append((None, ag["v5"]))
        else:
            for c, v in r.items():
                if isinstance(v, dict) and "v5" in v.get("agents", v): items.append((c, v.get("agents", v)["v5"]))
        for c, v in items:
            for x in v.get("racks", []):
                e = x.get("centre_err_mm") or 0
                if x.get("found") and x.get("checked", True) and e > 5 or x.get("orientation") == "wrong":
                    print(st, "scene", r.get("index"), c or "", x.get("name", x.get("id")), x.get("type"), f"{e:.2f} mm", x.get("orientation"))
            for e in v.get("extra_racks", []):
                if e.get("checked", True): print(st, "scene", r.get("index"), c or "", "EXTRA CHECKED", e)
