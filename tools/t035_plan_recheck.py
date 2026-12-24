"""T052b follow-up (development, read-only on the runs): would the layout check's park fix (t034_layout.plan_check,
PARK_FROM_PREVIOUS) refuse a layout an official run used? For every job of the given clean run folders (tools/t034_check.py
--layout random: each job's recorded drawn layout), the layout is built again exactly as recorded
(t034_layout.build_cell) and planned in the job's own order (t034_check.job_draws), once with the park solved from HOME
only (before the fix) and once with the park the job reaches (after it).

  .venv/bin/python tools/t035_plan_recheck.py <out.json> <run>/clean_<item> [...]

One process; each folder's item is set up as t034_check.main sets it up. Nothing in the run folders is written.
"""
import json
import sys
import tempfile
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "tools"), str(ROOT / "sim"), str(ROOT / "controller"), str(ROOT / "supervisor")]


def main():
    args = sys.argv[1:]
    if len(args) < 2:
        sys.exit(__doc__)
    out, folders = Path(args[0]), [Path(a).resolve() for a in args[1:]]
    import t034_check as T
    import t034_layout as L
    res = {"folders": {}}
    set_up = None
    for f in folders:
        setup = json.loads((f / "setup.json").read_text())
        names = setup["items"]
        kind = "tube" if T.tube_run(names) else "item"
        if set_up is None:
            T.setup(names)
            set_up = kind
        elif set_up != kind:
            sys.exit("tube and item folders go in separate processes")
        rows = []
        for line in (f / "jobs.jsonl").read_text().splitlines():
            j = json.loads(line)
            lay = {k: v for k, v in j["layout"].items() if k not in ("refused", "park_hidden", "park")}
            t0 = time.time()
            cell, rec = L.build_cell(lay, Path(tempfile.mkdtemp(prefix="t035rc")), T.build)
            name, index = j["item"], j["index"]
            order = T.job_draws(cell, name, index, setup["seed_base"], len(j["transfers"]))[1]
            row = {"index": index, "spots": lay["spots"], "park_same": rec["park"] == j["layout"]["park"]}
            for flag in (False, True):
                L.PARK_FROM_PREVIOUS = flag
                fails = L.plan_check(cell, T.PAIRS[name], order)
                row["after" if flag else "before"] = fails[0] if fails else "pass"
            L.PARK_FROM_PREVIOUS = True
            row["s"] = round(time.time() - t0, 1)
            rows.append(row)
            print(f.parent.name, f.name, index, row["before"] == "pass", row["after"] == "pass", row["park_same"], flush=True)
        res["folders"][str(f)] = {"jobs": len(rows), "refused_after": [r for r in rows if r["after"] != "pass"],
                                  "refused_before": [r["index"] for r in rows if r["before"] != "pass"],
                                  "park_differs": [r["index"] for r in rows if not r["park_same"]], "rows": rows}
    res["changed"] = {k: [r["index"] for r in v["refused_after"]] for k, v in res["folders"].items() if v["refused_after"]}
    out.write_text(json.dumps(res, indent=1, default=str))
    print("changed:", res["changed"] or "none")


if __name__ == "__main__":
    main()
