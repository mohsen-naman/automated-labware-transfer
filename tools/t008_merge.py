"""Merge parts of one study run into a single run directory (D44 shards, D47 batches).

Usage:
  .venv/bin/python tools/t008_merge.py <merged run directory> <part directory> [<part directory> ...]

A part is a run made with `t008_study.py ... [--batch B/M] [--shard K/N]`, or an earlier merge. All parts have the
same study, seed base and sizes. A case's random generator depends only on (seed base, kind, index), so a part
draws exactly the cases a single run would.

Two merges are allowed:
  * the shards of one batch (or of a whole run) into that batch (or run): every part has the same batch;
  * whole batches into the full run: the parts' batches together cover the full list.
The merge checks that:
  * every part's study_setup.json is the same apart from the batch, the shard and "merged_from";
  * each part holds exactly the cases its batch and shard select, no case appears twice, and together the parts
    hold every case of the target (the batch, or the full list) once.
It then writes cases.jsonl in the order of the target's job list, plus summary.json and study_setup.json (with
"merged_from"). It never changes a case record. Nothing is written if any check fails.
"""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from t008_study import select_jobs, study_jobs, summarise  # noqa: E402

PART_KEYS = ("batch", "shard", "merged_from")


def part_jobs(setup):
    full = study_jobs(setup)
    return select_jobs(full, setup.get("batch"), setup.get("shard")), full


def main():
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    out = Path(sys.argv[1]).resolve()
    shards = [Path(a).resolve() for a in sys.argv[2:]]
    setups = [json.loads((s / "study_setup.json").read_text()) for s in shards]
    base = {k: v for k, v in setups[0].items() if k not in PART_KEYS}
    for s, st in zip(shards, setups):
        rest = {k: v for k, v in st.items() if k not in PART_KEYS}
        if rest != base:
            diff = sorted(k for k in set(rest) | set(base) if rest.get(k) != base.get(k))
            sys.exit(f"{s}: study setup differs from {shards[0]} in {diff}")
    batches = {st.get("batch") for st in setups}
    batch = batches.pop() if len(batches) == 1 else None    # one batch's shards, or batches into the full run
    full = study_jobs(base)
    jobs = select_jobs(full, batch)
    rows = {}
    for s, st in zip(shards, setups):
        own, _ = part_jobs(st)
        got = []
        for line in (s / "cases.jsonl").read_text().splitlines():
            r = json.loads(line)
            key = (r["kind"], r["index"])
            if key in rows:
                sys.exit(f"case {key} appears twice (second time in {s})")
            rows[key] = r
            got.append(key)
        if sorted(got) != sorted(own):
            sys.exit(f"{s}: holds {len(got)} cases, but its batch {st.get('batch')} and shard {st.get('shard')} "
                     f"select {len(own)}; first difference: {sorted(set(got) ^ set(own))[:5]}")
    missing = [j for j in jobs if j not in rows]
    extra = [k for k in rows if k not in set(jobs)]
    if missing or extra:
        sys.exit(f"cases missing: {missing[:10]} ({len(missing)}); not in the target list: {extra[:10]} ({len(extra)})")
    n = len(shards)
    ordered = [rows[j] for j in jobs]
    out.mkdir(parents=True, exist_ok=True)
    if (out / "cases.jsonl").exists():
        sys.exit(f"{out} already holds a cases.jsonl: never overwrite a run")
    with open(out / "cases.jsonl", "w") as fh:
        for r in ordered:
            fh.write(json.dumps(r, default=float) + "\n")
    summary = summarise(ordered, sum(k == "clean" for k, _ in jobs), base["per_fault"])
    if base.get("moved_screen"):
        summary["faults"]["moved"]["planned"] = sum(k == "moved" for k, _ in jobs)
    summary["batch"] = batch
    summary["registered_run"] = base["registered_run"]
    summary["wall_min_per_shard"] = [json.loads((s / "summary.json").read_text()).get("wall_min") for s in shards]
    (out / "summary.json").write_text(json.dumps(summary, indent=2, default=float))
    (out / "study_setup.json").write_text(json.dumps({**base, "batch": batch, "shard": None,
                                                      "merged_from": [str(s.name) for s in shards]}, indent=2))
    c, t = summary["clean"], summary["totals"]
    print(f"merged {len(ordered)} cases from {n} parts into {out}" + (f" (batch {batch})" if batch else " (full run)"))
    print(f"clean: {c['succeeded']}/{c['transfers']} succeeded, false stops {c['false_stops']}; "
          f"silent failures {t['silent_failures']}, unsafe {t['unsafe']}, errors {t['errors']}")


if __name__ == "__main__":
    main()
