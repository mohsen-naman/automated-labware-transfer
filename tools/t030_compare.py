"""T030: the faster second rack search gives the same results as T029 (benchmark/protocols/T030-protocol.md).

Usage:
  .venv/bin/python tools/t030_compare.py <T030 run directory> <T029 run directory>

The T030 run holds the same parts as T029 (v4/official, v4/stress, v3/official, v3/stress merged; AI and AI-V2
merged), run with T030's code. The T029 directory must hold T029's full merged scenes.jsonl files (not committed:
their SHA-256 are in T029's report.md; this tool checks them). Criteria:
  E1  every v4 look (official and every stress condition) identical to T029's v4 record, timing apart
  E2  every v3 look identical to T029's v3 record, timing apart (the unchanged code is deterministic)
  E3  every AI and AI-V2 job identical to T029's, wall times and look timings apart
  RT  every v4 look of T030 (offline and closed loop): p95 <= 3 s and worst <= 5 s
Writes compare.json and compare.txt into the T030 run directory.
"""
import hashlib
import json
import math
import sys
from pathlib import Path

T029_SHA = {"v4/official": "3baa69b5a12db5141c7c85fdeedd6076661f45f664d08d7d6ed9f83818f9559f",
            "v3/official": "06c29d857423dea09835a5755dcfad9a66abea673d8e7d6f992701ff37881ff4",
            "v4/stress": "15f287073aa5852a1672f5620c71c071bd8a390263a60617d626e3a8bd44fe1c",
            "v3/stress": "72f904e59e057c5559b97259ddd5f8af603b3aa65b10335bf4a2d80a955984bf"}


def strip(x):
    if isinstance(x, dict):
        return {k: strip(v) for k, v in x.items() if k not in ("timing_s", "wall_s", "wall_min", "wall_min_per_shard")}
    if isinstance(x, list):
        return [strip(v) for v in x]
    return x


def rows(p):
    return [json.loads(l) for l in Path(p).read_text().splitlines() if l.strip()]


def key(r):
    return (r.get("kind"), r["index"], r.get("condition"))


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    new, old = Path(sys.argv[1]).resolve(), Path(sys.argv[2]).resolve()
    out, lines = {}, []
    for part, sha in T029_SHA.items():
        f = old / part / "scenes.jsonl"
        got = hashlib.sha256(f.read_bytes()).hexdigest()
        if got != sha:
            sys.exit(f"{f}: SHA-256 {got}, T029's report says {sha}")
    for cid, parts in (("E1", ("v4/official", "v4/stress")), ("E2", ("v3/official", "v3/stress")),
                       ("E3", ("AI", "AI-V2"))):
        n = diff = 0
        ex = []
        for part in parts:
            name = "cases.jsonl" if cid == "E3" else "scenes.jsonl"
            a = {key(r): strip(r) for r in rows(old / part / name)}
            b = {key(r): strip(r) for r in rows(new / part / name)}
            if set(a) != set(b):
                diff += len(set(a) ^ set(b))
                ex.append(f"{part}: different sets of looks/jobs")
            for k in set(a) & set(b):
                n += 1
                if json.dumps(a[k], sort_keys=True) != json.dumps(b[k], sort_keys=True):
                    diff += 1
                    ex.append(f"{part} {k}")
        out[cid] = {"compared": n, "differ": diff, "examples": ex[:10], "holds": n > 0 and diff == 0}
        lines.append(f"{cid}  {'holds' if out[cid]['holds'] else 'FAILS'}  {n} compared, {diff} differ {ex[:5]}")
    t = [r["timing_s"]["total"] for part in ("v4/official", "v4/stress") for r in rows(new / part / "scenes.jsonl")]
    t += [a["timing_s"] for r in rows(new / "AI" / "cases.jsonl") for a in r.get("agent_reports") or []]
    t.sort()
    p95 = t[min(len(t) - 1, math.ceil(0.95 * len(t)) - 1)]
    out["RT"] = {"looks": len(t), "p95": p95, "worst": t[-1], "holds": p95 <= 3.0 and t[-1] <= 5.0}
    lines.append(f"RT  {'holds' if out['RT']['holds'] else 'FAILS'}  {len(t)} looks, p95 {p95:.3f} s, worst {t[-1]:.3f} s")
    out["verdict"] = "pass" if all(v["holds"] for k, v in out.items() if k != "verdict") else "fail"
    lines.append(f"verdict: {out['verdict']}")
    text = "\n".join(lines) + "\n"
    print(text, end="")
    (new / "compare.txt").write_text(text)
    (new / "compare.json").write_text(json.dumps(out, indent=1) + "\n")


if __name__ == "__main__":
    main()
