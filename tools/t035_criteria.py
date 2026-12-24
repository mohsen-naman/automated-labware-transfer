"""T035 criteria: read the summaries of tools/t035_check.py and tools/t035_browser.py and print PASS or FAIL per
criterion. Exit 0 only if every criterion passes.

  .venv/bin/python tools/t035_criteria.py <t035_check out dir> <t035_browser out dir> [--development]

R0 checks the run record: one commit, a clean tree, one seed base, the browser compared with this check run, every
scenario and session run, and (without --development) both runs official. The limits are the constants below.
Reads only the two summary.json files; runs nothing.
"""
import json
import sys
from pathlib import Path

# ---- limits ----------------------------------------------------------------------------------------------------
SCENARIOS = ("S1", "S2", "R1", "R2", "S3", "S4", "S5", "S6", "S6b")           # the scripted check's scenarios
RUNNER_SCENARIOS = ("S1", "S2", "S3", "S4", "S5", "S6", "S6b")               # through the runner (with a report)
SESSIONS = ("S1", "S2", "S3", "S4", "S5", "S6", "S6b")                       # browser sessions
REGRESSION = {"regression_S1_R1": 24, "regression_S2_R2": 12}               # pair -> transfers, identical
TUBE_SEEN_MIN_POINTS = 15        # O5: the corner camera sees a held tube at this many depth points or more
SWAP_LIMIT_MM = 1.0              # O6: each swapped-in rack found within this distance of its true centre
SWAP_LIMIT_DEG = 0.5             # O6: ... and this angle of its true turn
SWAP_RACKS = 2                   # O6: both racks of the S6b swap
BROWSER_CHECKS = ("ran", "fit", "taps", "targets", "dialogs_fit", "dialog_live", "time_left", "big_view",
                  "message_in_full", "history", "downloads", "same_as_check", "words")


def load(d):
    p = Path(d) / "summary.json"
    if not p.exists():
        sys.exit(f"no summary.json in {d}")
    return json.loads(p.read_text())


def checks_pass(sc, names):
    """Problems of the named checks of one scenario (missing checks count as failed)."""
    out = []
    for c in names:
        ch = (sc.get("checks") or {}).get(c)
        if ch is None:
            out.append(f"check {c} missing")
        elif not ch["pass"]:
            out.extend(f"{c}: {x}" for x in ch["problems"][:3])
    return out


def main():
    args = sys.argv[1:]
    dev = "--development" in args
    args = [a for a in args if a != "--development"]
    if len(args) != 2:
        sys.exit(__doc__)
    check_dir, browser_dir = (Path(a).resolve() for a in args)
    ck, br = load(check_dir), load(browser_dir)
    scen, ses = ck.get("scenarios", {}), br.get("sessions", {})
    verdicts = []

    def verdict(code, name, problems):
        verdicts.append((code, name, not problems, problems))

    # R0 the run record
    p = []
    rc, rb = ck.get("run", {}), br.get("run", {})
    if not rc.get("commit") or rc.get("commit") != rb.get("commit"):
        p.append(f"commits differ or missing: check {rc.get('commit')}, browser {rb.get('commit')}")
    for nm, r in (("check", rc), ("browser", rb)):
        if r.get("dirty") is not False:
            p.append(f"{nm}: the tree was not clean ({r.get('dirty_files')})")
        if not dev and r.get("official") is not True:
            p.append(f"{nm}: not an official run")
    if ck.get("seed_base") != br.get("seed_base"):
        p.append(f"seed bases differ: {ck.get('seed_base')} and {br.get('seed_base')}")
    if br.get("compare") != str(check_dir):
        p.append(f"the browser run compared with {br.get('compare')}, not {check_dir}")
    p += [f"scenario {n} not run" for n in SCENARIOS if n not in scen]
    p += [f"session {n} not run" for n in SESSIONS if n not in ses]
    verdict("R0", "run record", p)

    # O1 truth
    p = []
    for n in RUNNER_SCENARIOS:
        sc = scen.get(n, {})
        if sc.get("error"):
            p.append(f"{n}: {sc['error']}")
        p += [f"{n} {x}" for x in checks_pass(sc, ("truth", "report_fields", "contact"))]
    verdict("O1", "truth: results, final slots, nothing lost, repeated, misplaced or doubled, nothing else moved", p)

    # O2 messages
    p = []
    for n in RUNNER_SCENARIOS:
        p += [f"{n} {x}" for x in checks_pass(scen.get(n, {}), ("messages", "expected"))]
    verdict("O2", "messages: every message matches its cause", p)

    # O3 clock
    p = []
    for n in RUNNER_SCENARIOS:
        sc = scen.get(n, {})
        p += [f"{n} {x}" for x in checks_pass(sc, ("clock",))]
        c = sc.get("clock") or {}
        if c and abs(c["job_s"] - c["working_s"] - c["waited_s"]) > 0.002:
            p.append(f"{n}: job {c['job_s']} != working {c['working_s']} + waited {c['waited_s']}")
    verdict("O3", "clock: Finished - Started = working + waited", p)

    # O4 regression
    p = []
    for k, n in REGRESSION.items():
        r = ck.get(k)
        if not r:
            p.append(f"{k} missing")
        elif not r["identical"] or r["transfers"] != n:
            p.append(f"{k}: identical {r['identical']} over {r['transfers']} transfers {r['differences'][:3]}")
    verdict("O4", "regression: S1 = R1 and S2 = R2, identical", p)

    # O5 held tube (S4)
    p = []
    sc = scen.get("S4", {})
    p += checks_pass(sc, ("held_tube",))
    h = sc.get("held_tube") or {}
    chk, k, lim = h.get("checks") or [], h.get("checks_before_removal"), h.get("gap_limit_mm")
    if h.get("camera_min_points") != TUBE_SEEN_MIN_POINTS:
        p.append(f"the runner's camera limit {h.get('camera_min_points')} is not {TUBE_SEEN_MIN_POINTS}")
    if not chk or k is None or lim is None or k < 1 or k >= len(chk):
        p.append(f"no early refusal followed by a confirmation: {len(chk)} checks, {k} before the removal")
    else:
        for c in chk[:k]:
            if c["empty"] or c["gap_mm"] < lim or c["camera_points_after"] < TUBE_SEEN_MIN_POINTS:
                p.append(f"tube still held but not refused by the opening and the camera: {c}")
        for c in chk[k:]:
            if not (c["empty"] and c["gap_mm"] < lim and c["camera_saw_tube_before"]
                    and c["camera_points_after"] < TUBE_SEEN_MIN_POINTS):
                p.append(f"tube out but not confirmed empty by the opening and the camera: {c}")
    verdict("O5", "held tube (S4): early Tube removed refused; empty confirmed only after removal", p)

    # O6 rack swap (S6b)
    p = []
    sc = scen.get("S6b", {})
    p += checks_pass(sc, ("rack_swap",))
    racks = (sc.get("rack_swap") or {}).get("racks") or []
    if len(racks) != SWAP_RACKS:
        p.append(f"{len(racks)} racks found, not {SWAP_RACKS}")
    for r in racks:
        if r["error_mm"] > SWAP_LIMIT_MM or r["error_deg"] > SWAP_LIMIT_DEG:
            p.append(f"{r['rack']}: {r['error_mm']} mm / {r['error_deg']} deg")
    s = sc.get("summary") or {}
    if not s or s.get("moved") != s.get("planned"):
        p.append(f"moved {s.get('moved')} of {s.get('planned')}")
    verdict("O6", f"rack swap (S6b): both racks within {SWAP_LIMIT_MM} mm and {SWAP_LIMIT_DEG} deg, every tube placed",
            p)

    # O7 browser
    p = []
    for n in SESSIONS:
        se = ses.get(n)
        if se is None:
            continue
        if se.get("same_as_check") is not True:
            p.append(f"{n}: robot record not the same as the scripted check's")
        p += [f"{n} {x}" for x in checks_pass(se, BROWSER_CHECKS)]
    for n in RUNNER_SCENARIOS:                          # the report files of the scripted check
        p += [f"{n} report files {x}" for x in checks_pass(scen.get(n, {}), ("words",))]
    verdict("O7", "browser: sessions match, taps land, dialogs fit, downloads 200, no banned or code words", p)

    print(f"check {check_dir}\nbrowser {browser_dir}\ncommit {rc.get('commit')}  seed base {ck.get('seed_base')}"
          f"  official {rc.get('official')}/{rb.get('official')}{'  (development verdict)' if dev else ''}")
    for code, name, ok, probs in verdicts:
        print(f"{code} {'PASS' if ok else 'FAIL'}  {name}")
        for x in probs[:6]:
            print(f"      {x}")
    allok = all(v[2] for v in verdicts)
    print("ALL PASS" if allok else "NOT ALL PASS")
    sys.exit(0 if allok else 1)


if __name__ == "__main__":
    main()
