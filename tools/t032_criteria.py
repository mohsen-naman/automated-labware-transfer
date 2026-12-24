"""T032 official check: verdicts per criterion (C1-C7) for the simulated Intel RealSense D455 (docs/T032-d455-model.md).

Usage:
  .venv/bin/python tools/t032_criteria.py <check dir A> <check dir B> (--replay-log FILE | --run-replay DIR)

  <check dir A>   output of a full run of tools/t032_camera_check.py (not --quick, all parts), seeds given there
  <check dir B>   output of a second run of tools/t032_camera_check.py with the same --seed and --other-seed (at least
                  the reproducible part: --only reproducible); C1 compares the frame hashes of A and B
  --replay-log    the log of `tools/t014_render_compare.py <dir> --clips <REPLAY_CLIPS> --check-only`, run with the D455
                  flags off (their defaults in sim/cell_config.py)
  --run-replay    run that replay check here, into DIR, and read its log

Writes <check dir A>/criteria.json and prints one verdict per criterion. Speed is reported, not judged.
The limits below are those registered in the protocol (set by the Main Reviewer); change them only with the protocol.
"""
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

# ---- limits (registered in the protocol) ----------------------------------------------------------------------------
C2_RMS_RATIO = (0.90, 1.10)      # measured single-frame RMS / the model's RMS, per height class, both cameras 1280x720
C2_CLASSES = ("table", "rack_grid", "cap_tops")
C2_CAMERAS = {"d455": "d455_overhead", "d455 corner": "d455_corner"}   # noise-check labels at 1280 x 720
C2_MIN_SEEDS = 8                 # seeds pooled in those entries (camera check --noise-seeds); T036 protocol, docs §15
C3_RMS_OF_DISTANCE = 0.02        # measured RMS at the table <= 2 % of its distance ([DS] Table 4-15)
C3_TEMPORAL_OF_DISTANCE = 0.01   # measured temporal noise at the table <= 1 % of its distance ([DS] Table 4-15)
C4_SHARE_TOL = 0.05              # |measured - expected| share of missing depth, per surface class and camera
C5_CAPTURE_TOL_S = 0.001         # every capture within this of its schedule (physics step 1 ms)
C5_LATENCY_TOL_S = 1e-9          # latency exact
C6_TOL = 1e-9                    # from_mount against the simulator camera: position (m) and rotation matrix entries
C7_MATCHED = "5/5 replays matched their records"
REPLAY_CLIPS = "v2_missing,v2_slip_lift,v2_slip_carry,v2_moved,v2_dne"
CHECK_FRAMES_MIN = 30            # a full camera check has at least this many noise frames


def verdict(ok, detail):
    return {"pass": bool(ok), "detail": detail}


def c1(a, b):
    ra, rb = a.get("reproducible"), b.get("reproducible")
    if not ra or not rb:
        return verdict(False, "reproducible part missing in A or B")
    same_seeds = (ra["seed"], ra["other_seed"]) == (rb["seed"], rb["other_seed"])
    same_hashes = ra["hashes"] == rb["hashes"] and ra["other_seed_hashes"] == rb["other_seed_hashes"]
    differs = ra["other_seed_differs"] and not set(ra["hashes"]["d455_overhead"]) & set(
        ra["other_seed_hashes"]["d455_overhead"])
    ok = same_seeds and same_hashes and ra["same_seed_same_frames"] and rb["same_seed_same_frames"] and differs
    return verdict(ok, {"seed": ra["seed"], "other_seed": ra["other_seed"], "same_seeds_in_A_and_B": same_seeds,
                        "hashes_equal_A_B": same_hashes, "frames_per_camera": ra["frames"],
                        "same_seed_same_frames_within_A": ra["same_seed_same_frames"],
                        "same_seed_same_frames_within_B": rb["same_seed_same_frames"],
                        "other_seed_differs": differs})


def c2(a):
    rows, ok = {}, True
    for label, cam in C2_CAMERAS.items():
        res = a["noise"].get(label)
        if res is None or tuple(res["size"]) != (1280, 720):
            rows[cam], ok = "missing", False
            continue
        n_seeds = len(res.get("seeds", [None]))
        if n_seeds < C2_MIN_SEEDS:
            rows[cam], ok = f"{n_seeds} seed(s) pooled, fewer than C2_MIN_SEEDS = {C2_MIN_SEEDS}", False
            continue
        for k in C2_CLASSES:
            r = res.get(k, {})
            x = r.get("rms_over_model")
            good = x is not None and C2_RMS_RATIO[0] <= x <= C2_RMS_RATIO[1]
            ok &= good
            rows[f"{cam} {k}"] = {"rms_over_model": x, "pixels": r.get("pixels"), "seeds": n_seeds,
                                  "rms_mm": r.get("rms_mm"), "rms_model_mm": r.get("rms_model_mm"), "pass": good}
    return verdict(ok, rows)


def c3(a):
    rows, ok = {}, True
    for label, cam in C2_CAMERAS.items():
        r = (a["noise"].get(label) or {}).get("table", {})
        if "rms_mm" not in r or r.get("temporal_sd_mm") is None:
            rows[cam], ok = "missing", False
            continue
        rms_f = r["rms_mm"] / 1000 / r["z_m"]
        tmp_f = r["temporal_sd_mm"] / 1000 / r["z_m"]
        good = rms_f <= C3_RMS_OF_DISTANCE and tmp_f <= C3_TEMPORAL_OF_DISTANCE
        ok &= good
        rows[cam] = {"z_m": r["z_m"], "rms_mm": r["rms_mm"], "rms_of_distance_pct": round(100 * rms_f, 3),
                     "temporal_sd_mm": r["temporal_sd_mm"], "temporal_of_distance_pct": round(100 * tmp_f, 3),
                     "pass": good}
    return verdict(ok, rows)


def c4(a):
    rows, ok = {}, True
    for cam, res in a["missing"].items():
        for k, r in res.items():
            if not isinstance(r, dict) or "expected_share" not in r or k == "all":
                continue
            diff = r["no_depth_share"] - r["expected_share"]
            good = abs(diff) <= C4_SHARE_TOL
            ok &= good
            rows[f"{cam} {k}"] = {"pixels": r["pixels"], "measured": r["no_depth_share"],
                                  "expected": r["expected_share"], "diff": round(diff, 4), "pass": good}
    if not rows:
        return verdict(False, "no expected shares in the missing part")
    return verdict(ok, rows)


def c5(a):
    t = a["timing"]
    rows, ok = {}, bool(t.get("delivered_in_order"))
    for cam, r in t.items():
        if not isinstance(r, dict):
            continue
        lo, hi = r["capture_minus_schedule_ms"]
        good = (r["seq_contiguous"] and r["frames"] == r["expected_frames"]
                and -1e-6 <= lo and hi / 1000 <= C5_CAPTURE_TOL_S
                and r["latency_max_err_s"] <= C5_LATENCY_TOL_S and r["noise"] == "d455")
        ok &= good
        rows[cam] = {"frames": r["frames"], "expected_frames": r["expected_frames"], "seq_contiguous": r["seq_contiguous"],
                     "capture_minus_schedule_ms": r["capture_minus_schedule_ms"],
                     "latency_ms": r["latency_ms"], "latency_spec_ms": r["latency_spec_ms"],
                     "latency_max_err_s": r["latency_max_err_s"], "noise": r["noise"], "pass": good}
    rows["delivered_in_order"] = t.get("delivered_in_order")
    return verdict(ok, rows)


def c6(a):
    rows, ok = {}, True
    for k, r in a["calibration"].items():
        if not isinstance(r, dict):
            continue
        good = r["pos_err_m"] <= C6_TOL and r["rot_err"] <= C6_TOL
        ok &= good
        rows[k] = {"pos_err_m": r["pos_err_m"], "rot_err": r["rot_err"], "pass": good}
    return verdict(ok and bool(rows), rows)


def c7(log_text, flags_off):
    matched = C7_MATCHED in log_text
    line = next((ln for ln in log_text.splitlines() if "replays matched" in ln), None)
    return verdict(matched and flags_off, {"line": line, "d455_flags_off_by_default": flags_off,
                                           "clips": REPLAY_CLIPS})


def main():
    args = sys.argv[1:]

    def opt(flag):
        if flag in args:
            k = args.index(flag)
            v = args[k + 1]
            del args[k:k + 2]
            return v
        return None
    replay_log, run_replay = opt("--replay-log"), opt("--run-replay")
    if len(args) != 2 or (replay_log is None) == (run_replay is None):
        sys.exit(__doc__)
    dir_a, dir_b = Path(args[0]), Path(args[1])
    a = json.loads((dir_a / "camera_check.json").read_text())
    b = json.loads((dir_b / "camera_check.json").read_text())

    # The D455 flags' defaults, read in a fresh process (the replay check builds the cell with them).
    flags = subprocess.run([sys.executable, "-c", "import sys; sys.path.insert(0, 'sim'); import cell_config as c; "
                            "print(c.D455_OVERHEAD_ENABLED, c.D455_CORNER_ENABLED)"], cwd=ROOT, capture_output=True,
                           text=True).stdout.split()
    flags_off = flags == ["False", "False"]
    if run_replay is not None:
        out = Path(run_replay)
        out.mkdir(parents=True, exist_ok=True)
        cmd = [sys.executable, str(ROOT / "tools" / "t014_render_compare.py"), str(out), "--clips", REPLAY_CLIPS,
               "--check-only"]
        p = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True)
        log_text = p.stdout + p.stderr
        (out / "replay_check.log").write_text(" ".join(cmd) + "\n" + log_text)
        replay_src = str(out / "replay_check.log")
    else:
        log_text = Path(replay_log).read_text()
        replay_src = replay_log

    full = (not a.get("quick") and a.get("only") is None and a.get("frames", 0) >= CHECK_FRAMES_MIN)
    res = {"task": "T032 criteria", "check_A": str(dir_a), "check_B": str(dir_b), "replay_log": replay_src,
           "check_A_full_run": full, "seed": a.get("seed"), "other_seed": a.get("other_seed"),
           "git_commit_A": a.get("git_commit"), "git_dirty_A": a.get("git_dirty"),
           "git_commit_B": b.get("git_commit"),
           "limits": {"C2_RMS_RATIO": C2_RMS_RATIO, "C2_MIN_SEEDS": C2_MIN_SEEDS, "C3_RMS_OF_DISTANCE": C3_RMS_OF_DISTANCE,
                      "C3_TEMPORAL_OF_DISTANCE": C3_TEMPORAL_OF_DISTANCE, "C4_SHARE_TOL": C4_SHARE_TOL,
                      "C5_CAPTURE_TOL_S": C5_CAPTURE_TOL_S, "C5_LATENCY_TOL_S": C5_LATENCY_TOL_S, "C6_TOL": C6_TOL,
                      "C7_MATCHED": C7_MATCHED},
           "criteria": {}}
    checks = (("C1 reproducible", lambda: c1(a, b)), ("C2 noise", lambda: c2(a)), ("C3 within spec", lambda: c3(a)),
              ("C4 missing depth", lambda: c4(a)), ("C5 timing", lambda: c5(a)), ("C6 calibration", lambda: c6(a)),
              ("C7 regression", lambda: c7(log_text, flags_off)))
    for name, fn in checks:
        try:
            res["criteria"][name] = fn()
        except (KeyError, TypeError, ValueError) as e:      # a part missing from the check output
            res["criteria"][name] = verdict(False, f"cannot judge: {type(e).__name__}: {e}")
    if not full:
        res["note"] = "check A is not a full run (--quick, --only or fewer frames): verdicts are not official"
    res["speed_reported_not_judged"] = a.get("cost")
    res["all_pass"] = full and all(v["pass"] for v in res["criteria"].values())
    (dir_a / "criteria.json").write_text(json.dumps(res, indent=1))

    print(f"T032 criteria: check A {dir_a} (seed {a.get('seed')}, other seed {a.get('other_seed')}, "
          f"commit {str(a.get('git_commit'))[:7]}{' dirty' if a.get('git_dirty') else ''}), check B {dir_b}")
    if not full:
        print("NOTE:", res["note"])
    for name, v in res["criteria"].items():
        print(f"\n{name}: {'PASS' if v['pass'] else 'FAIL'}")
        det = v["detail"]
        if isinstance(det, dict):
            for k, x in det.items():
                print(f"  {k}: {json.dumps(x)}")
        else:
            print(f"  {det}")
    cost = a.get("cost") or {}
    print("\nspeed (reported, not judged; wall time on this machine):")
    for k, x in cost.items():
        if k != "machine":
            print(f"  {k}: {json.dumps(x)}")
    if "machine" in cost:
        print(f"  load average: {cost['machine'].get('load_average')}")
    print(f"\nALL PASS: {res['all_pass']}   written {dir_a / 'criteria.json'}")
    return 0 if res["all_pass"] else 1


if __name__ == "__main__":
    sys.exit(main())
