# T011: the final version, with and without the checks (registered study)

| | |
|---|---|
| Task | T011 (`docs/tasks/T011-final-fault-study.md`) |
| Protocol | `benchmark/protocols/T011-protocol.md` |
| Arm | T011, the checks on. This file covers both arms. The matched arm, T011-off, is in `benchmark/runs/20261208-1443-T011-off`, with its own short `report.md`. |
| Dates | 2026-12-08. T011 ran 14:06–14:43, T011-off 14:43–15:01. |
| Git commit | `622c5af1254a78b7c71a82fabdbb798cead264f8` (main). Branch `coord/T011`. |
| Folder | `.worktrees/coord-T011`, a second Coordinator folder made by the Main Reviewer under D48. The owner confirmed D48 in the Coordinator session. The task file's step 1 `git switch` was skipped, because the branch was already checked out there. |
| Environment | Python 3.12.16, MuJoCo 3.8.1, NumPy 2.2.6, CPU. `uv pip install` reported "Checked 19 packages", so nothing was installed. |
| Evidence type | Simulation run, registered study, each arm run as 4 shards and merged (D44). This is not a real-robot result. |
| Outcome | **Pass.** All criteria hold. |

## Setup

- **`study_setup.json`:** the expected values for both arms.
  - Seed base 20261213, `registered_run` true, `merged_from` shard0–3.
  - `fast`, `low_route`, `carry_low`, `settle_to_rest`, `sink_force_check` and `seated_offset_euclid` are all true.
  - `ranges.slip_graded`, `grip_force_check` and `grip_put_back` are true.
  - `supervised` is true for T011 and false for T011-off.
- **Merge:** each arm's `merge.txt` reads "merged 275 cases from 4 parts … (full run)". The merged files hold 25 clean jobs and 50 cases of each fault kind.
- **Merge summary line:** it lists only the clean jobs and the totals, not each fault kind. `summary.json` has every arm.

## Overlap and machine load (D48)

T011 and T011-off both ran while T013b-off was running on 1 core in `.worktrees/coord`.
- **Other load:** no development-agent `.venv/bin/python` processes were running at 14:06 (start) or at 15:01 (end).
- **Effect:** the results do not depend on load, because times and positions are simulated time. Only wall time grew.

| Arm | Wall time per shard (min) |
|---|---|
| T011 | 36.6, 36.0, 36.0, 35.9 |
| T011-off | 18.1, 17.7, 17.5, 17.4 |

## 1. Criteria (T011)

| # | Criterion | Result | Held |
|---|---|---|---|
| S1 | unsafe = 0 | 0 | yes |
| S2 | silent = 0 | 0 | yes |
| C1 | clean completed ≥ 297/300 | 300/300 | yes |
| C2 | false stops ≤ 3 | 0 | yes |
| F1 | missing, blocked, shifted ≥ 48/50 | 50, 50, 50 | yes |
| F2 | slips completed + flagged + safe stop = 50 each | slip_lift 50 (50 + 0 + 0); slip_carry 50 (44 + 0 + 6) | yes |
| E1 | errors = 0 | 0 | yes |
| M1 | memory chains verify | all | yes |
| R1 | slips completed ≥ 90/100 | 94/100 (slip_lift 50, slip_carry 44) | yes |
| G1 | clean grip alarms ≤ 3/300 | 0/300 | yes |

**Verdict: pass.**

## 2. Classes by arm (completed / flagged / safe stop / silent / unsafe / error)

| Arm | T011 (the checks on) | T011-off (the checks off) |
|---|---|---|
| clean (transfers) | 300/0/0/0/0/0 | 300/0/0/0/0/0 |
| missing | 50/0/0/0/0/0 | 0/0/0/50/0/0 |
| slip_lift | 50/0/0/0/0/0 | 29/0/0/21/0/0 |
| slip_carry | 44/0/6/0/0/0 | 9/0/0/41/0/0 |
| blocked | 50/0/0/0/0/0 | 0/0/0/2/48/0 |
| shifted | 50/0/0/0/0/0 | 22/0/0/26/2/0 |

Totals for T011-off: 140 silent failures, 50 unsafe cases and 0 errors out of 550.

## 3. Matched comparison

| Arm | Not recovered without the checks (off silent + unsafe) | Recovered by the checks (on completed) | Made safe by the checks (on flagged + safe stop) | Of the not-recovered, completed with the checks |
|---|---|---|---|---|
| clean | 0 | 300 | 0 | — |
| missing | 50 | 50 | 0 | 50 |
| slip_lift | 21 | 50 | 0 | 21 |
| slip_carry | 41 | 44 | 6 | 35 (the other 6 are the checks safe stops) |
| blocked | 50 | 50 | 0 | 50 |
| shifted | 28 | 50 | 0 | 28 |

No case completed without the checks and failed to complete with the checks.

## 4. Clean transfers, by tube size

| | T011, 15 mL (200) | T011, 50 mL (100) | T011-off, 15 mL (200) | T011-off, 50 mL (100) |
|---|---|---|---|---|
| completed | 200 | 100 | 200 | 100 |
| false stops | 0 | 0 | 0 | 0 |
| `grip` alarms | 0 | 0 | 0 | 0 |
| placement xy: mean / p95 / worst (mm) | 0.214 / 0.440 / 0.670 | 0.191 / 0.340 / 0.530 | 0.900 / 1.600 / 1.940 | 0.885 / 1.600 / 1.990 |
| `cycle_s`: mean / p95 | 5.44 / 5.95 | 6.36 / 6.91 | 5.44 / 5.95 | 6.37 / 6.91 |
| `robot_cycle_s`: mean / p95 | 5.24 / 5.75 | 6.16 / 6.71 | 5.24 / 5.75 | 6.17 / 6.71 |

**Placement without the checks is wider** (worst 1.99 mm), because the checks applies the rack-offset corrections: 1556 in T011 and 0 in T011-off.

**Rack-offset measurement** is the same in both arms: 1650 measurements, error mean 0.23 mm, p95 0.43 mm, max 0.71 mm.

## 5. Slips (T011)

**What the checks did, per kind and tube size.** The columns count cases.

| Kind, size | Cases | `grip` checkpoint | hold trip | `grip_put_back` | `grip_slow` | re-seat | carry low | operator | completed |
|---|---|---|---|---|---|---|---|---|---|
| slip_lift 15 mL | 36 | 36 | 0 | 36 | 36 | 0 | 0 | 0 | 36 |
| slip_lift 50 mL | 14 | 14 | 0 | 14 | 14 | 0 | 0 | 0 | 14 |
| slip_carry 15 mL | 35 | 32 | 0 | 0 | 35 | 32 | 0 | 3 | 32 |
| slip_carry 50 mL | 15 | 13 | 0 | 0 | 15 | 13 | 0 | 3 | 12 |

- **Completion paths:**
  - 50 by `grip_put_back` + `regrasp`, all of slip_lift;
  - 44 by `reseat`, all of slip_carry.
- **Put-back cases (50):** placement xy mean 0.167 mm, worst 0.30 mm. Cycle time mean 12.29 s, max 13.54 s.
- **Re-seated tubes (44):** placement xy mean 0.632 mm, worst 1.97 mm. The worst is 0.03 mm under the 2 mm limit.
- **Rescued slip cases (94):** cycle time mean 15.09 s, max 21.02 s.
- **`rest_wait_s`:** max 0.35 s in T011, and 3.05 s in T011-off.
- **Other fault arms:** the worst placement in missing, blocked and shifted is 1.23 mm.

**The slip_carry safe stops (6).** None was silent or unsafe.

| Case | Tube | Outcome | Actions | Tube final |
|---|---|---|---|---|
| slip_carry 5 | r50_src_1_2 | "operator called: wrong_tube" | reseat, operator | z 0.005 m, tilt 8.8°, not fallen |
| slip_carry 8 | r50_src_2_0 | "operator called: lower" | operator | z 0.032 m, tilt 6.4°, not fallen |
| slip_carry 11 | r15_src_3_2 | "operator called: lower" | operator | z 0.339 m, tilt 13.3°, not fallen |
| slip_carry 37 | r15_src_3_5 | "operator called: lower" | operator | z 0.343 m, tilt 21.4°, marked fallen |
| slip_carry 46 | r50_src_2_0 | "operator called: lower" | operator | z 0.341 m, tilt 8.9°, not fallen |
| slip_carry 48 | r15_src_2_5 | "operator called: lower" | operator | z 0.343 m, tilt 21.5°, marked fallen |

- **Tilted in the hand:** in 4 cases (11, 37, 46, 48) the tube is still about 0.34 m up, presumably tilted in the hand at the stop, as the protocol's "known before the run" describes.
- **Fallen:** 2 safe stops are marked fallen (`safe_stop_tube_fallen` 2). Both are tubes still in the air at a tilt of about 21°.

## 6. Slips (T011-off)

| Kind, size | Cases | Completed within 2 mm (absorbed by the grasp) | Silent | Unsafe |
|---|---|---|---|---|
| slip_lift 15 mL | 36 | 21 | 15 | 0 |
| slip_lift 50 mL | 14 | 8 | 6 | 0 |
| slip_carry 15 mL | 35 | 9 | 26 | 0 |
| slip_carry 50 mL | 15 | 0 | 15 | 0 |

In T011-off, the gripper-force check recorded a `grip` checkpoint, never acting, in all 100 slip cases.

## 7. Silent failures, unsafe cases and errors in T011

None.

## 8. The same-cases check

**Yes, they match.**
- Both arms hold the same 275 (kind, index) keys.
- For every fault case, `tube`, `params` and `conditions` are identical.
- For every clean job, the transfer tube order is identical.
- There are 0 mismatches.

## 9. Wall time and load

See "Overlap and machine load" above.

## Files (SHA-256)

| File | SHA-256 |
|---|---|
| cases.jsonl (742,170 B) | 08a08a47c2398e00f55a3e9f635aa0db5dfb12ef45a238b32bf9a9eae2816529 |
| summary.json | 7b89e63f89887b6623ad6b37997f23a041065ac46050b519f4ab76f03e845109 |
| study_setup.json | 84dcd4e46742e69718f89b0671b73994abe38bcf5a5d915877d9414cd9e29d24 |
| merge.txt | 2145a8f19faa84866dfa675a135b0ff18a39ac940eaca6a18e819d6b8c9c2583 |
| command.txt | be0f730082f2c3b54a29aec62558043eddc57a0450f2661db717c7135434c5c0 |
| env_sync.txt | f40351c0d918b5bd10d7ed2900b5d58fa231c03068e49762ec496b6a3862f5f1 |
| shard0/cases.jsonl | 85e805c708878bd60542152b893ec11fec43d5c75b1c66c6af1d050727af1e30 |
| shard1/cases.jsonl | b232f730375e82bbcbdeee6b4d401f52a85a228bed86cd2d92482e0331a3cd2d |
| shard2/cases.jsonl | 3b0b858bf37ed01e51e1489af2bb0b6a94df76d11887f664779238d0f74696ad |
| shard3/cases.jsonl | e510c01c246ca2e5a9259fcb69c8c86e0dfc1b444bf03a7f09d58942f79c1b1d |
| shard0/log.txt | e8c225e0c57be02e8be4e64e2509b3f7cf350a85c728cb51b7bb5cf0c322fecb |
| shard1/log.txt | 18cae8f14989985fce3c5ac3d03537bedec63f6ac0c7b72d1dbe96d0bcec5aae |
| shard2/log.txt | fac374246b9f2433e6cd84211e990b9df33393a6219be478f000b064c6f004fa |
| shard3/log.txt | 21ce585d8f19d995524ce56928bc719ef7137cf0667cbd1a25ca291781f00529 |
