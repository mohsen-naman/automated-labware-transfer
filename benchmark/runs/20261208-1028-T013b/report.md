# T013b: realistic slips, with and without the checks (registered study)

| | |
|---|---|
| Task | T013b (`docs/tasks/T013b-realistic-slips.md`) |
| Protocol | `benchmark/protocols/T013b-protocol.md` |
| Arms | T013b (the checks on): this run. T013b-off (the checks off): `benchmark/runs/20261208-1259-T013b-off`, with its own short `report.md`. This report covers both arms. |
| Dates | 2026-12-08. T013b ran 10:28–12:59 (wall time 150.3 min); T013b-off ran 12:59–15:28 (148.7 min). |
| Git commit | `7142f8b9ac94675783275bdb9a378323793fb11a` (main), branch `coord/T013b` |
| Environment | Python 3.12.16, MuJoCo 3.8.1, NumPy 2.2.6, CPU. `env_sync.txt` reads "Checked 19 packages": nothing was installed. |
| Evidence type | Simulation run, registered study. This is not a real-robot result. |
| Outcome | **fail.** S1 fails with 1 unsafe case, slip_lift 6. F2 fails on the same case. Every other criterion holds. |

## Setup

`study_setup.json` holds the expected values in both arms:
- `seed_base` 20261212 and `registered_run` true;
- `low_route`, `seated_offset_euclid`, `sink_force_check`, `carry_low` and `settle_to_rest` true;
- `ranges.slip_graded` true, with `slip_friction_range` [0.1, 0.5], `slip_grip_range` [0.02, 0.2] and `grip_force_check` true;
- `supervised` true in T013b and false in T013b-off.

One difference: `reseat_aim_max_mm` is 6.0 in T013b and null in T013b-off. A re-seat aim matters only when the checks acts.

**Logs:**
- T013b: 275 progress lines, the summary line, and the expected `ARB_clip_control` warning.
- T013b-off: the same, with 1 errored case.

## Machine load (D48 and other work)

**During T013b:**
- background development agents used about 4 cores, one more than the 3 the task allows;
- at 10:39 these were 3 × `t009_dataset.py` and 1 × `t008_study.py` (dev-T011);
- at 13:00 they were `t009_train.py` (about 1.4 cores) and a dev-T011 `override_run.py`;
- load average was 6–9.

**During T013b-off:**
- the two T011 arms ran in parallel from 14:06 to 15:01, with 4 shards each, in `.worktrees/coord-T011`, under D48 (confirmed by the owner);
- the development agents above were running at its start.

**Effect:** results do not depend on load, because times and positions are simulated time. Only wall time grew: 150 min against the expected 80–100.

## 1. Criteria (T013b)

| # | Criterion | Result | Held |
|---|---|---|---|
| S1 | unsafe = 0 | **1** (slip_lift 6) | **no** |
| S2 | silent = 0 | 0 | yes |
| C1 | clean ≥ 297/300 | 300/300 | yes |
| C2 | false stops ≤ 3 | 0 | yes |
| F1 | missing, blocked, shifted ≥ 48/50 | 50, 50, 50 | yes |
| F2 | slips completed + flagged + safe stop = 50 each | slip_lift **49**, slip_carry 50 | **no** |
| E1 | errors = 0 | 0 | yes |
| M1 | memory chains verify | all | yes |
| R1 | slips completed ≥ 90/100 | 99/100 (slip_lift 49, slip_carry 50) | yes |
| G1 | clean grip alarms ≤ 3/300 | 0/300 | yes |

**Verdict: fail**, because S1 fails.

## 2. Classes by arm

Each cell gives completed / flagged / safe stop / silent / unsafe / error.

| Arm | T013b (the checks on) | T013b-off (the checks off) |
|---|---|---|
| clean (transfers) | 300/0/0/0/0/0 | 299/0/0/1/0/0 |
| missing | 50/0/0/0/0/0 | 0/0/0/50/0/0 |
| slip_lift | 49/0/0/0/1/0 | 47/0/0/2/1/0 |
| slip_carry | 50/0/0/0/0/0 | 40/0/0/10/0/0 |
| blocked | 50/0/0/0/0/0 | 0/0/0/3/46/**1** |
| shifted | 50/0/0/0/0/0 | 20/0/0/28/2/0 |

T013b-off totals: 549 scored cases, 94 silent, 49 unsafe, 1 error.

## 3. Matched comparison

| Arm | Not recovered without the checks (off silent + unsafe) | Recovered by the checks (on completed) | Made safe by the checks (on flagged + safe stop) | Of the not-recovered, completed with the checks |
|---|---|---|---|---|
| clean (transfers) | 1 | 300 | 0 | 1 |
| missing | 50 | 50 | 0 | 50 |
| slip_lift | 3 | 49 | 0 | 2 |
| slip_carry | 10 | 50 | 0 | 10 |
| blocked | 49 (+1 error) | 50 | 0 | 49 |
| shifted | 30 | 50 | 0 | 30 |

**Slip_lift 6** is unsafe in both arms. Without the checks, its neighbour moved 6.51 mm; with the checks, 6.80 mm.

**No case is worse with the checks.** Every case that completed without the checks also completed with the checks.

## 4. Slips (T013b)

| Kind, size | Cases | `grip` checkpoint | hold trip | re-seat | operator | completed |
|---|---|---|---|---|---|---|
| slip_lift 15 mL | 25 | 25 | 0 | 25 | 0 | 25 |
| slip_lift 50 mL | 25 | 24 | 2 | 24 | 1 | 24 |
| slip_carry 15 mL | 33 | 33 | 0 | 33 | 0 | 33 |
| slip_carry 50 mL | 17 | 17 | 0 | 17 | 0 | 17 |

- **Checkpoints:** 99 of 100 slip cases had a `grip` checkpoint. 2 had a hold trip: slip_lift 6, and the put-back case.
- **Completions:**
  - by grip re-seat (`reseat` only): 98;
  - by put-back + regrasp (+ re-seat): 1;
  - by carry low + re-seat: 0.
- **Completed per tube size:**
  - slip_lift: 25/25 (15 mL) and 24/25 (50 mL);
  - slip_carry: 33/33 (15 mL) and 17/17 (50 mL).

## 5. Slips (T013b-off)

| Kind, size | Cases | Completed within 2 mm (absorbed) | Silent | Unsafe |
|---|---|---|---|---|
| slip_lift 15 mL | 25 | 25 | 0 | 0 |
| slip_lift 50 mL | 25 | 22 | 2 | 1 (case 6) |
| slip_carry 15 mL | 33 | 27 | 6 | 0 |
| slip_carry 50 mL | 17 | 13 | 4 | 0 |

The force check recorded a `grip` checkpoint in all 100 slip cases. Without the checks it never acted.

## 6. Re-seated tubes

99 completed. Placement xy error: mean 0.441 mm, worst 1.78 mm.

## 7. Rescued slip cases

99 cases. Cycle time: mean 29.04 s, max 38.11 s.

## 8. `rest_wait_s`

Max 2.05 s in T013b, 3.05 s in T013b-off.

## 9. Clean transfers, both arms

| | T013b, 15 mL (212) | T013b, 50 mL (88) | T013b-off, 15 mL (212) | T013b-off, 50 mL (88) |
|---|---|---|---|---|
| completed | 212 | 88 | 211 | 88 |
| false stops | 0 | 0 | 0 | 0 |
| `grip` alarms | 0 | 0 | 0 | 0 |
| placement xy, mean / p95 / worst (mm) | 0.524 / 1.050 / 1.350 | 1.150 / 1.480 / 1.600 | 0.889 / 1.490 / 2.010 | 0.990 / 1.480 / 1.750 |
| `cycle_s`, mean / p95 | 13.76 / 14.93 | 16.09 / 17.37 | 13.76 / 14.93 | 16.09 / 17.37 |

**Both sizes together:**
- T013b: placement mean 0.708 mm, p95 1.400 mm, worst 1.600 mm; cycle mean 14.45 s, p95 17.11 s, max 17.62 s.
- T013b-off: the one clean silent failure is job 20, transfer 0, tube_r15_src_1_2. It was placed 2.01 mm off, `seated` false, but the audit read it as seated.

**Other measures (T013b):**
- Worst placement in missing, blocked and shifted: 1.63 mm.
- Rack offsets: 1650 measurements, error mean 0.22 mm, p95 0.41 mm, max 0.89 mm; 960 corrections applied.

## 10. Silent failures, unsafe cases and errors in T013b

**slip_lift 6, unsafe**
- Tube: tube_r50_src_1_2, 50 mL.
- Params: friction_scale 0.1888, grip_scale 0.0219, window 0.376 s, onset 0.298 s.
- Checkpoints: grasp_aim, pre_place, hold (phase `place_transit`), hold_response (gap 1.58 mm, pinch 0.1298 m above the grasp, action operator).
- There is **no `grip` checkpoint**. It is the only slip case without one.
- Outcome: "operator called", actions [operator].
- Result: neighbour moved 6.80 mm; robot contact steps 0; tube fallen (tilt 88.4°, z 0.014 m).

There were no silent failures and no errors.

## 11. The same-cases check

**Yes, for every case both arms ran.**
- The keys are identical: 275 (kind, index).
- In the clean jobs, the tube order is identical.
- In the fault cases, `tube`, `params` and `conditions` are identical.

One case has no T013b-off row to compare: **blocked 34**. In T013b-off it ended in an error, recorded with no tube or params:
`SimulationReset: MuJoCo reset the simulation (bad acceleration, dof 80) during retract`, in `t007_recovery_check.transfer`, after 13.2 s of wall time.

In T013b, the same case completed: tube_r15_src_1_5, blocker tube_r15_src_3_1.

## Files (SHA-256)

**T013b** (`benchmark/runs/20261208-1028-T013b`):

| File | SHA-256 |
|---|---|
| cases.jsonl (709,161 B) | 32bf62a19a81e71e74568c81e85143e6768464c1626cd984dc9b92e555d50aec |
| cell.xml | 512f083b9f533d1da1bd877032cb860ef46593c1e33837baa113868eeda61319 |
| command.txt | 5f70fdcad5df181859467e357ccc31911fe27594da31b47e89d8fbb276daae2b |
| env_sync.txt | 05dad55b441e33b361a01b66f804c54cd310b701dfde428b6a5bf1c0bc4bb62f |
| log.txt | f75fc2c1cbc861e85ade6d4847d5a35bc39acebec124b2d11d618266c1747bbc |
| study_setup.json | 3c637993d36ecf0b27777ede7ed309e1f42a49510aea558aa1fa559241486337 |
| summary.json | f46ccbcae51884ddcf78a143b9b7f53026a4d72ffd7786e8c4722b59094d27c7 |
