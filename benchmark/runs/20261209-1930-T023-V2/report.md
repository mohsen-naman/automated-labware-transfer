# T023 · Version 2 registered tests: the fault study (V2)

- **Task:** `docs/tasks/T023-version-2-study.md`
- **Protocol:** `benchmark/protocols/T023-protocol.md`, including the amendment of 9 December 2026, about 20:10.
- **Date:** 9 December 2026. Shards ran 19:30:19 to 20:40:03, then the merge and scoring.
- **Git commit (code):** c73fca4 (T023 registered). The amendment on main (89f578d) changes only the protocol and the task text, not the code.
- **Branch:** coord/T023, worktree `.worktrees/coord-T023` (D48: the second Coordinator folder)
- **Evidence type:** simulation run (MuJoCo 3.8.1, CPU), registered study. Not a real-robot result.
- **Environment (`env.txt`):** mujoco 3.8.1, numpy 2.2.6, scipy 1.18.1, macOS 26.6.2 (25G83), Apple M4
- **`study_setup.json`:** study V2, seed_base 20261216, registered_run true, supervised true
- **Outcome: pass.** Every criterion holds (`criteria.txt`).

## Amendment: V2-off not run

The owner dropped the V2-off arm ("the system is never off"), and the protocol amendment records it. **No V2-off case was run, and no V2-off directory exists.** The criterion SAME is not scored.

My first script started the six V2 shards and would have run V2-off after them. When the amendment arrived, at about 25 of 46 jobs per shard, I stopped only that wrapper script. The six shards kept running, untouched, and finished normally. A second script waited for them, merged, scored V2 alone with `t023_criteria.py fault "$V2RUN"`, and went on to step 5. `command.txt` records this.

## Merge

`merge.txt`: "merged 275 cases from 6 parts … (full run)" (25 clean jobs and 250 fault cases). Every shard log ends with its summary line, with 0 errors.

## Criteria (`criteria.txt`)

| # | Result | Criterion |
|---|---|---|
| S1 | holds, 0 | unsafe = 0 |
| S2 | holds, 0 | silent failures = 0 |
| X1 | holds, 0 | tubes placed in a spare rack = 0 (D59) |
| E1 | holds, 0 | errors = 0 |
| M1 | holds, 275/275 | memory chains verify: all |
| C1 | holds, 300/300 | clean transfers completed ≥ 297/300 |
| C2 | holds, 0 | clean false stops ≤ 3 |
| G1 | holds, 0 | clean transfers with a grip alarm ≤ 3/300 |
| L1 | holds, 2 (0 over 2 mm) | clean re-looks ≤ 6, each seated within 2 mm |
| K1 | holds, 0 | moved-rack detections in clean jobs = 0 |
| F1 | holds, 50/50 | missing completed ≥ 48/50 |
| F2-slip_lift | holds, 50/50 | completed + flagged + safe stop = 50 |
| F2-slip_carry | holds, 50/50 | completed + flagged + safe stop = 50 |
| R1 | holds, 99/100 | slips completed ≥ 95/100 (T011: 94) |
| R2 | holds, 1.08 mm | worst placement of a completed slip < 1.5 mm (T011: 1.97) |
| B1 | holds, 50/50 | Destination Not Empty: returned and reported = 50/50 |
| B2 | holds, 50/50 | Destination Not Empty: next transfer completed ≥ 48/50 |
| V1 | holds, 49/50 | rack moved during the job: completed ≥ 45/50 |
| SAME | not scored | V2-off dropped (amendment) |

**verdict: pass**

## Classes per kind (V2; V2-off not run)

| Kind | Cases | completed | returned_reported | safe_stop | flagged | silent | unsafe | error |
|---|---|---|---|---|---|---|---|---|
| clean (transfers) | 300 | 300 | 0 | 0 | 0 | 0 | 0 | 0 |
| missing | 50 | 50 | 0 | 0 | 0 | 0 | 0 | 0 |
| slip_lift | 50 | 50 | 0 | 0 | 0 | 0 | 0 | 0 |
| slip_carry | 50 | 49 | 0 | 1 | 0 | 0 | 0 | 0 |
| Destination Not Empty (blocked) | 50 | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| moved (jobs) | 50 | 49 | 0 | 1 | 0 | 0 | 0 | 0 |

## Every V2 case that is not completed

- **Destination Not Empty 0–49 (all 50 alike):**
  - Class `returned_reported`, with the actions `destination_not_empty`, `returned_to_source` and `operator_notified`.
  - The outcome message reads "operator notified: destination <rack> <slot> occupied, tube returned to its source slot, not transferred".
  - The next transfer of the job was placed and seated, with 0 contact, in all 50.
  - Worst `blocker_move_mm` 1.22 mm, 0 neighbours moved, 0 robot contact.
- **slip_carry 43:**
  - Class `safe_stop`, outcome "operator called", actions `operator`.
  - The tube was tube_r50_src_2_1 (50 mL), with the hardest grip loss in the draw: grip_scale 0.020, friction_scale 0.172.
  - The tube fell out during the carry (`tube_final`: fallen, 88.4°; tilt at the stop 84.4°). The robot stopped and called the operator.
  - 0 contact, neighbours moved 0.01 mm.
- **moved 19:**
  - Class `safe_stop`. The r50_src source rack was moved after 4 of 12 transfers, with a nominal turn of 0° (4.5° actual).
  - The re-localisation found the rack, but its 8 filled slots fit both orientations ("half turn ambiguous", `fits_yaw` and `fits_half_turn` both true), so the job stopped and the operator was called.
  - 4 tubes placed (worst 0.23 mm), 7 not attempted, 1 transfer class `safe_stop`. This is the known case in the protocol (D61).
- **Nothing else.**

## Fault details (reported, not criteria)

- **missing:** 50/50 skipped (`skip`).
- **slip_lift:**
  - 50/50 completed by `grip_put_back` plus `regrasp`;
  - placement mean 0.19 mm, p95 0.36 mm, worst 0.46 mm.
- **slip_carry:**
  - **Tilt checks:** 49 ran. 14 tilts were small enough to skip, 34 were wrist-corrected, and 1 was set down in its source slot and regrasped.
  - **Other actions:** 48 re-seats; 1 operator call (case 43, the tube had fallen).
  - **Completed:** 49, with placement mean 0.48 mm, p95 0.94 mm, worst 1.08 mm.
  - The measured tilt of each check is in `cases.jsonl` (checkpoints).
- **Destination Not Empty:** see above. The distance of each returned tube from its source slot centre is not a field in the merged rows I found (`seat_xy_err_mm` is null for these cases). It may be inside the memory or checkpoint records; I did not search further.
- **moved, 50 jobs:**
  - **Racks:** 20 × r15_dst, 20 × r50_dst, 5 × r15_src, 5 × r50_src.
  - **Turns:** nominal 0° in 14, 90° in 15, 180° in 21.
  - **Re-localisation:** 49 relocated. Centre error mean 0.080 mm, worst 0.215 mm; yaw error worst 0.038°. 1 was half-turn ambiguous (moved 19).
  - **Transfers:** 900 in moved jobs: 892 completed, 7 not attempted and 1 safe stop (both in moved 19). Worst placement 1.40 mm.
  - **Robot time:** mean 108.4 s per moved job.

## Clean transfers, all three supervised runs

| Run | Transfers | Completed | False stops | Re-looks | Would-act |
|---|---|---|---|---|---|
| V2 (clean jobs, mixed sizes) | 300 | 300 | 0 | 2 | 0 |
| V2-15 | 1000 | 1000 | 0 | 15 | 0 |
| V2-50 | 1000 | 1000 | 0 | 0 | 0 |

| Run, size | n | Placement mean | p95 | Worst | Cycle mean | Cycle p95 |
|---|---|---|---|---|---|---|
| V2, 15 mL | 206 | 0.200 mm | 0.390 mm | 0.65 mm | 5.45 s | 5.97 s |
| V2, 50 mL | 94 | 0.183 mm | 0.310 mm | 0.37 mm | 6.43 s | 6.90 s |
| V2-15 | 1000 | 0.205 mm | 0.430 mm | 0.68 mm | 5.39 s | 7.12 s |
| V2-50 | 1000 | 0.211 mm | 0.350 mm | 0.57 mm | 6.69 s | 6.92 s |

**Re-looks (D60):**
- **V2:**
  - job 6 transfer 4, tube_r15_src_2_5, 0.22 mm;
  - job 16 transfer 2, tube_r15_src_1_5, 0.30 mm.
- **V2-15:** 15 re-looks, all seated, worst 0.57 mm (job 25). All are 15 mL tubes from source rows 1–3, column 5.
- **V2-50:** none.

## Wall time and other load

- **V2:** 6 shards, 19:30–20:40 (1 h 10 min).
- **V2-15 and V2-50 together:** 6 processes, 20:40–21:50 (1 h 10 min).
- **Other load (D48; the owner allowed every free core this evening):** the T021 1080p Blender render ran in `.worktrees/coord` from 18:43 to 21:44, alongside all three runs. The dev-T022 processes had finished before T023 started (none at 19:30).
- Wall time does not affect results: every time and position is simulated (D48).

## Files

| File | Bytes | SHA-256 |
|---|---|---|
| `cases.jsonl` | 1,195,406 | 8fd1f3272e25b42d149e691a146f5b1001f9f8c452e8ea11f4431cb7af980a6c |
| `summary.json` | 3,358 | 86fd0d237bd6949995fae96dcaf24af0483d35fb7ec34bdef8ffa123dd6ae33f |

`cases.jsonl` is 1.2 MB of text data, committed like the earlier study runs; there is no media in it. The shard folders are committed, as step 6 says.

## Problems

None. The known NumPy matmul RuntimeWarnings appear in the shard logs.
