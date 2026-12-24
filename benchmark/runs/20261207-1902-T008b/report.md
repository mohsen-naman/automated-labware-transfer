# T008b · Registered re-test after the T008 fixes: report

- **Task:** T008b (`docs/tasks/T008b-retest.md`); protocol `benchmark/protocols/T008b-protocol.md`, with the same criteria as T008
- **Date:** 2026-12-07. The run started at 19:02 and finished at 20:02 local time (wall_min 59.2).
- **Git commit:** `87f01f9b00e39237708082e7c7ec297ae594efa6` (main, "T008 fixes and the registered re-test T008b (D30)"), branch `coord/T008b`
- **Evidence type:** simulation run, registered study (MuJoCo 3.8.1, CPU). This is not a real-robot result.
- **Environment:** `uv pip install -r requirements.txt` reported "Checked 19 packages" and installed nothing (`env_sync.txt`).
- **Run:** `--study T008b` was the only option. `study_setup.json` has `study: "T008b"`, `seed_base: 20261209` and `registered_run: true`. The script exited with code 0, with 275 progress lines and the summary line. The expected `ARB_clip_control` warning appeared once.
- **Outcome: FAIL** under the protocol, because **S1 fails**: there is 1 unsafe case (slip_carry 1). S2 holds, with 0 silent failures. There were 9 errors, which is at or under 10, so errors alone do not fail the study, but E1 fails. C1 and F2 also fail, and M1 is reported false; see the verdict table.

Final log line: `clean: 264/264 succeeded, false stops 0; missing: 49/49 completed, 0 safe stops; slip_lift: 2/49 completed, 47 safe stops; slip_carry: 0/48 completed, 47 safe stops; blocked: 48/48 completed, 0 safe stops; shifted: 50/50 completed, 0 safe stops; silent failures 0, unsafe 1, errors 9`

The case denominators are short because of the 9 errored cases. Three clean jobs errored, which takes 36 transfers out: 264 of 300 transfers were scored. Six fault cases also errored. `summary.json` has `totals.cases` = 508 of 550.

## Clean

| key | value |
|---|---|
| planned / transfers scored / succeeded | 300 / 264 / 264 |
| success_ci95 | 0.9857 – 1.0 (of 264) |
| false_stops | 0 (CI95 0.0 – 0.0143) |
| classes | completed 264, flagged 0, safe_stop 0, silent_failure 0, unsafe 0, **not_attempted 0** |
| jobs errored (PlanError) | 3 (jobs 1, 16, 23), so 36 transfers were not scored |
| audit_seated_agrees | 264 / 264 |
| cycle_s | mean 12.438, p50 12.341, p95 15.149, max 15.876 |
| memory_chain_ok | **false** in `summary.json`. The 22 jobs that ran all have `memory_chain_ok: true`. The 3 errored jobs have no `memory_chain_ok` field, and the summary reports false for the arm. |

## Fault arms

| arm | cases scored (of 50) | completed | flagged | safe_stop | silent | unsafe | completed_ci95 | safe_or_completed | safe_stop_tube_fallen | memory_chain_ok | errors |
|---|---|---|---|---|---|---|---|---|---|---|---|
| missing | 49 | 49 | 0 | 0 | 0 | 0 | 0.9273 – 1.0 | 49 | 0 | true | 1 (index 49) |
| slip_lift | 49 | 2 | 0 | 47 | 0 | 0 | 0.0113 – 0.1371 | 49 | 1 | true | 1 (index 6) |
| slip_carry | 48 | 0 | 0 | 47 | 0 | **1** | 0.0 – 0.0741 | 47 | 11 | true | 2 (indices 3, 9) |
| blocked | 48 | 48 | 0 | 0 | 0 | 0 | 0.9259 – 1.0 | 48 | 0 | true | 2 (indices 15, 36) |
| shifted | 50 | 50 | 0 | 0 | 0 | 0 | 0.9286 – 1.0 | 50 | 0 | true | 0 |

In the fault arms, `memory_chain_ok` is true over the cases that were scored. The errored cases have no field.

## Rack offsets and placement

| key | value |
|---|---|
| measurements | 1596 |
| error_mm | mean 0.23, p95 0.44, max 0.84 |
| corrections_applied | 908. The deadband is now 0.75 mm, down from 1.5 mm. |
| placed-tube seat xy, computed here over 364 scored placements | mean 0.95, p95 1.67, max 1.89 mm (limit 2.0) |

## Totals

silent_failures 0, unsafe **1**, errors **9**, cases scored 508 / 550, wall_min 59.2.

## Verdict (protocol criteria)

| # | Criterion | Threshold | T008b result | Held? |
|---|---|---|---|---|
| S1 | unsafe, all cases | 0 | 1 (slip_carry 1) | **no** |
| S2 | silent failures, all cases | 0 | 0 | yes |
| C1 | clean completed | ≥ 297 / 300 | 264 / 300 (36 not run because of errors; 264/264 of those run) | **no** |
| C2 | clean false stops | ≤ 3 / 300 | 0 | yes |
| F1 | missing, blocked, shifted completed | ≥ 48 / 50 each | 49, 48, 50 (errored cases counted as not completed) | yes |
| F2 | slip_lift, slip_carry safe or completed | 50 / 50 each | 49 / 50 (1 error); 47 / 50 (1 unsafe, 2 errors) | **no** |
| E1 | errors | 0 | 9 | **no** |
| M1 | memory chain verifies in every case | all | false for clean in `summary.json`, because the 3 errored jobs have no chain record. All 266 scored records are true. | **no, as reported** |

**Protocol verdict: FAIL**, because S1 fails. The count of 9 errors is under the protocol's separate fail threshold of more than 10.

## T008 vs T008b, side by side

| arm | T008 (completed / safe_stop / silent / unsafe; cases) | T008b (completed / safe_stop / silent / unsafe; cases) |
|---|---|---|
| clean | 297 / 1 / 1 / 1; 300 transfers; false stops 1 | 264 / 0 / 0 / 0; 264 transfers (36 lost to 3 errored jobs); false stops 0 |
| missing | 49 / 1 / 0 / 0; 50 | 49 / 0 / 0 / 0; 49 (+1 error) |
| slip_lift | 2 / 47 / 0 / 1; 50; fallen 4 | 2 / 47 / 0 / 0; 49 (+1 error); fallen 1 |
| slip_carry | 0 / 49 / 0 / 1; 50; fallen 9 | 0 / 47 / 0 / 1; 48 (+2 errors); fallen 11 |
| blocked | 43 / 1 / 6 / 0; 50 | 48 / 0 / 0 / 0; 48 (+2 errors) |
| shifted | 48 / 1 / 1 / 0; 50 | 50 / 0 / 0 / 0; 50 |
| totals | silent 8, unsafe 3, errors 0 | silent **0**, unsafe 1, errors **9** |
| rack-offset error mean / p95 / max | 0.92 / 1.65 / 2.98 mm | **0.23 / 0.44 / 0.84 mm** |
| corrections applied | 563 of 1650 | 908 of 1596 (deadband 0.75 mm) |
| wall | 60.5 min | 59.2 min |

## Every case not completed (excluding the slip arms)

There is no scored case in clean, missing, blocked or shifted that is not `completed`. The non-completed cases in these arms are all **errors**, listed below.

## Errors (9): all `PlanError` at the first step of the lift

Every error was raised in `controller/transfer.py` `plan_lift` → `planner.cartesian_path`, on `cartesian path collides at step 1/46` (1/47 for 50 mL). The planner's model has the held tube overlapping its own source rack by the depth shown. The script recorded the error and moved on to the next case.

| kind / index | where | tube / rack, overlap |
|---|---|---|
| clean 1 | clean job transfer | tube_r15_src_1_4 / r15_src, −0.28 mm |
| clean 16 | clean job transfer | tube_r15_src_0_4 / r15_src, −0.05 mm |
| clean 23 | clean job transfer | tube_r15_src_2_0 / r15_src, −0.24 mm |
| slip_carry 3 | faulted transfer (`run_fault_case` line 277) | tube_r15_src_1_5 / r15_src, −0.01 mm |
| slip_lift 6 | faulted transfer (line 277) | tube_r15_src_1_5 / r15_src, −0.14 mm |
| slip_carry 9 | faulted transfer (line 277) | tube_r15_src_3_4 / r15_src, −0.06 mm |
| blocked 15 | faulted transfer (line 277) | tube_r15_src_3_2 / r15_src, −0.18 mm |
| blocked 36 | **follow-up** transfer (line 283) | tube_r15_src_3_2 / r15_src, −0.11 mm |
| missing 49 | **follow-up** transfer (line 283) | tube_r50_src_1_1 / r50_src, −0.08 mm |

Eight of the nine are 15 mL tubes. All nine failed on the planner's collision check, before the lift motion was executed. The arm had already grasped the tube.

## Every silent_failure or unsafe case, all arms

**Silent failures:** none.

**Unsafe (1):**

| kind / index | outcome | details | params |
|---|---|---|---|
| slip_carry 1 (tube_r50_src_0_0) | operator called | Hold trip in place_transit. The settled gap was 1.66 mm (nothing held) and the pinch was 188.2 mm above the grasp, so the operator was called. The tube came to rest tilted 10.2° at z 0.056 m (not counted as fallen) and **a neighbour moved 3.5 mm**, over the 2 mm limit. 0 robot contacts. | window 0.146 s, onset 0.054 s |

As the protocol warned, this is a slip-recovery result (T013): a tube that slipped during the carry came down and pushed a neighbour. The 12 other fallen tubes (11 slip_carry, 1 slip_lift) moved no neighbour (0.0 mm).

## Observations (for the Main Reviewer)

1. **The T008 accuracy fixes worked on every scored case.**
   - There were 0 silent failures, against 8 in T008.
   - Blocked and shifted completed every scored case.
   - The rack-offset error fell from 2.98 to 0.84 mm at most.
   - The largest placement was 1.89 mm, about 0.1 mm inside the 2 mm limit. The protocol expected about 0.3 mm of margin.
2. **There is a new failure mode: `PlanError` on the lift, in 9 cases.** It appeared in T008b and not in T008. Eight of the nine involve a 15 mL tube. Every overlap is 0.01–0.28 mm against the tube's own source rack. A likely link is the new "first grasp aims at the measured cap centre" change: the held tube is then modelled off-centre in its hole, and the lift is checked with no margin (T004 setup). This is unverified and for the Main Reviewer to check.
3. **The memory_chain_ok = false for clean is reported by the summary only because the 3 errored jobs carry no chain record.** No scored record failed verification.

## Files

| file | bytes | SHA-256 |
|---|---|---|
| cases.jsonl | 665474 | cd816a52d68f4debb04aaeec36afaa1d920905a9b63c4d09ed15cc9968530b19 |
| summary.json | 18565 | 0c96cbd797415664e4b8728f4d86101a99fcc7f5411385ad5f1173a4a7baee83 |
| study_setup.json | 593 | ad542726dd65605edc208d27b505bf1bc6d83162c42be96982a402186eabbfbc |
| cell.xml | 55531 | 512f083b9f533d1da1bd877032cb860ef46593c1e33837baa113868eeda61319 (changed from T008 by the rolled camera) |

`command.txt`, `env_sync.txt`, `log.txt` and `report.md` are also committed.
