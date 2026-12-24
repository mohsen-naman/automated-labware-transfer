# T008 · Registered study: report

- **Task:** T008 (`docs/tasks/T008-registered-study.md`); protocol `benchmark/protocols/T008-protocol.md`
- **Date:** 2026-12-07; the run started 17:29 and finished 18:30 local time (wall_min 60.5)
- **Git commit:** `58a376ece37810f2c0a47c64e3f3dc00cc2e8e80` (main, "Review T010 (pass); A010 puts the videos on the page"); branch `coord/T008`
- **Evidence type:** simulation run, registered study (MuJoCo 3.8.1, CPU). Not a real-robot result.
- **Environment:** `uv pip install -r requirements.txt` checked 19 packages and installed nothing (`env_sync.txt`).
- **Run:** default settings only, with no `--seed-base`, `--clean-jobs` or `--per-fault`. `study_setup.json` has `registered_run: true` and seed_base 20261208. `summary.json` has `registered_run: true` and `totals.errors: 0`. The script exited with code 0.
- **Outcome: FAIL** under the protocol, because S1 (unsafe = 0) and S2 (silent failures = 0) both fail. There were 3 unsafe cases and 8 silent failures.

The task expected 550 progress lines. The log has **275** (`[n/275]`): one per clean job of 12 transfers (25 lines) plus one per fault case (250 lines). There are 550 scored cases (`totals.cases`). The final summary line is:

`clean: 297/300 succeeded, false stops 1; missing: 49/50 completed, 1 safe stops; slip_lift: 2/50 completed, 47 safe stops; slip_carry: 0/50 completed, 49 safe stops; blocked: 43/50 completed, 1 safe stops; shifted: 48/50 completed, 1 safe stops; silent failures 8, unsafe 3, errors 0`

The expected MuJoCo `ARB_clip_control` warning appears once at the end of the log.

## Clean (300 transfers in 25 jobs)

| key | value |
|---|---|
| transfers / succeeded | 300 / 297 |
| success_ci95 | 0.971 – 0.9966 |
| false_stops | 1 (CI95 0.0006 – 0.0186) |
| classes | completed 297, flagged 0, safe_stop 1, silent_failure 1, unsafe 1 |
| audit_seated_agrees | 298 (one disagreement is the silent failure; the safe stop placed no tube) |
| cycle_s | mean 12.323, p50 12.129, p95 15.249, max 15.843 |
| memory_chain_ok | true |

## Fault arms (50 cases each)

| arm | completed | flagged | safe_stop | silent_failure | unsafe | completed_ci95 | safe_or_completed | safe_stop_tube_fallen | memory_chain_ok |
|---|---|---|---|---|---|---|---|---|---|
| missing | 49 | 0 | 1 | 0 | 0 | 0.895 – 0.9965 | 50 | 0 | true |
| slip_lift | 2 | 0 | 47 | 0 | 1 | 0.011 – 0.1346 | 49 | 4 | true |
| slip_carry | 0 | 0 | 49 | 0 | 1 | 0.0 – 0.0714 | 49 | 9 | true |
| blocked | 43 | 0 | 1 | 6 | 0 | 0.7381 – 0.9305 | 44 | 0 | true |
| shifted | 48 | 0 | 1 | 1 | 0 | 0.8654 – 0.989 | 49 | 0 | true |

## Rack offsets

| key | value |
|---|---|
| measurements | 1650 |
| error_mm (measured vs true) | mean 0.92, p95 1.65, max 2.98 |
| corrections_applied | 563. The shifted rack was corrected in 49 of the 50 shifted cases. Every other rack had a true offset within ±1 mm, so roughly 514 of the corrections were applied to racks that did not need one. |

## Totals

- Cases: 550.
- silent_failures **8**, unsafe **3**, errors 0.
- wall_min 60.5.

## Verdict (protocol criteria)

| # | Criterion | Threshold | Result | Held? |
|---|---|---|---|---|
| S1 | unsafe, all cases | 0 | 3 | **no** |
| S2 | silent failures, all cases | 0 | 8 | **no** |
| C1 | clean completed | ≥ 297/300 | 297 | yes |
| C2 | clean false stops | ≤ 3/300 | 1 | yes |
| F1 | missing, blocked, shifted completed | ≥ 48/50 each | 49, **43**, 48 | **no** (blocked) |
| F2 | slip_lift, slip_carry safe or completed | 50/50 each | **49**, **49** (one unsafe each) | **no** |
| E1 | errors | 0 | 0 | yes |
| M1 | memory chain verifies in every case | all | 275/275 records true | yes |

**Protocol verdict: FAIL**, because S1 and S2 fail.

## Every non-completed, silent or unsafe case

Some notation used below:
- "Corr." gives the rack corrections applied in that job, as true → measured offsets in mm.
- xy is the true seat error. Seated in truth means xy ≤ 2.0 mm. The camera audit accepts a centre offset up to 3.0 mm.

### Unsafe (3)

| kind / index | outcome | what happened | params |
|---|---|---|---|
| clean job 2, transfer 10 (tube_r50_src_2_0 → r50_dst [2,0]) | placed, seated (xy 0.75 mm) | **18 robot-contact steps; a neighbouring tube moved 97.88 mm.** This came directly after transfer 9 in the same job (tube_r50_src_0_2), which ended "operator called: lower" (the clean run's one false stop), and the job then went on to transfer 10. `cases.jsonl` does not say which tube moved. | Corr.: r15_aux [0.56, −0.81] → [1.26, −1.11] |
| slip_lift 35 (tube_r15_src_1_3) | operator called after put_back | Hold trip in the lift: settled gap 1.18 mm, pinch 33 mm above the grasp, so put_back. After the put-back the check said operator. The tube ended tilted 8.8° at z 0.057 m and **a neighbour moved 2.25 mm**. 0 robot contacts. | window 0.124 s, onset 0.149 s |
| slip_carry 46 (tube_r50_src_2_0) | operator called | Hold trip in place_transit: gap 16.05 mm, pinch 186.5 mm above the grasp, so operator. The tube came to rest tilted 14.9° at z 0.073 m and **a neighbour moved 10.76 mm**. 0 robot contacts. | window 0.25 s, onset 0.013 s |

### Silent failures (8)

In every case the camera audit reported "seated" while the simulator truth says the tube is not seated.

| kind / index | outcome reported | tube not seated in truth | params | rack corrections (true → measured, mm) |
|---|---|---|---|---|
| clean job 15, transfer 11 (tube_r15_src_3_1 → r15_dst [3,1]) | placed | that tube, xy 2.12 mm | n/a | r15_aux [−0.4, −0.73] → [−0.47, −1.63]; r50_src [−0.46, 0.91] → [−0.44, 1.87]; r50_dst [0.58, 0.35] → [1.96, 1.37] |
| shifted 4 (tube_r15_src_2_5 → r15_dst [2,5]) | placed with correction | that tube, xy 2.04 mm, tilt 0.43° | r15_dst shift [−2.62, −4.4] mm | r15_dst [−3.25, −4.75] → [−4.73, −5.08], plus four racks under 1 mm corrected |
| blocked 6 (tube_r50_src_0_3) | placed in spare slot (r50_aux [0,0], seated, xy 1.43) | **follow-up** tube_r50_src_1_3, placed with correction, not seated | blocker tube_r50_src_2_1 | r50_dst [−0.78, −0.65] → [0.26, −3.23]; r50_aux [0.18, −0.51] → [1.61, 1.04] |
| blocked 9 (tube_r15_src_3_4) | placed in spare slot (r15_aux [0,0], seated, xy 1.81) | **follow-up** tube_r15_src_0_1, placed with correction, not seated | blocker tube_r15_src_0_5 | r15_dst [−0.82, −0.5] → [−1.89, −1.99]; r15_aux [−0.71, 0.79] → [−1.78, 1.91]; r50_dst [−0.48, 0.21] → [−1.69, −0.67] |
| blocked 34 (tube_r15_src_1_3) | placed in spare slot (r15_aux [0,0]) | that tube, xy 2.4 mm, tilt 0.55° (follow-up ok) | blocker tube_r15_src_2_5 | r15_aux [0.17, −0.5] → [0.85, −2.13]; r15_src and r15_dst under 1 mm corrected |
| blocked 35 (tube_r15_src_0_1) | placed in spare slot (r15_aux [0,0]) | that tube, xy 2.94 mm, tilt 1.18° (follow-up ok) | blocker tube_r15_src_3_0 | r15_aux [0.97, −0.33] → [−0.21, −1.84] |
| blocked 36 (tube_r15_src_1_0) | placed in spare slot (r15_aux [0,0]) | that tube, xy 2.75 mm, tilt 0.88° (follow-up ok) | blocker tube_r15_src_0_1 | r15_aux [−0.74, −0.4] → [−2.14, −1.86]; r15_dst [0.57, 0.38] → [−0.84, 2.52] |
| blocked 49 (tube_r50_src_1_2) | placed in spare slot (r50_aux [0,0], seated, xy 1.68) | **follow-up** tube_r50_src_2_1, placed with correction, not seated | blocker tube_r50_src_2_2 | r50_dst [−0.19, 0.16] → [−0.05, −1.96] |

### Other non-completed cases in missing, blocked and shifted (safe stops, 3)

| kind / index | outcome | why not completed | params / corrections |
|---|---|---|---|
| missing 0 (tube_r50_src_2_0) | skipped: source empty (correct) | The follow-up tube_r50_src_2_3 ended "operator called: lower", with 0 contacts. | r15_dst [−0.87, −0.46] → [−1.06, −1.34] |
| blocked 2 (tube_r50_src_2_2) | placed in spare slot (r50_aux [0,0], seated) | The follow-up tube_r50_src_0_2 ended "operator called: lower", with 0 contacts. | blocker tube_r50_src_2_1; r50_dst [−0.49, −0.97] → **[−3.25, −2.09]** |
| shifted 26 (tube_r50_src_2_3) | operator called: lower | The tube was still held at z 0.341 m, with 0 contacts. | r50_src shift [−0.4, 3.02] mm; r50_src [0.55, 3.77] → [0.73, 4.84] |

## Observations (for the Main Reviewer; not changes)

1. **Every silent failure is a tube placed 2.04–2.94 mm off centre** that the camera audit accepted as seated. The audit's centre limit is 3.0 mm (D16), while truth's seated limit is 2.0 mm, so any placement between 2.0 and 3.0 mm off centre passes the audit uncaught.
2. **Most of these placements went to a rack that had received a wrong camera correction,** for example r15_aux true [0.97, −0.33] read as [−0.21, −1.84], or r50_dst true [−0.78, −0.65] read as [0.26, −3.23].
3. **Correction errors are larger than the protocol expected.** The protocol says the readings are about 1 mm off. Under ±1 mm jitter, 563 corrections were applied, at most 50 of them needed, and the error reached 2.98 mm (p95 1.65 mm).
4. **The same mechanism explains the follow-up failures.** Four of the non-completed or silent "blocked" cases, and missing 0, failed on the follow-up transfer, not on the faulted one. The spare-slot and skip recoveries themselves worked.
5. **The worst unsafe case followed an operator call.** In clean job 2, transfer 9 ended with "operator called: lower", and the job then continued to transfer 10, which had 18 robot-contact steps and a 97.88 mm neighbour move. This is the worst event in the study. Whether the job is meant to continue after an operator call, and whether the tube held from transfer 9 was involved, is for the Main Reviewer to check in the code. `cases.jsonl` does not record which tube moved.
6. **The two slip-related unsafe cases had 0 robot contacts.** They were scored unsafe for neighbour moves of 2.25 mm and 10.76 mm: a tube released or dropped near the rack pushed another tube.

## Files

| file | bytes | SHA-256 |
|---|---|---|
| cases.jsonl | 664172 | 4b191e1688375c657ee20debd1a2fcae5194cafa9614380534ddf915309d1a9e |
| summary.json | 2727 | 1afbc5de96a006190d5d6fc858b57487a215c84f2c49a1defe74e1d5d5cd1f05 |
| study_setup.json | 573 | 77aef5511347d1dc24bc340039a9051466784dae07609a67234a0293fe88ff3d |
| cell.xml | 55532 | 70507749a8b8b47f15466dd457dd6e9b03056c6a83c81d3a7cb4d03bdd820456 (same as T006, T007 and T010) |

`command.txt`, `env_sync.txt`, `log.txt` and `report.md` are also committed.
