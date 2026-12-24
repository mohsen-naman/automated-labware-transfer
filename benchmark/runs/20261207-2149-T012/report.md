# T012: the T008c cases with the supervisor off

- **Task:** T012 (`docs/tasks/T012-without-supervisor.md`), protocol `benchmark/protocols/T012-protocol.md`
- **Date:** 2026-12-07 21:49 to 2026-12-08 00:20 (study wall time 150.5 min), then the compare step
- **Git commit:** `ab9fa6b4a26e010c72a5cf9d735206cae2629638` (branch `coord/T012`, the commit the owner named). `main` has since moved to `fee5ea6`; this run did not use that commit.
- **Environment:** Python 3.12.16, MuJoCo 3.8.1, NumPy 2.2.6, on CPU; `env_sync.txt` reports "Checked 19 packages", so nothing was installed
- **Evidence type:** simulation run (scripted CPU simulation), unsupervised arm. The supervised arm is T008c (`benchmark/runs/20261207-2034-T008c`), with the same seed base, 20261210.
- **Outcome: pass.** V1, V2 and V3 all hold.

## Validity checks

| Check | Result |
|---|---|
| V1: same cases | Held. `t012_compare.py` printed "pairs 275, same cases: yes". The 275 pairs are the 25 clean jobs and the 250 fault cases, which make up the 550 scored cases (300 clean transfers and 250 faults). |
| V2: errors ≤ 10, all reported | Held. 0 errors in both arms (`errors off 0 on 0`). |
| V3: `study_setup.json` | Held. It records `study: T012`, `supervised: false`, `registered_run: true` and `seed_base: 20261210`. |

The log has 275 progress lines, the summary line, and the expected MuJoCo warning `ARB_clip_control unavailable…`, which is not an error.

## Comparison (from `comparison.md`)

| Arm | Cases | Without the supervisor: completed / silent failure / unsafe | With the supervisor: completed / safe stop / silent failure / unsafe | Rescued | Made safe |
|---|---|---|---|---|---|
| clean | 300 | 300 / 0 / 0 | 300 / 0 / 0 / 0 | — | — |
| missing | 50 | 0 / 50 / 0 | 50 / 0 / 0 / 0 | 50 | 0 |
| slip_lift | 50 | 3 / 47 / 0 | 2 / 48 / 0 / 0 | 2 | 45 |
| slip_carry | 50 | 0 / 50 / 0 | 0 / 50 / 0 / 0 | 0 | 50 |
| blocked | 50 | 0 / 1 / 49 | 50 / 0 / 0 / 0 | 50 | 0 |
| shifted | 50 | 19 / 29 / 2 | 50 / 0 / 0 / 0 | 31 | 0 |

## Results by arm

| Arm | off_checks_would_act | Rescued | Made safe | Worse with the supervisor |
|---|---|---|---|---|
| clean | 0 / 300 | — | — | none |
| missing | 50 / 50 | 50 | 0 | none |
| slip_lift | 50 / 50 | 2 | 45 | none (`worse_with_supervisor` is empty) |
| slip_carry | 50 / 50 | 0 | 50 | none |
| blocked | 50 / 50 | 50 | 0 | none |
| shifted | 10 / 50 | 31 | 0 | none |

Totals without the supervisor: 550 cases, 177 silent failures, 51 unsafe cases, 0 errors.

## Clean transfers without the supervisor

- **Completed:** 300/300 (95% CI 0.9874 to 1.0), with 0 false stops.
- **Placement error (seat xy):** mean 0.943 mm, p95 1.480 mm, worst 1.780 mm. The seat z error ranges from −0.51 to about −0.60 mm, the same in every transfer.
- **Cycle time:** mean 12.63 s, p50 12.41 s, p95 15.57 s, max 15.91 s. T008c's figures were 12.63, 12.405, 15.57 and 15.911 s.
- **Audit:** the seated audit agrees with truth in 297 of 300 transfers; in T008c it agreed in 300.
- **Memory chain:** verifies in the clean jobs and in every fault arm.
- **Rack offsets:** 1650 measurements, error mean 0.23 mm, p95 0.44 mm, max 0.74 mm. No corrections were applied, as expected with the supervisor off.

## Errors

None.

## Expectations (not criteria)

- **E1:** largely met. Without the supervisor, every missing and slip_carry case ends in a silent failure, as do 47 of 50 slip_lift cases. Blocked gives 49 unsafe and 1 silent failure. Shifted gives 19 completed, 29 silent failures and 2 unsafe.
- **E2:** met. The clean completion rate and cycle times are identical to T008c's.
- **E3:** met for four of the five fault arms: the checks would act in 50/50 missing, slip_lift, slip_carry and blocked cases. In shifted they would act in only 10/50, yet the supervised arm rescued all 50. That suggests the rack-offset correction, not the checks, does that work.

## Unexpected

1. **slip_lift cases 4, 17 and 21** complete without the supervisor but end in a safe stop with it. `t012_compare.py` does not list them as "worse with the supervisor", presumably because it treats a safe stop as acceptable. In the other direction, cases 27 and 41 are silent failures without the supervisor and complete with it.
2. **Wall time** was 150.5 min, against 59.6 min for T008c with the same case count. No other heavy work was started by the Coordinator in that time.
3. **The audit** agrees with truth in 297/300 clean transfers here, against 300/300 in T008c. All 300 transfers still completed.

## Files (SHA-256)

| File | SHA-256 |
|---|---|
| cases.jsonl (672,221 B) | ffa4dc38415e2f582261441cdeeefa8da98d9af04318367f15181cedb1530aac |
| cell.xml | 512f083b9f533d1da1bd877032cb860ef46593c1e33837baa113868eeda61319 |
| command.txt | 95abf1f21947199e7046b31cd7b4d2fc84f14b70b094f620b821721c12848bbe |
| compare_log.txt | 8a66ee7349c314b4c05773da5ab76f6c6b7ab9eb0be8309df0c6b62a4cc1e911 |
| comparison.json | 6b310263d38e49f936b88d0996379f53bf7fc02f6b255622aed4539987432c8d |
| comparison.md | a6e42b62f616ea1bfc946f5a5b5ee262feff47a4f7d9971f543be6d33ae3a98c |
| env_sync.txt | 1332c79f8677b0c2d93c0a35bec57d919d6db73dcb61036c2917cb347f7ff4bd |
| log.txt | 52c409309fb7dfac999d797e59394b45c36dbc792b4c7df339517a02d2d39f58 |
| study_setup.json | a743bf66b2c1225fdd66a879080f8c542f0e25ceb9b0cfb959b4423a89838771 |
| summary.json | efb3a03d548c90653fcb666bcb34b5bf470b10f7bf268a4f57ed12de2710a084 |
