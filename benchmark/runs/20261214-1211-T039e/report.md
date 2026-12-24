# T039e: cryovial rerun on the cross-table layout (T034 step 11 code)

- Task: `docs/tasks/T039e-cryovial-crosstable-rerun.md`, protocol `benchmark/protocols/T039-protocol.md` Addendum T039e
- Date: 14 December 2026, 12:11 to 13:07 (`start_end.txt`)
- Code: main a45fdf1 (`env.txt`), branch `coord/T039e`; `--layout default`, one maths thread per process
- Evidence type: simulation runs
- **Outcome: fail.** C1 999/1000 and C2 1 operator call. C3, C4 and F1–F3 hold. By D97 the page cannot show the cryovial cross-table figures.

## Part C, clean: cryo2, 1000 transfers, seed base 39800000

| | Result | Criterion |
|---|---|---|
| C1 placed correctly | **999 / 1000**, all 999 seen seated by the after-place look | fail |
| C2 operator calls / gate trips | **1** / 0 | fail |
| C3 robot contact / non-pad contact / neighbours > 2 mm | 0 / 0 / 0 (worst neighbour move 0.33 mm) | pass |
| C4 creep, worst ≤ 1.5 mm | mean 0.220, p95 0.344, worst **1.493 mm** | pass (margin 0.007 mm) |
| Placement error (999 placed) | mean 0.189, p95 0.44, worst 1.02 mm | |
| Seat height error | mean −0.591, range −0.63 to −0.51 mm | |
| Tilt worst (placed) | 0.77° | |
| `cycle_s` / `robot_cycle_s` mean | 7.367 s / 7.167 s | |
| Re-seats | 0 | |
| Second looks | 101: one at the start of each of the 101 jobs, all at the destination rack `c2_dst`; 0 during transfers (`relooks` 0) | |
| D96 in-hole acceptances | **0**: no `D96:` reason appears in any record | |
| Accepted vial outside C1 limits | 0 | |

**The failure:** job 80, transfer 5, `tube_c2_src_2_0`, full (fill 1.0).
- The after-place look found it `not_seated`, and the system called the operator with "item leaning 10.8 deg, out of its hole (not re-seated)". This is not silent.
- Ground truth: tilt 19.15°.
- This transfer also has the run's worst creep, 1.493 mm, nearly all in x (1.46 mm). The creep was already 1.31 mm at the start of the carry (`place_transit`), so it happened during the lift.
- After the call, job 80 stopped at 6 transfers. The tool still reached 1000 transfers over 101 jobs.
- No robot contact, non-pad contact or neighbour movement.

The other 999 transfers were 989 "placed with correction" and 10 "placed".

## Part F, faults: cryo2, 10 cases per kind, seed base 39900000

| Kind | Cases | Detected | Silent | Unsafe | Recovered | Made safe | Operator calls |
|---|---|---|---|---|---|---|---|
| missing | 10 | 10 | 0 | 0 | 10 (source empty, skipped) | 0 | 0 |
| blocked | 10 | 10 | 0 | 0 | 10 (returned and reported) | 0 | 10 notifications* |
| moved | 10 | 10 | 0 | 0 | 10 (completed, worst seat 0.86 mm) | 0 | 0 |

\* **Blocked:** in every case the operator was told "destination c2_dst [r, c] occupied, tube returned to its source slot, not transferred". No automatic recovery was possible because the destination slot was occupied. `operator_calls` in the summary is empty, and all are classed `returned_reported`.

- No vials on the floor or knocked down, 0 errors.
- F1: pass. F2: pass. F3: pass.

## Unexpected

- `faults_cryo2.log` has RuntimeWarnings from `supervisor/vision.py:55` and `:308`: overflow, divide by zero and invalid values in matrix multiplication. All 30 cases still completed and classified.
- Both logs have "WARNING: ARB_clip_control unavailable while mjDEPTH_ZEROFAR requested, depth accuracy will be limited".

## Files

- Committed: `clean_cryo2/{jobs.jsonl,summary.json,setup.json}`, `faults_cryo2/{cases.jsonl,summary.json,setup.json}`, logs, `env.txt`, `command.txt`, `start_end.txt`.
- Not committed: `cell.xml` (clean and faults are identical), 49673 bytes, SHA-256 `1ace42660ea4b4707815fb37862405624fb4f62ebb602f4a454c347c5acb0001`.
- `clean_cryo2/jobs.jsonl` is 1747092 bytes.
