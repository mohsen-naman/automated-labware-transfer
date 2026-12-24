# T039f: cryovial on the cross-table layout, T034 step 12 code

- Task: `docs/tasks/T039f-cryovial-crosstable-step12.md`, protocol `benchmark/protocols/T039-protocol.md` Addenda T039e and T039f
- Date: 14 December 2026, 14:32 to 15:36 (`start_end.txt`)
- Code: main 14401e4 (`env.txt`), branch `coord/T039f`; `--layout default`, cryo2, 1000 clean transfers, seed base 40000000
- Evidence type: simulation runs
- **Outcome: pass.** C1–C4 hold with 0 operator calls.

| | Result | Criterion |
|---|---|---|
| C1 placed correctly | **1000 / 1000**, all seen seated by the after-place look (1000 "placed with correction") | pass |
| C2 operator calls / gate trips | 0 / 0 | pass |
| C3 robot contact / non-pad contact / neighbours > 2 mm | 0 / 0 / 0 (worst neighbour move 0.33 mm) | pass |
| C4 creep, worst ≤ 1.5 mm | mean 0.815, p95 0.871, worst **1.002 mm** | pass |
| Placement error | mean 0.189, p95 0.44, worst 1.03 mm | |
| Seat height error | mean −0.591, range −0.63 to −0.53 mm | |
| Tilt worst | 0.64° | |
| `cycle_s` / `robot_cycle_s` mean | 7.369 s / 7.169 s | |
| Re-seats | 0 (no recovery actions) | |
| Second looks | 100: one at the start of each job, at the destination rack; 0 during transfers | |
| D96 in-hole acceptances | **0**: no `D96:` reason appears in any record | |
| Accepted vial outside C1 limits | 0 | |
| Errors | 0 | |

## Notes

- Creep is higher than T039e's: mean 0.815 mm against 0.220 mm. Its spread is narrow (0.712 to 1.002 mm), and the worst is lower than T039e's 1.493 mm.
- The only warning in the log is MuJoCo's "ARB_clip_control unavailable … depth accuracy will be limited". The vision RuntimeWarnings that T039e showed do not appear.

## Files

- Committed: `clean_cryo2/{jobs.jsonl,summary.json,setup.json}`, `clean_cryo2.log`, `env.txt`, `command.txt`, `start_end.txt`.
- Not committed: `clean_cryo2/cell.xml`, 49673 bytes, SHA-256 `1ace42660ea4b4707815fb37862405624fb4f62ebb602f4a454c347c5acb0001`, identical to T039e's.
- `jobs.jsonl` is 1962366 bytes.
