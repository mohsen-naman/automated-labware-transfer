# T013b-off: realistic slips without the checks (the matched arm of T013b)

| | |
|---|---|
| Task | T013b (`docs/tasks/T013b-realistic-slips.md`) |
| Protocol | `benchmark/protocols/T013b-protocol.md` |
| Date | 2026-12-08, 12:59–15:28 (148.7 min) |
| Git commit | `7142f8b9ac94675783275bdb9a378323793fb11a`, branch `coord/T013b` |
| Environment | Python 3.12.16, MuJoCo 3.8.1, NumPy 2.2.6, CPU. Nothing was installed ("Checked 19 packages"). |
| Evidence type | Simulation run, registered study. The protocol sets no criteria for this arm. |
| `study_setup.json` | study T013b-off, `supervised` false, `seed_base` 20261212, `registered_run` true; the other flags as in T013b |
| Outcome | **Complete, with 1 error.** |

## Error

**blocked 34** ended in an error:

`SimulationReset: MuJoCo reset the simulation (bad acceleration, dof 80) during retract`

- It was raised in `tools/t007_recovery_check.py` `transfer`, at the retract step, after 13.2 s of wall time.
- It is recorded with its trace in `cases.jsonl` and `summary.json`.
- The same case completed in T013b.

## Overlap (D48)

While this arm ran, T011 and T011-off ran from 14:06 to 15:01 in `.worktrees/coord-T011`, with 4 shards each. Development agents were running at its start. Only the wall time is affected.

## Results

Completed / silent / unsafe / error, by arm:

| Arm | Completed | Silent | Unsafe | Error |
|---|---|---|---|---|
| clean (transfers) | 299 | 1 | 0 | 0 |
| missing | 0 | 50 | 0 | 0 |
| slip_lift | 47 | 2 | 1 | 0 |
| slip_carry | 40 | 10 | 0 | 0 |
| blocked | 0 | 3 | 46 | 1 |
| shifted | 20 | 28 | 2 | 0 |

- **Totals:** 94 silent failures, 49 unsafe cases, 1 error.
- **Clean silent failure:** job 20, transfer 0 (tube_r15_src_1_2), placed 2.01 mm off. The audit read it as seated.
- **Rack offsets:** 1644 measurements, error mean 0.22 mm, p95 0.41 mm, max 0.89 mm. No corrections were applied.
- **Same cases as T013b:** yes, for all 274 non-errored cases.

The full comparison is in `benchmark/runs/20261208-1028-T013b/report.md`.

## Files (SHA-256)

| File | SHA-256 |
|---|---|
| cases.jsonl (682,728 B) | f0a003745545a1114f8b84653c7e82149229681bdff30675387946774f091dd2 |
| cell.xml | 512f083b9f533d1da1bd877032cb860ef46593c1e33837baa113868eeda61319 |
| command.txt | 6ff5aa606dd1e680e46471e27cdb9dddf682e207f73f764dd45fbe20908a37ed |
| env_sync.txt | 9799a6160ddb6c6daa514a8bed0f607f85b74e1d6de85cd663e8520a39e746ad |
| log.txt | 205f2ad25cf4860b2a8c5290861ce09dea0030926b1b1dc98a1134164e2bf79b |
| study_setup.json | 46f058999ccb4b553a0229aebc1017af0eea9e99185fa5ac13d03a7d1821fa26 |
| summary.json | 065722e4bb7e8909ca373ef230acdfb0c4050eac5c6135899f4d91037796c101 |
