# T039h report: bottles on random layouts (T034 step 13 code)

- **Task:** T039h (`docs/tasks/T039h-bottles-random-layouts-step13.md`), protocol `benchmark/protocols/T039-protocol.md`, Addendum T039h
- **Run by:** ALT Coordinator B, `.worktrees/coord-b`, branch `coord/T039h`
- **Code:** main 1ce5e08
- **Started / ended:** 14 Dec 2026 15:52:57 / 16:35:17 CET
- **Evidence:** simulation runs, internal (D93). Seeds: clean 40300000, faults 40400000, `--layout random`.
- **Outcome: pass.** Both sizes hold C1–C4 and F1–F3. The one operator call, in a moved-rack fault case, is explained below (F3). R1 is not part of this task.

## Clean, C1–C4 (100 transfers per size)

| | bottle100 | bottle250 |
|---|---|---|
| C1 placed correctly (≤2.0 mm, seen seated) | 100/100 | 100/100 |
| C2 operator calls / gate trips | 0 / 0 | 0 / 0 |
| C3 robot contact / non-pad contact / neighbours >2 mm | 0 / 0 / 0 | 0 / 0 / 0 |
| C4 creep mean / p95 / worst (mm) | 0.488 / 0.952 / 1.387 | 0.532 / 0.942 / 1.152 |
| Placement error mean / p95 / worst (mm) | 0.436 / 0.91 / 1.32 | 0.534 / 1.01 / 1.26 |
| Mean `robot_cycle_s` | 9.133 | 10.106 |
| Re-seats | 2 (jobs 8, 14) | 4 (jobs 3, 4, 6, 9) |

All re-seats were seated after one re-seat. Seat height was within −0.66 to −0.55 mm, and tilt was 0°. bottle100's worst creep, 1.387 mm, is within the 1.5 mm limit.

## Faults, F1–F3 (10 cases per kind per size)

| Size | Kind | Silent | Unsafe | Recovered | Made safe | Operator calls |
|---|---|---|---|---|---|---|
| bottle100 | missing | 0 | 0 | 10 | 0 | 0 |
| bottle100 | blocked | 0 | 0 | 10 (returned and reported; 1 re-seat on return) | 0 | 0 |
| bottle100 | moved | 0 | 0 | 9 | 1 | 1 |
| bottle250 | missing | 0 | 0 | 10 | 0 | 0 |
| bottle250 | blocked | 0 | 0 | 10 (returned and reported) | 0 | 0 |
| bottle250 | moved | 0 | 0 | 10 | 0 | 0 |

There was no robot contact, no neighbour moved more than 2 mm, no tilt above 3°, and every returned item was seated. Worst seat error: bottle100 1.4 mm, bottle250 0.96 mm.

**Reason for the operator call (F3), bottle100, moved, case 8:** `b100_dst` was moved after transfer 4 (yaw 181.9°). The rack was re-localised (v5 agrees to within 0.75 mm and 1.35°). The fifth transfer, `tube_b100_src_0_1`, ended "operator called: no safe path" in the close phase. The plan error was "drop-safe route: no plan on 1 free paths: cartesian IK failed at step 14/20; through the other positions: no plan on 16 free paths". Four items were placed and seated; the sixth was not attempted. The robot made no contact, and no item was moved.

**Note:** `summary.json` gives `operator_calls: {}` for the moved kind, as in T039g; the rows above count from `cases.jsonl`.

## Raised exit (`drop_safe.high`)

The raised exit was used 3 times, all in clean bottle100, each with exit_up_m 0.1025 and entry_up_m 0:
- job 9, transfers 0 and 2;
- job 14, transfer 0.

Clean bottle250 and both fault runs did not use it.

## Refused layout draws (not failures)

| Part | Layouts used | Refused | Reasons |
|---|---|---|---|
| clean_bottle100 | 20 | 3 | 2 drop-safe route PlanError (no plan on 1 or 2 free paths); 1 slot hidden from the camera (`b100_src` 0,2) |
| clean_bottle250 | 20 | 1 | 1 drop-safe route PlanError |
| faults_bottle100 | 30 | 3 | 3 drop-safe route PlanError |
| faults_bottle250 | 30 | 0 | — |

T039g refused 51 draws in all; this run refused 7.

## Files

- Committed: `env.txt`, `command.txt`, `start_end.txt`, the 4 logs, and each part's `setup.json`, `summary.json` and `jobs.jsonl` or `cases.jsonl`.
- Not committed (`cell.xml`), SHA-256:
  - `clean_bottle100/cell.xml` 4d10c07d748b293d8032ac7dbd54a958459348447afd37f558eb875daa60598f
  - `clean_bottle250/cell.xml` 6a9787b18b01da5c474f1c3fe1a10c760a39a2acf3dac0beeaf33b807964674c
  - `faults_bottle100/cell.xml` 054717f39063851fde531a80dddc79cd7fdfc7de913833b293a31f8526ff2d14
  - `faults_bottle250/cell.xml` 7e34f795dd077cb46f89c03cb4fa7e8078c0fe3f8274b018007359383324c346
