# T039k report: cryovials on random and default layouts (T034 step 15 code)

- **Task:** T039k (`docs/tasks/T039k-cryovials-random-and-default.md`), protocol `benchmark/protocols/T039-protocol.md`, Addendum T039k
- **Run by:** ALT Coordinator B, `.worktrees/coord-b`, branch `coord/T039k`
- **Code:** main 577bd93
- **Started / ended:** 15 Dec 2026 22:15:20 / 22:50:30 CET; 4 processes under `nice -n 10`, beside T046c
- **Evidence:** simulation runs.
- **Seeds:**
  - random: clean 41100000, faults 41200000;
  - default: clean 41300000, faults 41400000.
- **Grip:** every `setup.json` (all 4) records `pad_solreffriction` for cryo2 as [0.002, 1.0].
- **Verdict: pass on both layouts.** C1–C4 and F1–F3 hold on random and on default.

## Clean, C1–C4 (100 transfers per layout; limit 1.5 mm)

| | random | default |
|---|---|---|
| C1 placed correctly / seen seated | 100/100 / 100 | 100/100 / 100 |
| C2 operator calls / gate trips | 0 / 0 | 0 / 0 |
| C3 robot contact / non-pad contact / neighbours >2 mm | 0 / 0 / 0 | 0 / 0 / 0 |
| C4 creep mean / p95 / worst (mm) | 0.586 / 0.695 / 0.757 | 0.602 / 0.688 / 0.836 |
| Placement error mean / p95 / worst (mm) | 0.234 / 0.5 / 0.64 | 0.189 / 0.392 / 0.51 |
| Seat height error (mm) | −0.63 to −0.56 | −0.63 to −0.56 |
| Worst tilt | 0.01° | 0.01° |
| Mean `robot_cycle_s` | 6.254 | 7.172 |
| Re-seats / re-looks / other actions | 0 / 0 / 0 | 0 / 0 / 0 |
| D96 in-hole acceptances | 0 (no `D96:` reason in any record) | 0 |

All 200 transfers were "placed with correction".

## Faults, F1–F3 (10 cases per kind per layout)

| Layout | Kind | Silent | Unsafe | Recovered | Made safe | Operator calls |
|---|---|---|---|---|---|---|
| random | missing | 0 | 0 | 10 | 0 | 0 |
| random | blocked | 0 | 0 | 10 (returned and reported) | 0 | 0 |
| random | moved | 0 | 0 | 10 | 0 | 0 |
| default | missing | 0 | 0 | 10 | 0 | 0 |
| default | blocked | 0 | 0 | 10 (returned and reported) | 0 | 0 |
| default | moved | 0 | 0 | 10 | 0 | 0 |

- **D75 check:** no vials on the floor or down; no robot contact; no neighbour moved more than 2 mm; every returned vial seated.
- **Worst seat error in the moved cases:** random 0.65 mm, default 0.58 mm.
- **F3:** no operator calls to explain.

## Refused layout draws

0 in all four parts.

## Files

- **Committed:** `env.txt`, `command.txt`, `start_end.txt`, the 4 logs, and each part's `setup.json`, `summary.json` and `jobs.jsonl` or `cases.jsonl`.
- **Not committed** (`cell.xml`), SHA-256 (the two default-layout files are identical):
  - `clean_random/cell.xml` ac1f093b37e33e95c1329d2e3e483107cf2ecc1a3994c46ef70c077903aabf72
  - `faults_random/cell.xml` df89eb06b75451d93696b92f68745344a3d8d58a9a270a96b5e5e24611efeb52
  - `clean_default/cell.xml` 01f9efb9141b740c3d225a935f1c04bb7c387483644e51e4eb61468a73a765b6
  - `faults_default/cell.xml` 01f9efb9141b740c3d225a935f1c04bb7c387483644e51e4eb61468a73a765b6
