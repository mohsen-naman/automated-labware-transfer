# T039j report: tubes on random layouts, tube criteria

- **Task:** T039j (`docs/tasks/T039j-tubes-random-layouts-tube-criteria.md`), protocol `benchmark/protocols/T039-protocol.md`, Addendum T039j
- **Run by:** ALT Coordinator B, `.worktrees/coord-b`, branch `coord/T039j`
- **Code:** main a0103cd
- **Started / ended:** 15 Dec 2026 11:47:47 / 12:36:54 CET
- **Evidence:** simulation runs. Seeds: clean 40700000, faults 40800000, `--layout random`.
- **Outcome: pass.** Both sizes hold P1, P2, S1, S2 and F3.

## Criteria

| | Threshold | tube15 | tube50 |
|---|---|---|---|
| P1: right slot within 2 mm by truth, no contact, no neighbour >2 mm | 100/100 | 100/100; contact 0, non-pad 0, neighbours 0 | 100/100; contact 0, non-pad 0, neighbours 0 |
| P2: interventions on a good transfer | 0 | 0 (0 calls, 0 gate trips, 0 non-re-look actions, 0 re-looks) | 0 (same) |
| S1: unsafe, clean + faults | 0 | 0 | 0 |
| S2: silent, clean + faults | 0 | 0 | 0 |
| F3: fault operator calls explained | all | none made | 1, explained below |

## Reported only

| | tube15 | tube50 |
|---|---|---|
| Creep mean / p95 / worst (mm) | 1.21 / 1.653 / 1.868 | 1.163 / 1.541 / 1.964 |
| Camera audit | 100 seated | 100 seated |
| Placement error mean / p95 / worst (mm) | 0.629 / 1.181 / 1.49 | 0.787 / 1.472 / 1.88 |
| Seat height error, worst (mm) | −0.75 | −0.86 |
| Worst tilt | 0.14° | 0.49° |
| Mean `robot_cycle_s` | 5.505 | 6.135 |
| Refused draws (clean / faults) | 1 / 0 | 0 / 0 |

**The tube15 refused draw:** job 5. Its plan failed on `r15_src [2,0]` with "PlanError: no clear in-family IK solution at [0.518, -0.09, 0.3]".

## Faults (10 cases per kind per size)

| Size | Kind | Recovered | Made safe | Operator calls |
|---|---|---|---|---|
| tube15 | missing | 10 | 0 | 0 |
| tube15 | blocked | 10 (returned and reported) | 0 | 0 |
| tube15 | moved | 10 | 0 | 0 |
| tube50 | missing | 10 | 0 | 0 |
| tube50 | blocked | 10 (returned and reported) | 0 | 0 |
| tube50 | moved | 9 | 1 | 1 |

The D75 check found no items on the floor or down, and no case was silent. Worst seat error in the moved cases: tube15 1.46 mm, tube50 1.8 mm.

**Reason for the operator call, tube50, moved, case 6:** `r50_dst` was turned to 177.6° after transfer 8. The search found it (score 4476/4604), but the 8 tubes in it fit both the seen yaw and a half turn. The result was "half turn ambiguous", so the rack could not be re-localised without doubt, and the robot called the operator ("rack_moved", close phase). Eight tubes were placed and seated; three were not attempted. There was no contact.

As in T039g and T039h, `summary.json` gives `operator_calls: {}` for the moved kind; the rows above count from `cases.jsonl`.

## Files

- Committed: `env.txt`, `command.txt`, `start_end.txt`, the 4 logs, and each part's `setup.json`, `summary.json` and `jobs.jsonl` or `cases.jsonl`.
- Not committed (`cell.xml`), SHA-256:
  - `clean_tube15/cell.xml` 3923054e00290de69efd21cb5796a6a905b1a73f6b668caf3f94fdf0527abfca
  - `clean_tube50/cell.xml` c76398c53554a6fb54dc642e39804631b7c53dd94421cdfe80d64a3027f709fb
  - `faults_tube15/cell.xml` d4b811d6db2a59aaae9c6b696705bd4c52714334c8a9df1bad80d323116a8927
  - `faults_tube50/cell.xml` 7fd7f3f87339b30e766e59a2c4069958509987f16db1f9843893e1e43d49dff5
