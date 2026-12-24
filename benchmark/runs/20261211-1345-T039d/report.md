# Run T039d: 1000 clean transfers per item on the cross-table layout

| | |
|---|---|
| Task | T039d (`docs/tasks/T039d-items-crosstable-1000.md`) |
| Run by | ALT Coordinator B, `.worktrees/coord-b`, branch `coord/T039d` |
| Date | 11 December 2026, 13:45 to 16:13 CET (cryo2 ended 15:22, bottle100 16:01, bottle250 16:13) |
| Commit | `17d5a56046962936a5398d43f47830f06ec091d2` (main) |
| Protocol | `benchmark/protocols/T039-protocol.md`, Addendum T039d (C1–C4 unchanged; seed base 39700000, `--layout default`) |
| Evidence | simulation runs; mujoco 3.8.1, numpy 2.2.6; 3 processes, one maths thread each; T039c ran at the same time |
| **Verdict** | **FAIL**: cryo2 fails C1 (989/1000) and C2 (11 operator calls). Both bottles pass C1–C4. |

All three processes ended with 0 errors and no traceback.

| | cryo2 | bottle100 | bottle250 |
|---|---|---|---|
| **C1** placed correctly and seen seated | **989/1000 FAIL** | 1000/1000 | 1000/1000 |
| **C2** operator calls / gate trips | **11** / 0 **FAIL** | 0 / 0 | 0 / 0 |
| **C3** robot contact / non-pad contact / neighbours > 2 mm | 0 / 0 / 0 (worst 0.49 mm) | 0 / 0 / 0 (0.0 mm) | 0 / 0 / 0 (0.0 mm) |
| **C4** creep mean / p95 / worst (mm), limit 1.5 | 0.223 / 0.386 / 1.228 | 0.888 / 1.174 / 1.193 | 0.564 / 0.986 / 1.004 |
| Placement error mean / p95 / worst (mm) | 0.565 / 1.04 / 1.27 (limit 1.5) | 0.956 / 1.32 / 1.72 (limit 2.0) | 0.611 / 1.08 / 1.29 (limit 2.0) |
| Seat height (mm), range | −0.65 to −0.47 | −0.64 to −0.55 | −0.66 to −0.55 |
| Tilt worst (°) | 1.06 | 0.0 | 0.0 |
| cycle_s mean / p95 / worst | 7.44 / 7.35 / 15.73 | 10.62 / 14.40 / 15.40 | 12.16 / 14.69 / 17.05 |
| robot_cycle_s mean / p95 / worst | 7.24 / 7.15 / 15.53 | 10.42 / 14.20 / 15.20 | 11.96 / 14.49 / 16.85 |
| Re-seats | 26 transfers: 13 "placed after re-seat", 2 "placed after 2 re-seats", 11 calls after 2 re-seats | 51 "placed after re-seat" | 44 "placed after re-seat" |
| Re-looks | 0 | 0 | 0 |

For cryo2, the p95 cycle time is below the mean because the 26 transfers with a re-seat form a long tail, up to 15.7 s.

## The 11 cryo2 operator calls

Each has the outcome "operator called: placement not confirmed seated after a re-seat" and the actions `reseat_after_look, reseat_after_look, operator`: two re-seats, then the look still did not confirm the vial, so the cell called the operator.

| Vial | Tilt (°) | Neighbour move (mm) | Creep (mm) |
|---|---|---|---|
| tube_c2_src_4_2 | 1.19 | 0.31 | 0.305 |
| tube_c2_src_0_2 | 1.09 | 0.39 | 0.456 |
| tube_c2_src_2_2 | 1.89 | 0.47 | 0.305 |
| tube_c2_src_2_0 | 1.85 | 0.0 | 0.302 |
| tube_c2_src_3_0 | 1.16 | 0.41 | 0.409 |
| tube_c2_src_3_2 | 2.69 | 0.0 | 0.467 |
| tube_c2_src_0_2 | 3.35 | 0.13 | 0.237 |
| tube_c2_src_5_2 | 1.85 | 0.49 | 0.241 |
| tube_c2_src_5_2 | 2.36 | 0.0 | 0.284 |
| tube_c2_src_2_0 | 1.25 | 0.0 | 0.328 |
| tube_c2_src_5_0 | 1.77 | 0.0 | 0.25 |

Simulator truth: in every one of the 11, the vial's tilt at the stop was 1.09–3.35°, the neighbour move at most 0.49 mm, and robot contact 0. None is unsafe, and none is silent. Every vial counted as placed was seen seated by the after-place look (audit seated 989).

The per-transfer lines are in `clean_tables.txt`. `clean_tables.py` is a read-only Coordinator script over `jobs.jsonl`.

## Not committed

The `cell.xml` files of the three items are identical: SHA-256 `1ace42660ea4b4707815fb37862405624fb4f62ebb602f4a454c347c5acb0001`, 49,673 bytes each.

The `jobs.jsonl` files (1.7, 2.1 and 2.1 MB) are committed, as the task asks.
