# T039c: items on the cross-table layout (clean, faults, version 2 unchanged)

- **Task:** `docs/tasks/T039c-items-crosstable.md`
- **Date:** 11 December 2026, 13:40 to 15:14 CET
- **Commit:** b980e54 on main, branch `coord/T039c`
- **Protocol:** `benchmark/protocols/T039-protocol.md`, Addendum T039c. Layout `--layout default`; seeds C 39500000 and F 39600000; one maths thread per process.
- **Verdict: fail.**
  - **Failed (cryovial, clean):** C1 (99/100 placed correctly) and C2 (1 operator call).
  - **Held:** C3 and C4 for all items, and C1–C4 for both bottles. F1 and F3 hold, and R1 holds.
  - **F2 is for the reviewer to decide** (see Part F).
- **Times:** C 13:40–13:53, F 13:53–14:08, R 14:08–15:14.

## Part C (100 clean per type)

| | cryo2 | bottle100 | bottle250 |
|---|---|---|---|
| C1: placed correctly / seen seated (audit) | **99/100**, 99 seated | 100/100, 100 | 100/100, 100 |
| C2: operator calls / gate trips | **1** / 0 | 0 / 0 | 0 / 0 |
| C3: robot contact / non-pad / neighbours > 2 mm (max) | 0 / 0 / 0 (0.43 mm) | 0 / 0 / 0 (0.0) | 0 / 0 / 0 (0.0) |
| C4: creep mean / p95 / worst | 0.228 / 0.537 / 0.969 mm | 0.838 / 1.167 / 1.193 mm | 0.547 / 0.972 / 0.995 mm |
| Placement error mean / p95 / worst | 0.561 / 1.044 / 1.18 mm (n 99) | 0.846 / 1.201 / 1.35 mm | 0.586 / 1.111 / 1.21 mm |
| Tilt worst | 0.96° (n 99) | 0.0° | 0.0° |
| `cycle_s` / `robot_cycle_s` mean | 7.574 / 7.374 s | 10.789 / 10.589 s | 12.201 / 12.001 s |
| Re-seats after the look (`placed after re-seat`) | 5 (+ 2 in the call) | 9 | 5 |
| Re-looks | 0 | 0 | 0 |

**Not clean:**
- **Operator call (cryovial, job 8, index 0, `tube_c2_src_4_2`, half full):** "placement not confirmed seated after a re-seat". There were two `reseat_after_look` actions, then the operator call. The tilt at the end was 2.56°, and no audit is recorded.
- **Re-seats (all ended placed and seen seated, with no contact):**
  - cryovial: job 0 indexes 1, 4 and 7; job 5 indexes 3 and 7;
  - 100 mL bottle: job 0 index 3; job 1 indexes 3 and 4; job 3 index 3; job 5 index 2; job 7 index 0; job 8 index 0; job 18 index 0; job 19 index 1. Eight of the nine are `tube_b100_src_0_2`;
  - 250 mL bottle: job 5 index 1, job 7 index 0, job 8 index 4, job 9 index 2, job 18 index 1, all `tube_b250_src_0_2`.

  In T039b on the old layout, no transfer was re-seated.

## Part F (10 cases per kind and item)

| Item | missing | blocked | moved |
|---|---|---|---|
| cryo2 | 9 recovered, 1 made safe | 9 recovered, 1 made safe | 7 recovered, 3 made safe (detected 8/10) |
| bottle100 | 10 recovered | 10 recovered | 10 recovered |
| bottle250 | 10 recovered | 10 recovered (4 `reseat_return`) | 10 recovered |

- **F1 (0 silent): holds.** Every case is classed completed, returned_reported or safe_stop.
- **F2: the tool reports 0 unsafe**, with floor 0, down 0, robot contact 0, largest neighbour move 0.34 mm and largest blocker move 1.23 mm. However, **cryo2 moved case 2** ends with `tube_c2_src_4_0` "leaning 10.6 deg, out of its hole (not re-seated)" (tilt 10.62°). D75 counts an item leaning more than 10° outside a holder as unsafe, so I leave F2 for the reviewer.
- **F3 (operator calls explained): holds.** There are five cryovial calls, in two groups:
  - **Re-seats exhausted:** "placement not confirmed seated after a re-seat", after two automatic re-seats.
    - missing case 8 (the follow-up vial `tube_c2_src_5_0`);
    - blocked case 1 (the follow-up vial `tube_c2_src_0_0`);
    - moved case 0 (`tube_c2_src_2_0`, tilt 1.7°);
    - moved case 9 (`tube_c2_src_3_0`, tilt 1.97°).
  - **Lean past the hole:** moved case 2, the vial leaning 10.6° out of its hole. Step 10 never re-seats past the hole's lean, so the operator is called.

  The bottles made no operator calls.

Re-localisation of moved holders: every case was relocated, with centre error at most 0.305 mm and yaw error at most 0.084°. The half turn was decided by fit for all items; for the 250 mL bottle, moved case 1 was resolved by the mark. Full lines are in `faults_tables.txt`.

## Part R

V2-15 and V2-50: each 1000/1000 clean, with 0 false stops, 0 silent, 0 unsafe and 0 errors. Each matches its 100 recorded cases, 0 differ. G1, G2, G3 and G4 PASS, and `ALL PASS: True`, exit 0. **R1 holds.**

## Files

- **Committed:**
  - logs and records: every log, `run_all.sh` and `run_all.out`, `start_end.txt`, `command.txt`, `env.txt`;
  - case records: the summaries, `jobs.jsonl` and `cases.jsonl`, `setup.json` and `study_setup.json`, `compare.json`, `replay_check.json`;
  - report tables: `report_stats.txt` (it stops with a KeyError at the cryovial's call transfer, which has no `audit`; the tables above were computed directly), `clean_cycle.txt`, `faults_tables.txt` and `faults_safety.txt`, with the scripts copied unchanged from T039-C and T039b-F.
- **Not committed:** the `cell.xml` files.
  - 6 item cells (`clean_*`, `faults_*`): identical, 49,673 B, SHA-256 1ace42660ea4b4707815fb37862405624fb4f62ebb602f4a454c347c5acb0001.
  - 7 version 2 cells (`V2-15/shard*`, `V2-50/shard*`, `replay`): identical, SHA-256 512f083b9f533d1da1bd877032cb860ef46593c1e33837baa113868eeda61319, equal to T023's.
