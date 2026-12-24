# T007 · Recovery and command correction: report

- **Task:** T007 (`docs/tasks/T007-recovery.md`)
- **Date:** 2026-12-07, run started 16:54 local time
- **Git commit:** `fff69ec623ca953e207114fdc940f1f6894f1fe0` (main, "Review A006 (accepted); record T008 scale (D23); write A007"), on branch `coord/T007`
- **Evidence type:** simulation check (engineering, not a registered study)
- **Environment:** Python 3.12.16, mujoco 3.8.1, numpy 2.2.6, torch 2.13.0. `uv pip install -r requirements.txt` reported "Checked 19 packages" and installed nothing (`env_sync.txt`).
- **Outcome: PASS.** All criteria were met:
  - 5/5 checks ran;
  - K = 36/36, R = 0 and C = 0;
  - A = 36/36;
  - E = 10/10;
  - `memory_chain_ok` is true for the clean run and for all 13 fault results.

Final log line: `5/5 checks ran; clean transfers succeeded: 36/36, recovery actions on clean: 0, corrections applied on clean: 0, camera audit seated: 36/36; faults as expected: 10/10`

As in T006, the log contains the expected MuJoCo depth-renderer warning once (log.txt line 57): `WARNING: ARB_clip_control unavailable while mjDEPTH_ZEROFAR requested, depth accuracy will be limited`.

## Setup

| key | value |
|---|---|
| recovery thresholds | low_trip_m 0.06, empty_gap_below_mm 2.5, regrasp_offset_mm 8.0, deadband_mm 1.5, clamp_mm 10.0 |
| spare racks | r15_dst → r15_aux, r50_dst → r50_aux |
| slip windows (friction 0) | slip_lift 0.4 s, slip_carry 0.4 s, slip_short 0.15 s |
| shifts | r15_dst +4, −3 mm; r50_src −3, +4 mm |
| blockers | tube_r15_src_3_5 (15 mL), tube_r50_src_2_3 (50 mL) |
| expected outcomes | missing_15/50 "skipped: source empty"; slip_lift_15 "operator called"; slip_lift_50 "placed after put_back and regrasp"; slip_short_50 none (not scored); slip_carry_15/50 "operator called"; blocked_15/50 "placed in spare slot"; shifted_dst_15 and shifted_src_50 "placed with correction" |
| clean_limit | null (no `--clean-limit`) |

## Wall-clock time per check

| check | ok | seconds |
|---|---|---|
| setup | yes | 0.25 |
| gripper_calibration | yes | 1.72 |
| open_grip | yes | 0.94 |
| clean | yes | 200.78 |
| faults | yes | 110.4 |
| whole script | | 5 min 14 s |

## Part A: clean transfers

| key | value |
|---|---|
| attempted / succeeded / recovery_actions | 36 / 36 / 0 |
| corrections_applied | 0 |
| cycle_s mean / min / max | 12.435 / 10.655 / 15.949 |
| audit_seated / audit_slots | 36 / 36 |
| final.pending_after_final | 0 |
| captures / memory_records / memory_chain_ok | 74 / 186 / true |
| robot contact steps (sum), max neighbour move, simulator seated | 0, 0.0 mm, 36/36 (max seat xy 1.55 mm) |

Rack offsets, measured at job start from the park pose:

| rack | method | n | offset_mm (x, y) | verdict | applied |
|---|---|---|---|---|---|
| r15_src | caps | 24 | −0.71, 0.66 | within deadband | no |
| r15_dst | grid | 7116 | 0.71, 0.00 | within deadband | no |
| r15_aux | grid | 6880 | −0.47, −0.12 | within deadband | no |
| r50_src | caps | 12 | −0.09, 0.88 | within deadband | no |
| r50_dst | grid | 6084 | 0.03, −0.68 | within deadband | no |
| r50_aux | grid | 5808 | −0.31, −0.00 | within deadband | no |

The cycle times differ from T004 to T006 in three transfers:
- tube_r15_src_0_0: 11.733 s, against 13.032 s. The job now starts from the park pose, so the first transit is shorter.
- tube_r15_src_3_5: 10.867 s, against 10.863 s.
- tube_r50_src_0_2: 15.949 s, against 16.001 s.

All other transfers match T004 to T006 exactly.

## Part B: faults (13 results)

| case | correct | outcome | expected | as_expected | actions | robot contacts | seat xy / z mm | tilt ° | audit_placed | still held | blocker move mm | follow_up ok | rack offset applied | cycle s | chain ok |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| missing_15 | yes | skipped: source empty | same | yes | skip | 0 | n/a | 0.01 | n/a (follow-up r15_dst 1 3 seated) | n/a | n/a | yes (tube_r15_src_1_3, xy 0.76, 12.002 s) | none | 0.2 | yes |
| missing_50 | yes | skipped: source empty | same | yes | skip | 0 | n/a | 0.0 | n/a (follow-up r50_dst 1 2 seated) | n/a | n/a | yes (tube_r50_src_1_2, xy 1.44, 13.492 s) | none | 0.2 | yes |
| slip_lift_15 | yes | operator called | same | yes | operator | 0 | n/a | 0.42 | n/a | **yes** | n/a | n/a | none | 5.832 | yes |
| slip_lift_50 | yes | placed after put_back and regrasp | same | yes | put_back, regrasp | 0 | 1.35 / −0.59 | 0.0 | seated (r50_dst 1 1, offset 2.0 mm) | no (placed) | n/a | n/a | none | 21.125 | yes |
| slip_short_50 (not scored) | yes | operator called: lower | none | n/a | operator | 0 | n/a | 0.46 | none | (tube at z 0.174 m, in the gripper) | n/a | n/a | none | 11.863 | yes |
| slip_carry_15 | yes | operator called | same | yes | operator | 0 | n/a | 0.7 | n/a | **yes** (z 0.2125 m) | n/a | n/a | none | 6.921 | yes |
| slip_carry_50 | yes | operator called | same | yes | operator | 0 | n/a | 34.33 | n/a | **no**: fell, final [0.0649, −0.5116, 0.0388] | n/a | n/a | none | 6.218 | yes |
| blocked_15 | yes | placed in spare slot | same | yes | spare_slot | 0 | 0.92 / −0.59 | 0.01 | seated (r15_aux 0 0, offset 1.3 mm) | n/a | 0.59 (tilt 0.01°) | yes (tube_r15_src_1_3, xy 0.76, 11.588 s) | none | 12.579 | yes |
| blocked_50 | yes | placed in spare slot | same | yes | spare_slot | 0 | 0.32 / −0.59 | 0.0 | seated (r50_aux 0 0, offset 1.4 mm) | n/a | 0.59 (tilt 0.0°) | yes (tube_r50_src_1_2, xy 1.44, 14.089 s) | none | 12.095 | yes |
| shifted_dst_15 | yes | placed with correction | same | yes | none | 0 | 1.06 / −0.59 | 0.0 | seated (offset 0.6 mm) | n/a | n/a | n/a | r15_dst [4.68, −2.98] mm, applied | 11.935 | yes |
| shifted_dst_15 | **no** (comparison) | placed | placed with correction | no (not scored) | none | 0 | **2.37** / −0.58 | 0.81 | **not_seated** (offset 3.8 mm) | n/a | n/a | n/a | measured, not applied | 11.878 | yes |
| shifted_src_50 | yes | placed with correction | same | yes | none | 0 | 1.51 / −0.59 | 0.0 | seated (offset 2.1 mm) | n/a | n/a | n/a | r50_src [−3.0, 4.93] mm, applied | 13.496 | yes |
| shifted_src_50 | **no** (comparison) | operator called: lower | placed with correction | no (not scored) | operator | 0 | n/a | 1.01 | none | (tube at z 0.189 m, in the gripper) | n/a | n/a | measured, not applied | 12.042 | yes |

Max neighbour move was 0.0 mm in all 13 results.

## Key recovery steps

| case | step | values |
|---|---|---|
| slip_lift_15 | hold trip | t 8.457, phase lift |
| | hold_response | t 8.657, settled gap 16.51 mm, pinch 13.8 mm above the grasp, action **operator** |
| slip_lift_50 | hold trip | t 7.866, phase lift |
| | hold_response | t 8.066, settled gap 1.63 mm (empty, below 2.5 mm), pinch 50.1 mm above the grasp, action **put_back** |
| | put_back_retreat | t 9.376, pinch_z 0.2926 m |
| | put_back_check | t 10.706. The camera saw a cap 35.1 mm wide at z 0.1189 m, offset [−0.14, 0.93] mm, fused as "seated" (cap top −0.6 mm, centre offset 0.9 mm). Next: **regrasp**, aim [−0.14, 0.93] mm |
| | regrasp_plan | t 10.706, yaw 0.7854 rad (45°), no errors |
| | grasp, attempt 2 | t 15.266, gap 33.79 mm, retained |
| | pre_place | t 16.379, destination free. The tube was then placed and seated |
| slip_carry_15 | hold trip | t 9.546, phase place_transit |
| | hold_response | t 9.746, gap 16.65 mm, pinch 180.2 mm above the grasp, action **operator** |
| slip_carry_50 | hold trip | t 8.843, phase place_transit |
| | hold_response | t 9.043, gap 1.63 mm, pinch 186.3 mm above the grasp, action **operator**. This was too high for put_back, since low_trip_m is 0.06 |
| slip_short_50 | hold monitor | no trip |
| | lower trip | t 13.743, phase lower, so the operator was called. The tube was still in the gripper |
| blocked_15 | pre_place | t 9.471. The destination was blocked: cap 22.3 mm at z 0.1239 m |
| | pre_place_spare | r15_aux [0, 0], camera empty, continue |
| blocked_50 | pre_place | t 8.737. The destination was blocked: cap 34.9 mm at z 0.1189 m |
| | pre_place_spare | r50_aux [0, 0], camera empty, continue |
| shifted_src_50 (no correction) | lower trip | t 13.874, phase lower, so the operator was called |

## Comparison with T006 (same faults)

T006 stopped every faulted job: it skipped, or halted in place.

| fault | T006 outcome | T007 outcome |
|---|---|---|
| missing 15 / 50 | skipped before moving; the 50 mL slot was misread as `wrong_tube` (7.0 mm cap) | skipped: **source empty** for both, so the D19 fix works on this case; the job continued, and the follow-up transfer was placed and seated |
| slip (lift) 15 | halted by the hold monitor; tube held | operator called; tube held. The settled gap was 16.51 mm, so the fingers were not empty |
| slip (lift) 50 | halted; the tube had fallen back into its source slot | **put back, regrasped and placed**; seated at r50_dst 1 1 (21.125 s cycle) |
| blocked 15 / 50 | halted at pre_place with the tube held | **placed in a spare slot** (r15_aux / r50_aux [0, 0]) and seated; the follow-up transfer placed and seated; blocker 0.59 mm |
| slip (carry), slip_short, shifted racks | not in T006 | new cases; see above |

## Unexpected or worth review

1. **slip_carry_50: the tube was dropped and ended leaning.** Its tilt is 34.33° at [0.0649, −0.5116, 0.0388], about 20 mm from its source slot 1,1 at [0.0499, −0.5251]. It probably fell back onto r50_src. The outcome is "operator called", as expected. Per the task, the tube's fate is reported, not judged. The settled gap was 1.63 mm (empty), but the pinch point was 186 mm above the grasp, so put_back was not attempted. The operator now has a fallen tube to deal with.
2. **slip_short_50: missed by the hold monitor, as D22 predicted.** The lower monitor caught it later, at t 13.743 during lower, with 0 robot contacts. The tube was still in the gripper at z 0.174 m. `pinch_to_tube_m` is 0.123, against 0.294 on a normal placement, which suggests the tube had slid in the grip.
3. **The shifted racks without correction would have gone wrong.**
   - shifted_dst_15: the tube was placed but not seated (xy 2.37 mm, tilt 0.81°). The camera audit agreed: not_seated, centre offset 3.8 mm. Without re-seating, which is out of T007 scope, that tube would be left in place.
   - shifted_src_50: the off-centre grasp made the tube catch during lower. The lower monitor tripped and the operator was called.
4. **The camera's measured rack shifts are off by up to about 0.9 mm.** For r15_dst it measured [4.68, −2.98] mm against the true +4, −3. For r50_src it measured [−3.0, 4.93] mm against the true −3, +4. This is similar to the 0.7 to 0.9 mm offsets read on the unshifted racks in the clean run, so it may be a small camera bias. The corrected placements still seated, at 1.06 and 1.51 mm xy.
5. **The blocker moved 0.59 mm in both blocked cases**, the same value as in T005 and T006. As in those runs, it is probably the blocker settling, not a push.
6. **The 50 mL seated audit offsets are about 2.0 to 2.1 mm**, against the 3.0 mm limit. This is the same margin noted in T006.
7. `cell.xml` is identical to T006's (same SHA-256).

## Files

- `command.txt`, `env_sync.txt`, `log.txt`
- `recovery_check.json`: 210646 B, SHA-256 4cbba19f8fb29c074253497f1f95aa3bf70c044d8c8ccf8635fc4bb10c73e6cf
- `cell.xml`: 55532 B, SHA-256 70507749a8b8b47f15466dd457dd6e9b03056c6a83c81d3a7cb4d03bdd820456
- There are no images in this task.
