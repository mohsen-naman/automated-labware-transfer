# T004 · Full-rack transfers: report

- **Task:** T004 (`docs/tasks/T004-transfer.md`)
- **Date:** 2026-12-07, run started 13:55 local time
- **Git commit:** `aa37f04aef4d975fc765ea90f59ef181f4fc2346` (main, "Merge art/A002…"), on branch `coord/T004`
- **Evidence type:** simulation check (engineering, not a registered study)
- **Environment:** Python 3.12.16, mujoco 3.8.1, numpy 2.2.6. `uv pip install -r requirements.txt` reported "Checked 11 packages", with nothing installed or changed (`env_sync.txt`).
- **Outcome: PASS.** 5/5 checks ran and 36/36 transfers succeeded.

Final log line: `5/5 checks ran; transfers succeeded: 36/36; seated: 36/36; mean cycle 12.472 s`

## Setup

| key | value |
|---|---|
| plan_margin_mm | 2.0 |
| transit_z_m | 0.3 |
| grasp_yaw_deg | 45.0 |
| release_gap_mm | 3.0 |
| tolerances_rad | transit 0.02, approach 0.005, descend 0.001, lift 0.02, place_transit 0.02, place_approach 0.005, lower 0.001, retract 0.02 |
| speeds_m_s | approach 0.25, descend 0.1, lift 0.25, place_approach 0.25, lower 0.1, retract 0.25 |
| v_transit_rad_s | 1.0 |
| limit | null (no `--limit`) |
| criteria | seat_xy 2.0 mm, seat_z 2.0 mm, tilt 3.0°, neighbour move 2.0 mm, robot_contact_steps 0 |

The other checks were: gripper_calibration ok (1.69 s), and open_grip ok (15 mL ctrl 175.2, 50 mL ctrl 139.0).

## Transfers (summary)

| key | value |
|---|---|
| aborted | false |
| attempted / succeeded / seated | 36 / 36 / 36 |
| robot_contact_steps_total | 0 |
| carried_contact_steps_total | 11184 |
| start_settle_robot_contact_steps | 0 |
| cycle_s mean / min / max | 12.472 / 10.655 / 16.001 |
| cycle_s mean, 15 mL only (24 tubes) / 50 mL only (12 tubes) | 11.002 / 15.414 (computed here from the per-transfer values) |
| sim_time_s | 449.51 |
| final_state | r15_dst 24/24 within seat tolerance; r50_dst 12/12 |
| errors | none |

## Per transfer

| # | tube | fill | to | success | seat xy mm | seat z mm | tilt ° | max neighbour mm | robot contacts | carried contacts | cycle s |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | tube_r15_src_0_0 | 0.0 | r15_dst [0, 0] | yes | 0.64 | -0.59 | 0.01 | 0.0 | 0 | 309 | 13.032 |
| 2 | tube_r15_src_0_1 | 0.5 | r15_dst [0, 1] | yes | 0.63 | -0.59 | 0.01 | 0.0 | 0 | 312 | 10.866 |
| 3 | tube_r15_src_0_2 | 1.0 | r15_dst [0, 2] | yes | 0.59 | -0.59 | 0.01 | 0.0 | 0 | 313 | 10.952 |
| 4 | tube_r15_src_0_3 | 0.0 | r15_dst [0, 3] | yes | 0.79 | -0.59 | 0.01 | 0.0 | 0 | 308 | 11.013 |
| 5 | tube_r15_src_0_4 | 0.5 | r15_dst [0, 4] | yes | 0.7 | -0.59 | 0.01 | 0.0 | 0 | 313 | 11.098 |
| 6 | tube_r15_src_0_5 | 1.0 | r15_dst [0, 5] | yes | 0.72 | -0.59 | 0.01 | 0.0 | 0 | 312 | 11.174 |
| 7 | tube_r15_src_1_0 | 0.0 | r15_dst [1, 0] | yes | 0.62 | -0.59 | 0.01 | 0.0 | 0 | 310 | 11.127 |
| 8 | tube_r15_src_1_1 | 0.5 | r15_dst [1, 1] | yes | 0.61 | -0.59 | 0.01 | 0.0 | 0 | 313 | 10.804 |
| 9 | tube_r15_src_1_2 | 1.0 | r15_dst [1, 2] | yes | 0.57 | -0.59 | 0.0 | 0.0 | 0 | 313 | 10.881 |
| 10 | tube_r15_src_1_3 | 0.0 | r15_dst [1, 3] | yes | 0.76 | -0.59 | 0.0 | 0.0 | 0 | 309 | 10.942 |
| 11 | tube_r15_src_1_4 | 0.5 | r15_dst [1, 4] | yes | 0.66 | -0.59 | 0.01 | 0.0 | 0 | 313 | 11.01 |
| 12 | tube_r15_src_1_5 | 1.0 | r15_dst [1, 5] | yes | 0.66 | -0.59 | 0.01 | 0.0 | 0 | 312 | 11.061 |
| 13 | tube_r15_src_2_0 | 0.0 | r15_dst [2, 0] | yes | 0.6 | -0.59 | 0.01 | 0.0 | 0 | 310 | 11.044 |
| 14 | tube_r15_src_2_1 | 0.5 | r15_dst [2, 1] | yes | 0.56 | -0.59 | 0.01 | 0.0 | 0 | 313 | 10.73 |
| 15 | tube_r15_src_2_2 | 1.0 | r15_dst [2, 2] | yes | 0.54 | -0.59 | 0.01 | 0.0 | 0 | 313 | 10.805 |
| 16 | tube_r15_src_2_3 | 0.0 | r15_dst [2, 3] | yes | 0.74 | -0.59 | 0.01 | 0.0 | 0 | 309 | 10.857 |
| 17 | tube_r15_src_2_4 | 0.5 | r15_dst [2, 4] | yes | 0.62 | -0.59 | 0.01 | 0.0 | 0 | 313 | 10.906 |
| 18 | tube_r15_src_2_5 | 1.0 | r15_dst [2, 5] | yes | 0.61 | -0.59 | 0.01 | 0.0 | 0 | 313 | 10.964 |
| 19 | tube_r15_src_3_0 | 0.0 | r15_dst [3, 0] | yes | 0.58 | -0.59 | 0.01 | 0.0 | 0 | 310 | 10.958 |
| 20 | tube_r15_src_3_1 | 0.5 | r15_dst [3, 1] | yes | 0.54 | -0.59 | 0.01 | 0.0 | 0 | 313 | 10.655 |
| 21 | tube_r15_src_3_2 | 1.0 | r15_dst [3, 2] | yes | 0.52 | -0.59 | 0.01 | 0.0 | 0 | 313 | 10.719 |
| 22 | tube_r15_src_3_3 | 0.0 | r15_dst [3, 3] | yes | 0.72 | -0.59 | 0.0 | 0.0 | 0 | 309 | 10.759 |
| 23 | tube_r15_src_3_4 | 0.5 | r15_dst [3, 4] | yes | 0.62 | -0.59 | 0.01 | 0.0 | 0 | 313 | 10.822 |
| 24 | tube_r15_src_3_5 | 1.0 | r15_dst [3, 5] | yes | 0.58 | -0.59 | 0.01 | 0.0 | 0 | 313 | 10.863 |
| 25 | tube_r50_src_0_0 | 0.0 | r50_dst [0, 0] | yes | 1.24 | -0.59 | 0.01 | 0.0 | 0 | 306 | 14.412 |
| 26 | tube_r50_src_0_1 | 0.5 | r50_dst [0, 1] | yes | 1.36 | -0.59 | 0.01 | 0.0 | 0 | 310 | 15.866 |
| 27 | tube_r50_src_0_2 | 1.0 | r50_dst [0, 2] | yes | 0.92 | -0.59 | 0.01 | 0.0 | 0 | 310 | 16.001 |
| 28 | tube_r50_src_0_3 | 0.0 | r50_dst [0, 3] | yes | 1.13 | -0.59 | 0.0 | 0.0 | 0 | 305 | 15.77 |
| 29 | tube_r50_src_1_0 | 0.5 | r50_dst [1, 0] | yes | 1.24 | -0.59 | 0.01 | 0.0 | 0 | 311 | 15.591 |
| 30 | tube_r50_src_1_1 | 1.0 | r50_dst [1, 1] | yes | 1.39 | -0.59 | 0.0 | 0.0 | 0 | 311 | 15.495 |
| 31 | tube_r50_src_1_2 | 0.0 | r50_dst [1, 2] | yes | 1.44 | -0.59 | 0.0 | 0.0 | 0 | 306 | 15.532 |
| 32 | tube_r50_src_1_3 | 0.5 | r50_dst [1, 3] | yes | 1.55 | -0.59 | 0.01 | 0.0 | 0 | 310 | 15.638 |
| 33 | tube_r50_src_2_0 | 1.0 | r50_dst [2, 0] | yes | 1.26 | -0.59 | 0.0 | 0.0 | 0 | 310 | 15.204 |
| 34 | tube_r50_src_2_1 | 0.0 | r50_dst [2, 1] | yes | 1.34 | -0.59 | 0.01 | 0.0 | 0 | 306 | 15.037 |
| 35 | tube_r50_src_2_2 | 0.5 | r50_dst [2, 2] | yes | 1.44 | -0.59 | 0.01 | 0.0 | 0 | 310 | 15.162 |
| 36 | tube_r50_src_2_3 | 1.0 | r50_dst [2, 3] | yes | 1.55 | -0.59 | 0.01 | 0.0 | 0 | 310 | 15.258 |

## Carried contacts by phase

These are summed over all 36 transfers: **lift 718, open 10466**. There were none in any other phase, so no transfer had carried contacts outside `lift` and `open`.

## Failed transfers

None. No transfer recorded an `error`.

## Timing (simulated, mean over 36 transfers)

| phase | mean s | mean wait_s |
|---|---|---|
| transit | 1.892 | 0.427 |
| approach | 1.033 | 0.597 |
| descend | 1.605 | 0.765 |
| close | 0.600 | (none) |
| lift | 1.094 | 0.362 |
| place_transit | 1.880 | 0.427 |
| place_approach | 1.039 | 0.601 |
| lower | 1.594 | 0.782 |
| open | 0.452 | (none) |
| retract | 1.084 | 0.365 |

Summed over the phases, the means give 12.27 s of motion, of which 4.33 s is waiting for settle (about 35 %). The `transfers` check took 190.88 s of wall-clock time, and the whole script took 3 min 14 s.

## Unexpected or worth review

1. **The 50 mL seat xy errors are 0.92 to 1.55 mm, and two exceed the 1.5 mm per-side hole clearance.** The 15 mL errors are 0.52 to 0.79 mm. `tube_r50_src_1_3` and `tube_r50_src_2_3` are both at 1.55 mm. That is within the 2.0 mm criterion, so they count as seated. The task text, however, says that more than 1.5 mm means the tube is not in the hole. In `sim/cell_config.py`, RACK_50 has hole = 0.033 m, which is od + 3 mm. The renders show the tubes upright in their holes, and the tilt is at most 0.01°. The Main Reviewer may want to check how `seat_xy_err_mm` is measured, for example whether it uses the base point or the body frame, or whether the slot centre is offset.
2. **seat_z_err_mm is exactly −0.59 mm for all 36 tubes**, with both tube sizes and all fill levels giving the same value. This looks like a constant offset between the nominal seat height and where the tube actually rests, not noise.
3. The first transfer has a longer cycle (13.03 s, of which 3.28 s is transit from the start pose). So does the first 50 mL transfer (14.41 s). The other 50 mL cycles are 15.0 to 16.0 s.
4. Max neighbour move is 0.0 mm and the maximum tilt is 0.01° in every transfer.

## Renders (committed, each under 1 MB)

| file | bytes | SHA-256 | description |
|---|---|---|---|
| end_overview.png | 250191 | 09d81559091bb69eb8b4786497deef4e302cc188651ad328b8b89f75682b7c45 | One rack holds 24 orange-capped 15 mL tubes and another holds 12 white-capped 50 mL tubes. The other racks are empty. All tubes stand upright, none has fallen or left its slot, and the arm is raised above the table with the gripper open. |
| end_front.png | 186579 | 61af3322a002f8f4d1a1fa8768771d12130f4366cc2b87902b5a9cf32cf9cca4 | The full 4×6 rack of 15 mL tubes is in front and the full 3×4 rack of 50 mL tubes is on the right. Neither shows tilt. The source racks are empty, and the gripper is up and to the right, open. |
| end_top.png | 202319 | 125fc99d971c1f0f48fc9f78e337d077214f68f19f722e738a7db3efad721add | In the top view, the 15 mL rack is full with all 24 caps on the grid. The 50 mL rack is full but partly hidden under the arm, which is extended over it, as it would be after the last retract. Four racks are empty, and no tube is out of place. |

## Files

- `command.txt`, `env_sync.txt`, `log.txt`
- `transfer_check.json`: 76355 B, SHA-256 af64d969857e898a10f33f28abdd0117f27dadfe3aac5a0b8fa29967f6e17a6e
- `cell.xml`: 55447 B, SHA-256 f34d3406a250c8e40d36f5f00d6d4aa9cbbf283d9f7011800094e385ce68f077
- `end_overview.png`, `end_front.png`, `end_top.png` (see above)
