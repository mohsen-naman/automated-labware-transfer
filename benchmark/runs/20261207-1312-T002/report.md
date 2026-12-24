# T002 · Build and check the tube-handling cell: run report

- Task: T002 (`docs/tasks/T002-cell.md`)
- Date: 2026-12-07, 13:12 CET
- Git commit at run time: `3c88780` (`main`, run on branch `coord/T002`)
- Evidence type: simulation check (engineering, not a registered study)
- Outcome: **partial**. The script ran all 9 checks and exited with code 0, but **0 of the 4 grasp tests passed**. Its final line was `9/9 checks ran; grasp tests passed: 0/4`, and the run took 12.8 s.
- Environment: `uv pip install` reported `Checked 11 packages`. Nothing was installed or changed.

## Key numbers (from `cell_check.json`)

**build:** nq 266, nv 230, nu 7, nbody 65, ngeom 284, 36 tubes, compile 0.264 s, timestep 0.001 s, 3,919 steps/s, realtime factor 3.9.

**settle:** max_xy_drift_mm 0.0 (worst tube `tube_r15_src_2_0`), max_tilt_deg 0.01, tubes_tilted_over_5deg 0.

**reach:** every slot in every rack is reachable. Worst IK position error 0.099 mm.

| Rack | Reachable / slots | Unreachable | Worst pos err (mm) |
|---|---|---|---|
| r15_src | 24/24 | none | 0.087 |
| r15_dst | 24/24 | none | 0.096 |
| r15_aux | 24/24 | none | 0.099 |
| r50_src | 12/12 | none | 0.090 |
| r50_dst | 12/12 | none | 0.086 |
| r50_aux | 12/12 | none | 0.060 |

**gripper_calibration** (ctrl → inner_gap_mm): 0 → 85.14, 25 → 77.82, 50 → 70.11, 75 → 62.03, 100 → 53.64, 125 → 44.98, 150 → 36.11, 175 → 27.06, 200 → 17.89, 225 → 8.66, 250 → 0.50.

**grasp tests** (all `ok: true`, all `pass: 0`):

| Test | Tube | open_ctrl | rise_mm | slip_mm | tilt_deg | max_neighbour_move_mm | neighbour_tube_steps | arm_contact_steps | first contact |
|---|---|---|---|---|---|---|---|---|---|
| 15ml_full | tube_r15_src_1_2 | 175.2 | -0.0 | 20.29 | 0.00 | 18.27 | 0 | 2114 | forearm_link ↔ r15_src @ 0.501 |
| 15ml_empty | tube_r15_src_1_3 | 175.2 | 0.0 | 8.78 | 0.01 | 10.44 | 0 | 2163 | forearm_link ↔ r15_src @ 0.501 |
| 50ml_full | tube_r50_src_1_1 | 139.0 | -0.0 | 16.08 | 19.15 | 44.38 | 0 | 2700 | upper_arm_link ↔ tube_r50_src_0_3 @ 0.501 |
| 50ml_empty | tube_r50_src_1_2 | 139.0 | 0.3 | 6.83 | 41.53 | 157.61 | 0 | 2700 | upper_arm_link ↔ tube_r50_src_0_3 @ 0.501 |

No check had `ok: false`, so no `error` fields were recorded.

## Images

- `camera_overview.png`: the whole cell seen from above at an angle. The UR5e stands upright with the gripper raised and open. The six racks are on the table: the 15 mL source (orange caps) and 50 mL source (white caps) are full, and the other four are empty. Nothing looks wrong.
- `camera_front.png`: the table from the front. The two full source racks are on the left and the empty racks are in the middle and right. The robot base partly hides a rack behind it, and the gripper is at the top edge of the frame. Nothing looks wrong.
- `camera_top.png`: the cell from directly above. All six racks and the arm are visible, the 15 mL source is top right and the 50 mL source is middle right. Nothing looks wrong.
- `grasp_15ml_full.png`: the 15 mL source rack in close-up after the test. The robot's wrist and forearm are down on top of the rack and the gripper is not visible around any cap. Several caps near the arm are pushed together and tilted, and some appear to intersect.
- `grasp_15ml_empty.png`: almost the same scene. The wrist and forearm are on top of the 15 mL rack, several tubes at the back are leaning, and the gripper is not around the target cap.
- `grasp_50ml_full.png`: the 50 mL source rack after the test. The arm (elbow and upper arm) is pressed against the rack, most tubes are knocked over at large angles, and one tube lies across the rack edge. The gripper is not around a cap.
- `grasp_50ml_empty.png`: the same as the 50 mL full test. Tubes lean far out of their slots and the arm rests against the rack. The gripper is not visible near the target cap.

## Unexpected

- In all four grasp tests, the first contact was between the arm and a rack or a neighbouring tube: `forearm_link` against the `r15_src` rack, or `upper_arm_link` against `tube_r50_src_0_3`. It happened at t = 0.501 s, before any finger touched the target. The arm was then in contact for 2,114 to 2,700 steps. The reach check (IK at each slot) passed for all 108 slots, but the path to those poses, or the arm configuration the IK chose, appears to sweep the arm through the racks.
- `neighbour_tube_steps` is 0 in every test even though neighbouring tubes moved by up to 157.61 mm. They were pushed by the arm, which that counter apparently does not count.
- Simulation speed with 36 tubes is 3.9× real time, at 0.001 s per step, down from about 340× for the bare UR5e at 0.002 s in T001.

## Files

All PNGs are single images under 1 MB and are committed with the run.

| File | Bytes | SHA-256 |
|---|---|---|
| `cell.xml` | 55447 | `f34d3406a250c8e40d36f5f00d6d4aa9cbbf283d9f7011800094e385ce68f077` |
| `camera_overview.png` | 258020 | `1ead8b9f83aa1209fd49882629fdb0104b0e94ae07df6001e4c7619ddeacf7f4` |
| `camera_front.png` | 184739 | `628ca8ad5c376837598b50f95e8a5b9c01a6c145307fa5f413ba88ef35218677` |
| `camera_top.png` | 175440 | `d49327294d81402a3c10e627ed99fee3c7277d75b41efe84a64654f390d8fdb1` |
| `grasp_15ml_full.png` | 280693 | `5b73560ab3d015faf2c8f8aa239e5526d0ca1852f867a88812856e21cb6c2fc1` |
| `grasp_15ml_empty.png` | 288197 | `2820306fbf0d7600ccda068183a8a173c9b15706c0c8d64adac1f6ada62426d0` |
| `grasp_50ml_full.png` | 184116 | `ac5f4fb8a97d5b9a7fbe886207ee1c48b0b5a430da0ecf08887ee746236d7f46` |
| `grasp_50ml_empty.png` | 193692 | `695033228a1b3eb8d89ae4f45b4088c4f450be9982e42bda5ce443e7b26c8da8` |
