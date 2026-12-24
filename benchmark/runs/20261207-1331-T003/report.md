# T003 · Planned motion and grasp re-test: run report

- Task: T003 (`docs/tasks/T003-grasp-motion.md`)
- Date: 2026-12-07, 13:31 CET
- Git commit at run time: `df8fdcc` (`main`, run on branch `coord/T003`)
- Evidence type: simulation check (engineering, not a registered study)
- Outcome: **pass** under the criteria fixed in the task: 8/8 checks ran, P = 108 and K = 4. Final line: `8/8 checks ran; planned slots: 108/108; grasp tests passed: 4/4 (strict: 4/4)`.
- Wall clock: 24.59 s summed over the per-check times, and 24.8 s for the whole process (`time`).
- Environment: `uv pip install` reported `Checked 11 packages` and changed nothing. Its output is saved in `env_sync.txt`, because step 3's `tee` writes `log.txt` from the start of the check.

## Key numbers (from `grasp_check.json`)

**setup:** plan_margin_mm 2.0, transit_z_m 0.3, grasp_yaw_deg 45.0, home_in_family true, home_collisions [] (none).

**gripper_calibration:** identical to T002 (ctrl 0 → 85.14 mm … ctrl 250 → 0.50 mm).

**open_grip:** 15 mL ctrl 175.2; 50 mL ctrl 139.0.

**planned_reach:** r15_src 24/24, r15_dst 24/24, r15_aux 24/24, r50_src 12/12, r50_dst 12/12, r50_aux 12/12, so 108/108 slots. No slot failed and there were no `PlanError`s.

**grasp tests:**

| Test | Tube | pass | strict | rise_mm | slip_mm | tilt_deg | max_neighbour_move_mm | worst_neighbour | neighbour_tube_steps | arm_contact_steps | robot_contact_steps | by phase | first | sim_time_s |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 15ml_full | tube_r15_src_1_2 | true | true | 119.8 | 0.03 | 0.04 | 0.0 | tube_r15_src_1_0 | 0 | 0 | 0 | {} | null | 11.334 |
| 15ml_empty | tube_r15_src_1_3 | true | true | 120.0 | 0.11 | 0.01 | 0.0 | tube_r15_src_3_3 | 0 | 0 | 0 | {} | null | 11.392 |
| 50ml_full | tube_r50_src_1_1 | true | true | 119.5 | 0.09 | 0.09 | 0.0 | tube_r15_src_1_0 | 0 | 0 | 0 | {} | null | 11.347 |
| 50ml_empty | tube_r50_src_1_2 | true | true | 119.9 | 0.05 | 0.01 | 0.0 | tube_r15_src_1_0 | 0 | 0 | 0 | {} | null | 11.354 |

**tracking** (err_rad / wait_s per phase):

| Test | transit | approach | descend | lift |
|---|---|---|---|---|
| 15ml_full | 0.00113 / 1.00 | 0.00098 / 0.72 | 0.00097 / 0.76 | 0.00095 / 0.76 |
| 15ml_empty | 0.00112 / 1.00 | 0.00095 / 0.73 | 0.00095 / 0.77 | 0.00099 / 0.77 |
| 50ml_full | 0.00106 / 1.00 | 0.00096 / 0.74 | 0.00100 / 0.77 | 0.00097 / 0.76 |
| 50ml_empty | 0.00107 / 1.00 | 0.00096 / 0.75 | 0.00097 / 0.79 | 0.00096 / 0.79 |

No check had `ok: false`.

## T002 vs T003

| Test | T002 rise_mm | T003 rise_mm | T002 slip_mm | T003 slip_mm | T002 max_neighbour_move_mm | T003 max_neighbour_move_mm | T002 pass | T003 pass |
|---|---|---|---|---|---|---|---|---|
| 15ml_full | -0.0 | 119.8 | 20.29 | 0.03 | 18.27 | 0.0 | 0 | true |
| 15ml_empty | 0.0 | 120.0 | 8.78 | 0.11 | 10.44 | 0.0 | 0 | true |
| 50ml_full | -0.0 | 119.5 | 16.08 | 0.09 | 44.38 | 0.0 | 0 | true |
| 50ml_empty | 0.3 | 119.9 | 6.83 | 0.05 | 157.61 | 0.0 | 0 | true |
| Total | | | | | | | 0/4 | 4/4 |

## Images

- `grasp_15ml_full.png`: the target tube (full, orange cap) is held by its cap between the fingers, about 12 cm above the 15 mL source rack, with an empty slot below it. All neighbouring tubes are upright in their slots. The gripper and wrist are above the rack, not low over it.
- `grasp_15ml_empty.png`: the same scene with the empty tube held by its cap above the rack. The neighbours are upright and the arm is high above the rack.
- `grasp_50ml_full.png`: the full 50 mL tube (white cap) is held by its cap well above the 50 mL source rack. The other 11 tubes are upright, and the arm's elbow is off to the side, clear of the rack.
- `grasp_50ml_empty.png`: the empty 50 mL tube is held by its cap above the rack. The neighbours are upright and the arm is clear of the rack.

## Unexpected

- In both 50 mL tests and in 15ml_full, `worst_neighbour` is `tube_r15_src_1_0`, a 15 mL tube in the other rack. Every tube moved 0.0 mm, so this looks like the first tube picked from a tie rather than a real movement.
- Each test's `sim_time_s` is about 11.3 s, of which the convergence waits add up to about 3.2 s.
- Otherwise none.

## Files

All PNGs are single images under 1 MB and are committed with the run.

| File | Bytes | SHA-256 |
|---|---|---|
| `cell.xml` | 55447 | `f34d3406a250c8e40d36f5f00d6d4aa9cbbf283d9f7011800094e385ce68f077` (same as T002) |
| `grasp_15ml_full.png` | 293764 | `349f126718836f2738d60ed32b69fa726cca97bd375a77d8ec2ae84637b2d0dd` |
| `grasp_15ml_empty.png` | 302456 | `d161089e87dbdc270e097f7b5a9d03c7ee311e4eea3f18d43ccf2387f7d67435` |
| `grasp_50ml_full.png` | 218700 | `884d474c96f4aba2fc972f3a88b8cd2e61bf5598e40102f3102a850631a6fd0d` |
| `grasp_50ml_empty.png` | 220553 | `24ef593af67306a65656135213dd55b5b17ee08fa5c2d0df48d41e76312a2530` |
