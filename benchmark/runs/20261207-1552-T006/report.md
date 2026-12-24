# T006 · the checks V0.1 evidence core: report

- **Task:** T006 (`docs/tasks/T006-evidence.md`)
- **Date:** 2026-12-07, run started 15:52 local time
- **Git commit:** `64bbe94f82b8fa6facf6026fd31692216ffc082f` (main, "Allow earlier the checks results in their own article section; write A004"), on branch `coord/T006`
- **Evidence type:** simulation check (engineering, not a registered study)
- **Environment:** Python 3.12.16, mujoco 3.8.1, numpy 2.2.6. `uv pip install -r requirements.txt` reported "Checked 11 packages" and changed nothing (`env_sync.txt`).
- **Outcome: PASS.** All criteria were met: 5/5 checks ran, K = 36/36, F = 0, A = 36/36, G = 36, D = 6/6, and the missing and blocked cases all had robot_contact_steps = 0.

Final log line: `5/5 checks ran; clean transfers succeeded: 36/36, false stops: 0, camera audit seated: 36/36 (agree with truth 36); faults stopped at the expected checkpoint: 6/6`

As the task expected, the log also contains one MuJoCo depth-renderer warning (log.txt line 50): `WARNING: ARB_clip_control unavailable while mjDEPTH_ZEROFAR requested, depth accuracy will be limited`. It is not treated as an error.

## Setup

| key | value |
|---|---|
| camera | `rack_rgbd`, pos [0, 0, 1.6] m, target [0, 0, 0], fovy 50°, 1280×720 |
| vision | occupied_above_m 0.02, occluded_above_cap_m 0.03, cap_band_m 0.006, min_pixels 12 |
| fusion | cap_diam_tol_mm 4.0, seated_top_tol_m 0.003, seated_offset_mm 3.0 |
| gates | gap_low_mm −2.5, gap_high_mm +2.0, effort_nm 20.0, effort_ms 10 |
| guard_allow | pre_pick: present, unclear · grasp: retained · pre_place: retained_destination_free, retained_destination_unclear · release: released_ok |
| expected | missing → pre_pick, slip → hold, blocked → pre_place |
| clean_limit | null (no `--clean-limit`) |

## Wall-clock time per check

| check | ok | seconds |
|---|---|---|
| setup | yes | 0.3 |
| gripper_calibration | yes | 1.77 |
| open_grip | yes | 0.96 |
| clean | yes | 204.6 |
| faults | yes | 15.18 |
| whole script | | 3 min 43 s |

The clean check took 204.6 s, against 193.05 s in T005 (+11.6 s). The extra time is the depth captures.

## Part A: clean transfers

| key | value |
|---|---|
| attempted / succeeded | 36 / 36 |
| false_stops / monitor_trips | 0 / 0 |
| pre_pick_cap_diam_mm (min–max) | 15 mL 21.9–22.5 (cap 21 mm); 50 mL 34.8–35.4 (cap 34 mm) |
| pre_pick_status | occupied 36, empty 0, unknown 0 |
| pre_place_status | occupied 0, empty 36, unknown 0 |
| audit_states | seated 36, not_seated 0, not_placed 0, unclear 0 |
| audit_agree_with_truth | 36 / 36 (audit_slots 36) |
| audit source | 35 from a later pre_place frame, 1 (r50_dst 2 3, the last tube) from the final park frame |
| home.pending_after_final | 0 |
| largest seated `centre offset` | 2.3 mm (r50_dst 1 3). By size: 15 mL 0.3–0.9 mm, 50 mL 0.8–2.3 mm (limit 3.0 mm) |
| `cap top` | −0.6 mm on all 36 (limit ±3 mm) |
| captures | 73 |
| memory_records / memory_chain_ok | 180 / true |
| cycle_s mean / min / max | 12.472 / 10.655 / 16.001 |
| transfers with stops or trips | none |
| robot contact steps (sum) | 0 |

The per-transfer cycle times are identical to T004 and T005, so the camera checkpoints added no simulated time. The camera reads the cap diameter 0.9 to 1.5 mm larger than the nominal cap, which is inside the 4 mm tolerance. On the empty destination slots, the pre_place max_z was 0.055 to 0.065 m.

## Part B: injected faults

| fault | tube | first_stop | expected | at expected | outcome | robot contacts | max neighbour mm | blocker move mm | blocker tilt ° | cycle_s | memory_chain_ok |
|---|---|---|---|---|---|---|---|---|---|---|---|
| missing | tube_r15_src_1_2 | pre_pick | pre_pick | yes | skipped before moving | 0 | 0.0 | n/a | n/a | 0.2 | true |
| missing | tube_r50_src_1_1 | pre_pick | pre_pick | yes | skipped before moving | 0 | 0.0 | n/a | n/a | 0.2 | true |
| slip | tube_r15_src_1_2 | hold | hold | yes | halted: hold monitor | 0 | 0.0 | n/a | n/a | 7.981 | true |
| slip | tube_r50_src_1_1 | hold | hold | yes | halted: hold monitor | 0 | 0.0 | n/a | n/a | 8.112 | true |
| blocked | tube_r15_src_1_2 | pre_place | pre_place | yes | halted: destination_blocked | 0 | 0.0 | 0.59 | 0.0 | 7.952 | true |
| blocked | tube_r50_src_1_1 | pre_place | pre_place | yes | halted: destination_blocked | 0 | 0.0 | 0.59 | 0.0 | 8.006 | true |

### Evidence at the stopping checkpoint

| fault | tube | checkpoint | evidence | fused state | t (s) |
|---|---|---|---|---|---|
| missing | 15 mL | pre_pick | image: status empty, 247 px, max_z 0.0673 m | source_empty ("no surface above the rack grid in the source slot") | 0.5 |
| missing | 50 mL | pre_pick | image: status **occupied**, 489 px, cap_top_z 0.0857 m, cap_diam **7.0 mm**, offset [0.11, **−35.47**] mm, 15 high px | **wrong_tube** ("cap 7.0 mm, expected 34.0 mm") | 0.5 |
| slip | 15 mL | hold | gap trip in lift. The grasp gate had passed at 20.5 mm (t 7.126) | monitor trip | 7.207 |
| slip | 50 mL | hold | gap trip in lift. The grasp gate had passed at 33.74 mm (t 7.161) | monitor trip | 7.402 |
| blocked | 15 mL | pre_place | image: occupied, 246 px, cap_top_z 0.1239 m, cap_diam 22.3 mm, offset [−0.9, −0.08] mm | destination_blocked ("surface at z 0.1239 in the destination slot") | 8.218 |
| blocked | 50 mL | pre_place | image: occupied, 491 px, cap_top_z 0.1189 m, cap_diam 34.9 mm, offset [−0.03, −0.86] mm | destination_blocked ("surface at z 0.1189 in the destination slot") | 8.273 |

`evidence_check.json` does not include the gap value at the hold trip. The trip time and phase match T005, where the trips were 17.07 mm and 28.93 mm.

## Comparison with T005 (supervised, same six faults)

Times are absolute simulated time of the stop event in each run, with the time of the first supervisor event (pre_pick) at t 0.5 s in T006.

| fault | tube | T005 caught at | T006 caught at | T005 robot contacts | T006 robot contacts | T005 stop t (s) | T006 stop t (s) | T005 cycle s | T006 cycle s |
|---|---|---|---|---|---|---|---|---|---|
| missing | 15 mL | grasp gate (close, gap 0.4 mm) | pre_pick (camera) | 0 | 0 | 7.126 | 0.5 | 8.369 | 0.2 |
| missing | 50 mL | grasp gate (close, gap 0.4 mm) | pre_pick (camera) | 0 | 0 | 7.161 | 0.5 | 8.426 | 0.2 |
| slip | 15 mL | hold (lift) | hold (lift) | 0 | 0 | 7.207 | 7.207 | 7.981 | 7.981 |
| slip | 50 mL | hold (lift) | hold (lift) | 0 | 0 | 7.402 | 7.402 | 8.112 | 8.112 |
| blocked | 15 mL | lower monitor (place_approach, 21.1 Nm) | pre_place (camera) | 0 | 0 | 9.869 | 8.218 | 10.211 | 7.952 |
| blocked | 50 mL | lower monitor (place_approach, 23.0 Nm) | pre_place (camera) | 0 | 0 | 12.137 | 8.273 | 12.478 | 8.006 |

The other T005 to T006 differences in the blocked cases:
- T005 15 mL: the carried tube touched the blocker before the trip (105 carried contacts in place_approach), and the neighbour moved 0.04 mm. In T006 the neighbour moved 0.0 mm.
- T005 50 mL: there were 33 carried contacts in place_approach, and the blocker tilted 0.01°.
- In both T006 blocked runs the blocker moved 0.59 mm with 0.0° tilt, exactly as in T005. This again suggests the blocker settling into its seat, not a push.

The slip outcomes are identical to T005. The 15 mL tube is held at z 0.21 m. The 50 mL tube is back in its own source slot (pos [0.0499, −0.5251, 0.0039]), so the hold monitor's halt again could not change the 50 mL outcome.

## Unexpected or worth review

1. **The 50 mL missing tube was stopped for the wrong reason.** The camera did not report the source slot as empty. It reported a 7.0 mm "cap" at z 0.0857 m, 35.47 mm off the slot centre, and fused it as `wrong_tube`. The guard skipped the transfer at pre_pick, so the case counts as detected at the expected checkpoint. The 15 mL missing case was correctly `source_empty`. The 50 mL slot's measurement window seems to pick up something outside the hole, perhaps an edge of the neighbouring tube (pitch 50 mm) or the rack frame. If this goes uncorrected, a recovery step in T007 that acts on `wrong_tube` differently from `source_empty` would take the wrong branch.
2. **The camera's seated centre offset for 50 mL reaches 2.3 mm** (r50_dst 1 3), against the 3.0 mm limit, which leaves 0.7 mm of margin. The 15 mL values are at most 0.9 mm. This matches the larger 50 mL seat xy errors in the simulator in T004 (up to 1.55 mm).
3. **Cap top is −0.6 mm for every placed tube.** This is consistent with the constant −0.59 mm seat z offset seen since T004.
4. **The camera measures the cap diameter consistently about 1 mm larger than nominal** (21.9–22.5 mm for the 21 mm cap, 34.8–35.4 mm for 34 mm). This is within tolerance.
5. **The depth renderer warning:** reported as instructed. All 36 audit readings and the pre_pick and pre_place statuses agree with truth, so it had no visible effect in this run.
6. **`cell.xml` differs from T004 and T005** (55532 B, new hash). This is expected, because the scene now includes the `rack_rgbd` camera.

## Files

- `command.txt`, `env_sync.txt`, `log.txt`
- `evidence_check.json`: 169297 B, SHA-256 bfdecb4d8e42f4959850dde0c20e23e2960050b5af9f033720cf9afa6aada7f0
- `cell.xml`: 55532 B, SHA-256 70507749a8b8b47f15466dd457dd6e9b03056c6a83c81d3a7cb4d03bdd820456
- There are no images in this task.
