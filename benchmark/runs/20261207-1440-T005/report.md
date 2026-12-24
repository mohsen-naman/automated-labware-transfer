# T005 · Supervisor gates: report

- **Task:** T005 (`docs/tasks/T005-gates.md`)
- **Date:** 2026-12-07, run started 14:40 local time
- **Git commit:** `a2b5e8a91a6675371580d95ee8d0a54ca4675f0f` (main, "Add the earlier supervisor's supervisor gates and task T005"), on branch `coord/T005`
- **Evidence type:** simulation check (engineering, not a registered study)
- **Environment:** Python 3.12.16, mujoco 3.8.1, numpy 2.2.6. `uv pip install -r requirements.txt` reported "Checked 11 packages" and changed nothing (`env_sync.txt`).
- **Outcome: PASS.** 5/5 checks ran, K = 36/36, F = 0 and D = 6/6.

Final log line: `5/5 checks ran; clean transfers succeeded: 36/36, false alarms: 0; faults detected in the expected phase (supervised): 6/6`

## Setup

| key | value |
|---|---|
| thresholds | gap_low_mm −2.5, gap_high_mm +2.0 (relative to the cap), hold_period_s 0.01, effort_nm 20.0, effort_ms 10, effort_joints [1, 2] (shoulder, elbow) |
| faults | missing, slip and blocked × (r15_src [1,2] → r15_dst; r50_src [1,1] → r50_dst). The blockers are `tube_r15_src_3_5` (15 mL) and `tube_r50_src_2_3` (50 mL) |
| expected_phase | missing: close; slip: lift or place_transit; blocked: lower or place_approach |
| clean_limit | null (no `--clean-limit`) |

## Wall-clock time per check

| check | ok | seconds |
|---|---|---|
| setup | yes | 0.27 |
| gripper_calibration | yes | 1.71 |
| open_grip | yes | 0.94 |
| clean | yes | 193.05 |
| faults | yes | 62.53 |
| whole script | | 4 min 18.7 s |

## Part A: clean transfers

| key | value |
|---|---|
| attempted / succeeded | 36 / 36 |
| false_alarms | 0 |
| grasp_gap_mm min / max | 19.76 / 33.76 |
| grasp gap by size (computed here from the events) | 15 mL 19.76–20.50 (cap 21 mm); 50 mL 33.07–33.76 (cap 34 mm) |
| release gap by size (computed here) | 15 mL 19.86–20.50; 50 mL 33.17–33.79 |
| cycle_s mean / min / max | 12.472 / 10.655 / 16.001 |
| transfers with `success: false` or gates_tripped | none |
| robot contact steps (sum) / max neighbour move / max seat xy | 0 / 0.0 mm / 1.55 mm |

The per-transfer cycle times are identical to T004 (`20261207-1355-T004`), so watching with the supervisor did not change the motion. The closest any clean grasp came to a gate limit was 1.26 mm above the lower limit: the 15 mL grasp at 19.76 mm, against a limit of 21 − 2.5 = 18.5 mm.

## Part B: injected faults (12 runs)

| fault | tube | supervised | first_trip (gate, phase) | in expected phase | halted | tube_final_pos_m | seated | max neighbour mm | robot contact steps | blocker move mm | blocker tilt ° |
|---|---|---|---|---|---|---|---|---|---|---|---|
| missing | tube_r15_src_1_2 | yes | grasp, close | yes | grasp: skipped slot | [-0.7, 0.7, -0.0001] | no | 0.0 | 0 | n/a | n/a |
| missing | tube_r15_src_1_2 | no | grasp, close | yes | none | [-0.7, 0.7, -0.0001] | no | 0.0 | 0 | n/a | n/a |
| missing | tube_r50_src_1_1 | yes | grasp, close | yes | grasp: skipped slot | [-0.7, 0.7, -0.0001] | no | 0.0 | 0 | n/a | n/a |
| missing | tube_r50_src_1_1 | no | grasp, close | yes | none | [-0.7, 0.7, -0.0001] | no | 0.0 | 0 | n/a | n/a |
| slip | tube_r15_src_1_2 | yes | hold, lift | yes | hold: halted | [0.4029, -0.379, 0.21] | no | 0.0 | 0 | n/a | n/a |
| slip | tube_r15_src_1_2 | no | hold, lift | yes | none | [0.5125, -0.5137, 0.0077] | no | 0.0 | 0 | n/a | n/a |
| slip | tube_r50_src_1_1 | yes | hold, lift | yes | hold: halted | [0.0499, -0.5251, 0.0039] | no | 0.0 | 0 | n/a | n/a |
| slip | tube_r50_src_1_1 | no | hold, lift | yes | none | [0.0499, -0.5251, 0.0039] | no | 0.0 | 0 | n/a | n/a |
| blocked | tube_r15_src_1_2 | yes | lower, place_approach | yes | lower: halted | [0.5042, -0.0192, 0.1832] | no | 0.04 | 0 | 0.59 | 0.07 |
| blocked | tube_r15_src_1_2 | no | lower, place_approach | yes | none | [0.5222, -0.0307, 0.0656] | no | 1.36 | 1145 (lower 955, open 190) | 1.39 | 3.11 |
| blocked | tube_r50_src_1_1 | yes | lower, place_approach | yes | lower: halted | [0.0526, 0.4757, 0.1888] | no | 0.01 | 0 | 0.59 | 0.01 |
| blocked | tube_r50_src_1_1 | no | lower, place_approach | yes | none | [0.0941, 0.4323, 0.1459] | no | 6.46 | 0 | 6.43 | 7.19 |

The summary counts are: supervised detected in expected phase 6/6; unsupervised runs that would have tripped 6/6. In the unsupervised runs the gates were logged and ignored. The table lists the first trip for each run. The full `gates_tripped` lists differ in three runs. In unsupervised missing, the hold gate also tripped in lift. In unsupervised blocked 50 mL, the hold gate also tripped in place_approach at a gap of 36.44 mm, as the tube was being pulled out of the grip.

### Supervisor event that tripped (supervised runs)

| fault | tube | gate | value | t (s) |
|---|---|---|---|---|
| missing | 15 mL | grasp | gap 0.4 mm | 7.126 |
| missing | 50 mL | grasp | gap 0.4 mm | 7.161 |
| slip | 15 mL | hold (lift) | gap 17.07 mm (grasp gate passed at 20.50, t 7.126) | 7.207 |
| slip | 50 mL | hold (lift) | gap 28.93 mm (grasp gate passed at 33.74, t 7.161) | 7.402 |
| blocked | 15 mL | lower | effort 21.1 Nm | 9.869 |
| blocked | 50 mL | lower | effort 23.0 Nm | 12.137 |

### What the supervisor avoided, by fault

- **missing:** No physical difference. The unsupervised run carried an empty gripper (gap 0.4 mm) through the whole place cycle (13.18 s for 15 mL, 15.53 s for 50 mL). The supervised run skipped the slot after 8.37 s and 8.43 s, which saved about 5 to 7 s. The tube's final pose [-0.7, 0.7, ...] is where the harness parks the removed tube.
- **slip, 15 mL:** Unsupervised, the tube dropped during carry and ended lying on its side (tilt 88.6°) at z 0.008 m, away from any slot. Supervised, the arm halted 81 ms after the grasp, with the tube still between the fingers at z 0.21 m and tilt 0.11°. Neither run disturbed a neighbour.
- **slip, 50 mL:** Nothing was avoided. Both runs end with the tube at the same pose [0.0499, -0.5251, 0.0039], tilt 0.01° and z err −0.59 mm. That matches the clean seated state, so this appears to be its own source slot. The tube slid out of the zero-friction grip early in the lift and dropped back into its hole before or as the hold gate tripped (t 7.402, 241 ms after the grasp).
- **blocked, 15 mL:** Unsupervised, the arm pressed on through lower and open. The result was 1145 robot contact steps, the blocker pushed 1.39 mm and tilted 3.11°, and the carried tube released tilted 9.83° on top of the blocker at z 0.066 m. Supervised, the arm halted in place_approach and retracted with the tube still held. There were 0 robot contacts, and the blocker moved 0.59 mm and tilted 0.07°.
- **blocked, 50 mL:** Unsupervised, the blocker was pushed 6.43 mm and tilted 7.19°, the carried tube was pulled from the grip and ended inverted (tilt 149.55°) at z 0.146 m, and the hold gate also tripped. Supervised, the arm halted and retracted with the tube held (z 0.189 m). The blocker moved 0.59 mm and tilted 0.01°.

## Unexpected or worth review

1. **The 50 mL slip fault was caught, but the supervisor could not change its outcome.** The tube had already fallen back into the source slot, so the supervised and unsupervised runs end in the same state. The test still counts it as detected in the expected phase, which is correct under the criteria. It does not, however, show the supervisor preventing anything in that case.
2. **There is little effort margin on the blocked trips:** 21.1 Nm for 15 mL and 23.0 Nm for 50 mL, against a 20 Nm threshold. `gates_check.json` does not record the peak shoulder or elbow effort on the clean transfers, so this run cannot show the margin on the false-alarm side.
3. **In both supervised blocked runs the blocker moved 0.59 mm.** That equals the constant −0.59 mm seat z offset seen in T004, so it may be the blocker settling into its seat rather than a push. This is not confirmed.
4. **Both blocked trips came in `place_approach`, not `lower`.** The blocker stands proud of the seat, so the carried tube meets it before the slow lower begins. Both phases are in the expected set.
5. **The supervised slip and blocked runs record carried contacts in `retract` or `settle`.** These are 15 mL blocked 165 and 50 mL blocked 85 in retract, and 50 mL slip 1010 in retract plus 200 in settle. These are the response steps after the halt. Contacts are not scored here.

## Files

- `command.txt`, `env_sync.txt`, `log.txt`
- `gates_check.json`: 101188 B, SHA-256 0a54e359a7ae883c257f1666252c8a98def59518ca8868363e40d41f058ee375
- `cell.xml`: 55447 B, SHA-256 f34d3406a250c8e40d36f5f00d6d4aa9cbbf283d9f7011800094e385ce68f077. This hash is identical to the T004 `cell.xml`.
- There are no images in this task.
