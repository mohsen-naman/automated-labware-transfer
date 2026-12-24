# T027 · The five failure clips re-rendered in the full view

- **Task:** `docs/tasks/T027-failure-clips-full-view.md`.
- **Run by:** ALT Coordinator.
- **Date:** 10 December 2026, 01:10 to 03:05.
- **Commit:** `72ccf1d` on main, branch `coord/T027`.
- **Evidence type:** rendered media from simulation runs (D24, D49, D51, D54, D55, D59). The source records are `benchmark/runs/20261209-1930-T023-V2/cases.jsonl`.
- **Environment** (`env.txt`):
  - MuJoCo 3.8.1, numpy 2.2.6;
  - Blender 5.3.0 EEVEE;
  - macOS 26.6.2 (25G83), Apple M4.
- **Other load:** a T024 development agent shared the CPU during the run.
- **Outcome: pass.**
  - Replays: 5/5 matched their records.
  - Clips: 5/5 rendered, 5 usable, 12.87 MB in total.

## Clips

The clip details below come from `render_manifest.json`. Every clip is 1920 × 1080, 30 fps, H.264 at 1500 kbps. Each clip's outcome is the same in the replay and in the V2 record.

| Clip | Case | Outcome | Frames | Video s | MB | SHA-256 |
|---|---|---|---|---|---|---|
| v2_missing | missing 1 (50 mL) | completed: skipped, source empty | 329 | 11.0 | 1.80 | `98b2bc118e590d5e4da2341a21b4988896296cce9ae1f82a0b66b787cbf2bfb9` |
| v2_slip_lift | slip_lift 44 (15 mL) | completed: put back and regrasped, 0.09 mm | 367 | 12.2 | 2.11 | `95dca4ad42d0c123339ae0ea5c532ef5a1499f2774cef4a9de7c3d2bd59cf331` |
| v2_slip_carry | slip_carry 33 (50 mL) | completed: tilt check, tilt correction and re-seat, 0.88 mm | 861 | 28.7 | 4.63 | `1e111bc5a144b9803ed92da5840278ca94a06f2d2e064a7b4931ecb4c1c94a0e` |
| v2_moved | moved 13 (50 mL) | completed: placed with correction, 1.12 mm | 432 | 14.4 | 2.54 | `c6c2ee9eeb77f33a5d419052de88ae19393de23b3aa400219c81cd1d77c94c98` |
| v2_dne | blocked 2 (50 mL) | returned_reported: destination r50_dst [0, 3] occupied, tube returned to source, operator notified | 320 | 10.7 | 1.79 | `14989cb2bd2a3b891356f1cae0a2b7bf3ee18187f79e9594d7105bf290cc539e` |

**Poster SHA-256:**
- v2_missing: `ac47846f…4588`
- v2_slip_lift: `0a4a578a…774f`
- v2_slip_carry: `ebd1c45a…0653`
- v2_moved: `60cf0119…894e`
- v2_dne: `a3d3067c…727e`

The full hashes are in the manifest.

**Wall time per clip:**
- missing: 890 s
- slip_lift: 964 s
- slip_carry: 2654 s
- moved: 996 s
- dne: 791 s

The whole render ran from 01:14:00 to 02:59:01 (1 h 45 min). The replay check before it took about 3.5 min.

## Checks (step 5)

- **SHA-256:** I recomputed the hashes of 5 `.mp4`, 5 posters and 15 stills. All 25 match `render_manifest.json`.
- **Size:**
  - Each clip is under 20 MB; the largest is 4.63 MB.
  - All five together are 12.87 MB, under the 45 MB limit.
  - None is flagged `over_d24_clip_limit`.
- **Outcomes:** each replay's class equals its row in the T023 V2 `cases.jsonl`:
  - missing 1, slip_lift 44, slip_carry 33 and moved 13: completed;
  - blocked 2: returned_reported.

  The manifest clip entries carry no outcome field, so these classes come from `replay_check.json` and the logs.
- **On-screen text:** I checked every distinct string and caption under `on_screen` in `replay_check.json`. The clips have 14, 16, 19, 17 and 15 distinct strings, plus 2 captions each.
  - None contains "\x4dAS", "With", "Without", "supervisor", "checks off", "full system" or "Blender".
  - I searched case-insensitively. The tool's own scan agrees.
- **State order:**

  | Clip | States |
  |---|---|
  | v2_missing | FAILURE, RESPONSE, RECOVERED |
  | v2_slip_lift | RUNNING, FAILURE, RESPONSE, RECOVERED |
  | v2_slip_carry | RUNNING, FAILURE, RESPONSE ×3, RECOVERED |
  | v2_moved | RUNNING, FAILURE, RESPONSE, RECOVERED |
  | v2_dne | FAILURE, RESPONSE, MADE SAFE |

- **Large files:** the only file in the run directory over 1 MB that is not an `.mp4` is `_scene/meshes.npz`: 1,943,052 bytes, SHA-256 `d29398cad868f5f9a75a503231feade11291ab13cdace59cc330bb7e12da3b10`. It is the same file as in T026 and is not committed.

## Stills looked at

For each clip I looked at the poster and the three tool stills (fault, key, end). I also looked at frames taken directly from each `.mp4` with AVFoundation (ffmpeg is not installed). Those frames stayed in the scratchpad and are not committed.

Every frame shows the same fixed full-cell camera:
- the whole robot, the table with all racks, and the lab behind;
- "Simulation" bottom right;
- the two text lines top left on the translucent band;
- nothing that reads "the checks".

The rings are clearly visible at this scale.

**v2_missing**
- 0.2 s and 1.0 s (start): "FAILURE · tube missing from its slot". The robot is in its home pose. A red ring is on the empty slot of the 50 mL source rack, front left.
- 5.0 s: "RESPONSE · empty slot skipped" at 0.5×. The robot carries the next tube to the destination rack.
- Fault, key and poster: "RESPONSE · empty slot skipped". The red ring is on the empty slot and a green ring on the next tube.
- End: "RECOVERED · empty slot skipped · next tube placed". The tube stands in the destination rack and the robot is back near home.

**v2_slip_lift**
- 0.2 s (start): "RUNNING", robot at home.
- 1.7 s and fault: "FAILURE · grip weakens in the lift". The clip pauses while the gripper is over the 15 mL rack, with a red ring.
- 5.0 s: "RESPONSE · tube put back and grasped again" at 2×. A green ring is on the tube, back in its slot.
- Key and poster: "RESPONSE", with the gripper down at the source rack.
- End: "RECOVERED · put back, grasped again · 0.09 mm from the slot centre". The tube is in the destination rack.

**v2_slip_carry**
- 0.2 s (start): "RUNNING".
- 3.2 s and key: "FAILURE · grip weakening in the carry". The clip is paused, with a red ring on the tube in the gripper.
- Fault: "FAILURE" at 0.5×, an earlier frame without the ring.
- Poster: still "RUNNING", the tube carried at 0.5×.
- 6.0 s: "RESPONSE · tube shown to the camera". The arm holds the tube up at the left.
- 12.0 s: "RESPONSE · tube leans 19.9°, the wrist straightens it". The tube is held out sideways with two axis lines drawn.
- 22.0 s: "RESPONSE · tube picked up again to re-seat".
- End: "RECOVERED · tilt corrected, re-seated · 0.88 mm from the slot centre". The tube stands in the destination rack.

**v2_moved**
- 0.2 s (start): "RUNNING". The gripper places in the destination rack in its first place, back right of centre.
- 2.3 s, fault and key: "FAILURE · Rack moved". The first place is empty and outlined in orange. The rack now stands further back, near the back edge of the table.
- 5.0 s: "RESPONSE · camera search: rack found again". A green outline surrounds the rack in its new place.
- Poster: the gripper places into the rack at its new place, with the green outline.
- End: "RECOVERED · placed in its new position · 1.12 mm from the slot centre".
- Orientation: I checked a full-resolution crop (0.2 s, 2.3 s, 5.0 s). In the first place the rack shows 3 tubes across its front row; in its new place it shows 4 across. That fits a 90° turn, so the rack is turned in its new place, not unturned. The rack is small in this view, so the turn is less obvious than in the T026 close-up.

**v2_dne**
- 0.2 s and 1.5 s (start): "FAILURE · destination slot occupied". A red ring is on the tube already standing in the destination rack.
- 4.0 s, key and poster: "RESPONSE · tube returned to its source slot" at 0.5×. The gripper is down at the 50 mL source rack.
- Fault: "FAILURE" at 4×. The robot is above the table and the red ring is on the occupied slot.
- 7.0 s: "MADE SAFE · tube returned, operator notified". The gripper places the next tube beside the ringed one.
- End: "MADE SAFE · tube returned, operator notified · next tube placed". Two tubes are in the destination rack and the robot is back near home.

## Committed and not committed

**Committed:**
- report.md, env.txt, command.txt;
- check_log.txt, render_log.txt;
- render_manifest.json, replay_check.json;
- 5 sidecars (`v2_*.json`), 5 posters and 15 stills.

**Not committed, left on disk in the run directory:**
- the 5 `.mp4` files (hashes above);
- `_scene/`;
- the `_bl_v2_*_closeup` frame folders (about 446 MB of JPEG frames; the folder names keep "closeup" although the camera is the full view);
- `_poses_v2_*.npz`;
- `cell.xml`;
- the `v2_*_replay.json` files.

## Problems

None.

**Notes:**
- Both logs carry 18 numpy RuntimeWarnings (overflow, divide by zero, invalid value in matmul), all from `supervisor/vision.py` lines 55, 112, 125, 145, 282 and 325. They are the same as in T026, and the replays still matched.
- The manifest still has the `close_up` parameter block, and its `task` field reads "T014".
