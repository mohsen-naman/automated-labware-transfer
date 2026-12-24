# T026 · Failure clips at 1080p from the final system's runs (T023 V2)

- **Task:** `docs/tasks/T026-failure-clips-v2.md`
- **Run by:** ALT Coordinator.
- **Date:** started 9 December 2026 at 23:10, finished 10 December 2026 at 00:45.
- **Commit:** `728c54e` on main; branch `coord/T026`.
- **Evidence type:** rendered media from simulation runs (D24, D49, D51, D54, D55, D59). The source records are in `benchmark/runs/20261209-1930-T023-V2/cases.jsonl`.
- **Environment** (`env.txt`):
  - MuJoCo 3.8.1 and numpy 2.2.6;
  - Blender 5.3.0, EEVEE, 16 samples in close-up;
  - macOS 26.6.2 (25G83), Apple M4.
- **Outcome: pass.**
  - Replay: 5/5 replays matched their records.
  - Render: 5/5 clips rendered, 5 usable, 12.94 MB in total.

## Clips

From `render_manifest.json`. Every clip is 1920 × 1080, 30 fps, H.264 at 1500 kbps.

| Clip | Case | Outcome (replay = V2 record) | Frames | Video s | MB | SHA-256 |
|---|---|---|---|---|---|---|
| v2_missing | missing 1 (50 mL) | completed (skipped: source empty) | 329 | 11.0 | 1.86 | `77f91783a85e702f6879a6026b9af03131c6217ea23b5664ac28840a2287e9c3` |
| v2_slip_lift | slip_lift 44 (15 mL) | completed (put back and regrasp, 0.09 mm) | 367 | 12.2 | 2.24 | `0b06a32284fab9ef8d13147836a4e31cabb1ca002b09245bade4472eb4231034` |
| v2_slip_carry | slip_carry 33 (50 mL) | completed (tilt check, tilt correct, re-seat, 0.88 mm) | 861 | 28.7 | 4.83 | `c1431dca37d5d8867fc6477b1895e8dc47c5b37d5c0dbe9fc91d5bbbe7825cec` |
| v2_moved | moved 13 (50 mL) | completed (placed with correction, 1.12 mm) | 432 | 14.4 | 2.29 | `71b9d38e55c89c2f9ac90db836b43e946bdaf30726bc30ea5b0d837858d6981e` |
| v2_dne | blocked 2 (50 mL) | returned_reported (destination r50_dst [0, 3] occupied, returned to source, operator notified) | 320 | 10.7 | 1.73 | `08a2ed6c96905c670e586f2aefe23ef37ed193916a829004740f2e62812f9a7a` |

The posters have these SHA-256 values:
- v2_missing `44bdc599…c838e`;
- v2_slip_lift `12a98a7b…0d3cc`;
- v2_slip_carry `d0d55457…5b234`;
- v2_moved `d2d27f8a…db88`;
- v2_dne `144bf553…bd1b71`.

The full values are in the manifest.

**Wall time:**
- missing 733 s;
- slip_lift 1144 s;
- slip_carry 2106 s;
- moved 824 s;
- dne 794 s.

The render ran from 23:11:32 to 00:44:57 (1 h 33 min). The replay check before it took under 1 min.

## Checks (step 5)

- **SHA-256:** I recomputed the hashes of all 5 `.mp4`, 5 posters and 15 stills. All 25 match `render_manifest.json`.
- **Size:** each clip is under 20 MB; the largest is 4.83 MB. The five together are 12.94 MB, under the 45 MB limit.
- **Outcomes:** each replay's class matches its row in the T023 V2 `cases.jsonl`:
  - missing 1, slip_lift 44, slip_carry 33 and moved 13 are completed;
  - blocked 2 is returned_reported.

  The manifest's clip entries have no outcome field. The outcomes are in `replay_check.json` (replays) and in the logs.
- **On-screen text:** I checked every distinct string and caption under `on_screen` in `replay_check.json` (14, 16, 19, 17 and 15 distinct strings, plus 2 captions per clip).
  - None contains "\x4dAS", "With", "Without", "supervisor", "checks off", "full system" or "Blender".
  - I searched with and without case sensitivity.
  - The tool's own scan also found none.
- **State order:**
  - v2_missing: FAILURE, RESPONSE, RECOVERED.
  - v2_slip_lift: RUNNING, FAILURE, RESPONSE, RECOVERED.
  - v2_slip_carry: RUNNING, FAILURE, RESPONSE (×3), RECOVERED.
  - v2_moved: RUNNING, FAILURE, RESPONSE, RECOVERED.
  - v2_dne: FAILURE, RESPONSE, MADE SAFE.
- **Large files:** one file in the run directory, apart from the `.mp4` files, is over 1 MB:
  - `_scene/meshes.npz`: 1,943,052 bytes, SHA-256 `d29398cad868f5f9a75a503231feade11291ab13cdace59cc330bb7e12da3b10`.

  It is not committed.

## Stills looked at

For each clip I looked at the poster and the three tool stills (fault, key, end). I also took frames straight from each `.mp4` with AVFoundation, because ffmpeg is not installed; those frames stay in the scratchpad and are not committed. On every frame:
- "Simulation" is at the bottom right;
- the two text lines are at the top left on the translucent band;
- nothing reads "the checks".

**v2_missing**
- **0.2 s (start):** "FAILURE · tube missing from its slot". The empty front-left slot of the 50 mL source rack is ringed in red.
- **1.0 s:** the same view, closer.
- **Fault, key and poster:** "RESPONSE · empty slot skipped", in 0.5× slow motion. The red ring stays on the empty slot, and a green ring marks the next tube.
- **8.0 s and end:** "RECOVERED · empty slot skipped · next tube placed". The tube stands in the destination rack.
- **Note:** the gripper is not in view in any of these frames. The close-up stays on the slots.

**v2_slip_lift**
- **0.2 s (start):** "RUNNING", an overview of the 15 mL rack.
- **1.7 s and fault:** "FAILURE · grip weakens in the lift". The clip pauses on the gripper holding the tube, with a red ring.
- **Key and poster:** "RESPONSE · tube put back and grasped again". The gripper is at the source slot.
- **5.0 s:** the same state at 2×. A green ring marks the tube back in the source rack.
- **9.5 s and end:** "RECOVERED · put back, grasped again · 0.09 mm from the slot centre". The tube is in the destination rack.

**v2_slip_carry**
- **0.2 s (start):** "RUNNING", an overview.
- **3.2 s, fault and key:** "FAILURE · grip weakening in the carry". The 50 mL tube hangs from the gripper, ringed in red.
- **6.0 s:** "RESPONSE · tube shown to the camera", at 1×. The tube is held up near the arm.
- **12.0 s:** "RESPONSE · tube leans 19.9°, the wrist straightens it". A side view of the held tube, with two axis lines drawn.
- **22.0 s:** "RESPONSE · tube picked up again to re-seat".
- **26.0 s and end:** "RECOVERED · tilt corrected, re-seated · 0.88 mm from the slot centre". The tube stands upright in the destination slot.

**v2_moved**
- **0.2 s (start):** "RUNNING". The gripper works at the destination rack in its first place; the rack's long side runs front to back.
- **2.3 s and fault:** "FAILURE · Rack moved". The first place is empty, outlined in orange. The rack now stands to the right, turned 90°, with its long side running left to right.
- **5.0 s, key and poster:** "RESPONSE · camera search: rack found again". A green outline is drawn around the turned rack in its new place, and the gripper places there.
- **11.0 s and end:** "RECOVERED · placed in its new position · 1.12 mm from the slot centre". This is a close-up of the rack; at 11.0 s a tube is blurred in motion above it, at 4×.
- **Rack orientation:** the rack is turned in its new place, not unturned.

**v2_dne**
- **0.2 s, 1.5 s and fault:** "FAILURE · destination slot occupied". A red ring marks the tube already standing in the destination slot.
- **4.0 s, key and poster:** "RESPONSE · tube returned to its source slot", in 0.5× slow motion. The gripper puts the tube back in the source rack.
- **7.0 s:** "MADE SAFE · tube returned, operator notified". The gripper carries the next tube to the destination rack.
- **End:** "MADE SAFE · tube returned, operator notified · next tube placed". Two tubes stand in the destination rack, and the occupying tube is still ringed.

## Committed and not committed

**Committed:**
- report.md, env.txt, command.txt;
- check_log.txt and render_log.txt;
- render_manifest.json and replay_check.json;
- the 5 sidecars (`v2_*.json`), the 5 posters and the 15 stills.

**Not committed:**
- the 5 `.mp4` files (hashes above);
- `_scene/` (the large file listed above, plus scene.json);
- the `_bl_v2_*_closeup` frame folders, about 278 MB of JPEG frames;
- `_poses_v2_*.npz`;
- `cell.xml` and the `v2_*_replay.json` files.

The task's commit list does not name `cell.xml` or the `v2_*_replay.json` files, so they stay on disk in the run directory.

## Problems

None.

**Notes:**
- Both logs carry 18 numpy RuntimeWarnings (overflow, divide by zero and invalid value in matmul) all from `supervisor/vision.py` (lines 55, 112, 125, 145, 282, 325). They appear in the check pass and in the render pass. Every replay still matched its record.
- MuJoCo printed "ARB_clip_control unavailable … depth accuracy will be limited".
- The manifest's `task` field says "T014", because the render tool is shared.
