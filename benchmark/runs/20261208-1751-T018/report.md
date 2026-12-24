# T018 · Render the final version's videos in Blender (official render run)

- **Task:** `docs/tasks/T018-render-final-videos.md`
- **Date:** 8 December 2026, 17:51 to 19:56
- **Git commit (code):** 972393b (main; render code from 3e55765, reviewed in `docs/reviews/T014-review.md`)
- **Branch:** coord/T018, worktree `.worktrees/coord`
- **Evidence type:** rendered media from simulation runs (D24, D49, D50). Each side was replayed from its recorded run, checked against its row, and the checked poses were rendered in Blender.
- **Environment (`env.txt`):** mujoco 3.8.1, numpy 2.2.6, Blender 5.3.0, macOS 26.6.2 (25G83), Apple M4
- **Renderer (manifest):** Blender 5.3 EEVEE, samples hero 16 / overview 16 / close-up 8, H.264 encoded by Blender, MEDIUM quality, 600 kbit/s, 1280×720 at 30 fps, `quick: false`
- **Outcome: pass. 8/8 clips rendered, 8 usable, 13.94 MB in total.**

## Steps

1. Step 3, the replay check (`check_log.txt`, `replay_check.json`): **16/16 replays matched their records**, and every setup matched `study_setup.json`. That is 7 pairs × 2 sides, plus the 2 hero jobs with 10 of 10 transfers each. The check took 2 min 46 s.
2. Step 4, the render (`render_log.txt`, `render_manifest.json`): the run replayed every side again, and all 16 matched again. The last line reads "8/8 clips rendered, 8 usable, total 13.94 MB". The wall time was 7289 s (2 h 01 min); the per-clip `wall_s` sum to 7285.6 s. Nothing else heavy ran during the render.
3. Step 5, the file checks:
   - The SHA-256 of every `.mp4` and every poster matches `render_manifest.json`.
   - Every video's duration, read with AVFoundation, matches `video_s`.

## Clips (from `render_manifest.json`)

The speed segments in every fault clip are 2x base, 4x fast and 0.5x slow motion around the fault. The hero clip runs at 2x throughout.

| Clip | Cases (without the checks / with the checks) | Outcome without the checks | Outcome with the checks | Frames | video_s | Speed | wall_s |
|---|---|---|---|---|---|---|---|
| missing | T011-off / T011 missing 1 | silent_failure: placed (no tube) | completed: skipped, source empty | 497 | 16.6 | fast 4.0x, base 2.0x, slow 0.5x | 687.2 |
| slip_lift | T011-off / T011 slip_lift 3 | silent_failure: placed, 137.45 mm off | completed: put back and regrasp, 0.25 mm | 660 | 22.0 | fast 4.0x, base 2.0x, slow 0.5x | 1028.7 |
| slip_carry | T011-off / T011 slip_carry 1 | silent_failure: placed, 23.51 mm off | completed: re-seat, 0.86 mm | 827 | 27.6 | fast 4.0x, base 2.0x, slow 0.5x | 1093.5 |
| blocked | T011-off / T011 blocked 2 | unsafe: neighbour moved 15.0 mm, 1460 contact steps | completed: spare slot, 0.38 mm | 339 | 11.3 | fast 4.0x, base 2.0x, slow 0.5x | 467.3 |
| shifted | T011-off / T011 shifted 7 | silent_failure: placed, 3.78 mm off | completed: aim corrected, 0.25 mm | 226 | 7.5 | fast 4.0x, base 2.0x, slow 0.5x | 267.9 |
| safe_tilt | T011-off / T011 slip_carry 37 | silent_failure: placed, 58.07 mm off | safe_stop: operator called (lower), tube held | 636 | 21.2 | fast 4.0x, base 2.0x, slow 0.5x | 861.3 |
| safe_camera | T011-off / T011 slip_carry 5 | silent_failure: placed, 8.14 mm off, tilted | safe_stop: re-seat, then operator called (wrong_tube) | 679 | 22.6 | fast 4.0x, base 2.0x, slow 0.5x | 834.8 |
| hero | T016-15 clean job 0, then T016-50 clean job 0 | (no without-checks side) | 10/10 + 10/10 completed | 2108 | 70.3 | 2x | 2044.9 |

Totals:
- 8 clips, 13,936,379 bytes (13.94 MB), 199.1 s of video, 5972 frames.
- The largest clip is hero.mp4 at 5.12 MB. No clip comes near the 12 MB D24 limit (`over_d24_clip_limit` is false for all).
- `article/assets` held 8,383,933 bytes at render time.

## Videos

The videos are not committed (`.gitignore` excludes `*.mp4`).

| Video (not committed) | Bytes | SHA-256 (matches manifest) |
|---|---|---|
| benchmark/runs/20261208-1751-T018/missing.mp4 | 1,172,636 | d6301c67a074562d6eb1ea21ad29360918eb3e146dd6649cb19196c62fe4af22 |
| benchmark/runs/20261208-1751-T018/slip_lift.mp4 | 1,487,197 | 723c0760b2bd6961233cac1e946b6e029a8bba6867a2189fcc7210754e15d0a0 |
| benchmark/runs/20261208-1751-T018/slip_carry.mp4 | 1,839,056 | a79e0c382dda4fd5367be0804b82301f29e4f03df42dac8d5b5c2718fc9402e3 |
| benchmark/runs/20261208-1751-T018/blocked.mp4 | 797,568 | 3ccf65d191453107ad9242a65fc3c9b5a5f697f8515a382259abd39ad2e3b1dc |
| benchmark/runs/20261208-1751-T018/shifted.mp4 | 534,144 | b395dadfce2d8de5b2af7ffa5763468993e1474cb3d2f6e687a6d9dfd2dec4ae |
| benchmark/runs/20261208-1751-T018/safe_tilt.mp4 | 1,472,997 | 94fa81702a47af19452622e7cec8d07bdd9c60bfb93d004a353f3c3f369a5169 |
| benchmark/runs/20261208-1751-T018/safe_camera.mp4 | 1,514,065 | 1d6d5e5e98260d485c5eafe831d965bec105dce863c67963239dad76ad437f6d |
| benchmark/runs/20261208-1751-T018/hero.mp4 | 5,118,716 | 78d2ca000c2e5edc9b269f53bc40b9a823ec3b74796186d9dc4b280e673ea1e8 |

## What I looked at

### How I looked

ffmpeg is not installed, and I installed nothing. Instead, a scratch Swift script using AVFoundation (part of macOS) took the first frame (0.2 s), the middle frame and the last frame (end − 0.1 s) of each `.mp4`. I looked at those together with each poster and its three stills.

### Layout

Each fault clip shows four panels:
- top: two close-ups, "Without the checks" (red label) and "With the checks" (green label), with a speed badge ("0.5x slow motion", "2x" or "4x");
- bottom: two overviews, each with a brown fault caption and a dark caption saying what happens.

"Rendered in Blender from the simulation" appears in the bottom-right corner of the close-up row in every frame checked. I saw no task codes on screen in any frame. In the sidecars, task codes appear only in metadata fields (`study`, `run`), never in caption text.

### Per clip

- **missing:**
  - Poster and stills: the robot reaches into a 50 mL rack with an empty slot. Without the checks it "grasps nothing and carries on". With the checks "the camera sees the empty slot, so the robot skips it".
  - Last frame: the end cards read "Silent failure: no tube was placed, reported as success" and "Recovered: empty slot skipped, the next tube placed".
- **slip_lift:**
  - Fault still: a 15 mL tube slipping from the fingers during the lift.
  - Last frame: without the checks the tube lies on the table; with the checks it stands in the target rack.
  - End cards: "Silent failure: the tube fell over, 137 mm from its slot, reported as success" and "Recovered: placed 0.25 mm from the centre".
  - The the checks caption reads "the grip check feels the weak grip, so the robot puts the tube back and grasps it again".
- **slip_carry:**
  - Last frame: without the checks the 50 mL tube leans across the slot; with the checks it is upright.
  - End cards: "Silent failure: the tube fell over, 23.5 mm from its slot, reported as success" and "Recovered: placed 0.86 mm from the centre". The the checks caption mentions the re-seat.
- **blocked:**
  - Key still: without the checks the gripper pushes into a tube already in the target slot. With the checks the tube goes to another slot.
  - End cards: "Unsafe: the robot pushed into another tube; a neighbour moved 15.0 mm" and "Recovered: placed 0.38 mm from the centre".
- **shifted:**
  - The caption reads "the target rack has been moved 3.5 mm". Without the checks the robot "places at the old position"; with the checks "the camera measures the shift, so the robot corrects its aim".
  - End cards: "Silent failure: placed 3.8 mm off, reported as success" and "Recovered: placed 0.25 mm from the centre".
  - The 3.5 mm and 3.8 mm figures are consistent. The recorded shift is −3.53 mm; the rack jitter and the normal placement error account for the rest of the 3.78 mm.
- **safe_tilt:**
  - Stills: a 15 mL tube tilted in the fingers above the target rack. Without the checks it ends up lying on the rack. With the checks the arm stops and lifts clear with the tube still held.
  - End cards: "Silent failure: the tube fell over, 58.1 mm from its slot, reported as success" and "Made safe: stopped, tube still held, operator called" (amber).
- **safe_camera:**
  - Stills: a 50 mL tube being placed.
  - End cards: "Silent failure: placed 8.1 mm off, tilted, reported as success" and "Made safe: stopped, tube left in its slot untouched, operator called".
  - The the checks caption reads "the grip check calls for a re-seat, but the camera cannot confirm the tube, so the robot stops".
- **hero:**
  - A single 1280×720 hero view of the whole cell, labelled "With the checks", "15 mL tubes, job 1 of 2" or "50 mL tubes, job 2 of 2", "2x", and a "Placed n of 10" counter.
  - A caption appears after each placement, for example "Placed 0.47 mm from the slot centre".
  - The last frame shows "Placed 10 of 10" and the end card "10 of 10 placed, largest offset 0.26 mm, no check interventions".
  - The hero view check found 0 states with a rack cut off, and the robot never comes closer than 90.6 px to the image edge.

## Files in the run directory over 1 MB that are not .mp4 (not committed)

| Path | Bytes |
|---|---|
| `_poses_hero_hero.npz` | 1,901,265 |
| `_scene/meshes.npz` | 1,943,052 |

The render also left these intermediate files. None of them is committed; they stay on disk.
- 29 `_bl_<clip>_<side>_<view>/` frame folders: 13,966 files, 697 MB in total. Each frame is under 1 MB.
- 29 `_poses_*.npz` files, 0.15 to 1.9 MB each.
- `_scene/`.
- `cell.xml` (56 KB).

## Committed

- `report.md`, `command.txt`, `env.txt`, `check_log.txt`, `render_log.txt`;
- `render_manifest.json`, `replay_check.json`;
- 7 `*_replay.json` files and 8 `<clip>.json` sidecars;
- 8 posters and 21 stills (`.jpg`, each under 170 KB).

## Problems

None that stop the run. Three notes:
1. **NumPy warnings in the hero view check:** both the check and the render printed NumPy `RuntimeWarning`s (divide by zero, overflow, invalid value in matmul), at `tools/t014_render_compare.py:1339` and `:1328`. The check still finished: 0 states with a rack cut off, robot at least 90.6 px from the edge. In the render pass, the check reported `states_checked` 663, against 1986 in the check-only pass. This is worth a look by the Main Reviewer; I changed no code.
2. **slip_carry over its planned size:** at 1.84 MB, slip_carry is over the planned per-clip size (`over_target: true`, target 1.7 MB). It is far under the 12 MB D24 limit.
3. **Two command changes:**
   - Step 4 ran in the background under `/usr/bin/time -p`, with a redirect instead of `tee`; the log content is the same (see `command.txt`).
   - ffmpeg is not installed, so the frames were taken with macOS AVFoundation instead.
