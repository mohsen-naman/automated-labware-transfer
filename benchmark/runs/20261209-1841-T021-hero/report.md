# T021 part 1 · Official 1080p render of the top video

- **Task:** `docs/tasks/T021-render-1080p.md`, part 1 only. Part 2 was not run, as instructed.
- **Date:** 9 December 2026, 18:41 to 21:44
- **Git commit (code):** fbdbe01 (main, with the T020b text changes merged)
- **Branch:** coord/T021, worktree `.worktrees/coord`
- **Evidence type:** rendered media from simulation runs (D24, D49, D50, D51, D54, D56). The two recorded jobs were replayed, checked against their rows, and the checked poses rendered in Blender.
- **Environment (`env.txt`):** mujoco 3.8.1, numpy 2.2.6, Blender 5.3.0, macOS 26.6.2 (25G83), Apple M4
- **Renderer (manifest):** Blender 5.3 EEVEE, 24 samples for the hero view, H.264 encoded by Blender, MEDIUM quality, 1500 kbit/s, 1920×1080 at 30 fps, `quick: false`
- **Outcome: pass. 1/1 clip rendered and usable, 10.79 MB** (under the 20 MB limit).

## Steps

1. **Replay check** (`check_log.txt`, `replay_check.json`):
   - "2/2 replays matched their records": T016-15 clean 0 and T016-50 clean 0, each 10 of 10 transfers completed.
   - The hero view check found 0 states with a rack cut (1986 states checked). The robot is never closer than 135.9 px to the image edge.
   - `on_screen` → hero → `job_summaries` holds "10 / 10 placed · worst 0.47 mm" (frames 894–938) and "10 / 10 placed · worst 0.26 mm" (frames 2033–2077), each 1.5 s.
   - The known NumPy matmul RuntimeWarnings appeared.
2. **Render** (`render_log.txt`, `render_manifest.json`):
   - Both replays matched again.
   - The last line reads "1/1 clips rendered, 1 usable, total 10.79 MB".
   - Wall time 10,949 s (3 h 02 min); the clip's `wall_s` is 10,945.6 s.
   - `hero_start.jpg` was written: 1920×1080, frame 0, no overlay. The manifest has a `start_still` entry for it, with bytes and SHA-256.

## Clip (from `render_manifest.json`)

| Clip | Cases | Outcome | Frames | video_s | Speed | wall_s |
|---|---|---|---|---|---|---|
| hero | T016-15 clean job 0, then T016-50 clean job 0 | 10/10 + 10/10 transfers completed (both replays matched) | 2078 | 69.3 | 2x | 10945.6 |

## Videos and stills

| File | Bytes | SHA-256 (matches manifest) |
|---|---|---|
| `benchmark/runs/20261209-1841-T021-hero/hero.mp4` (not committed) | 10,793,947 | 33efcba7afe71b1f8b951c357d2cd1a5cb29e5a817f5e21cc9f5bb92688e9408 |
| `hero_poster.jpg` | 266,396 | f07566daa73c884fa4a002284f162c6d3c790d2fe7d4c3a6ce1044ea0a5e1735 |
| `hero_start.jpg` | 243,405 | 51f8a1111b95c008d2545ff543d01401dcb377c64cc8d711d35750e3f39a56f8 |

Recomputed SHA-256: the video, poster and start still all match `render_manifest.json`. The video's duration, read with macOS AVFoundation, is 69.27 s, at 1920×1080.

## On-screen text check

- `replay_check.json` → `on_screen` → hero lists 27 distinct strings.
- None contains "\x4dAS", "supervisor", "checks off", "full system" or "Blender"; the script's own banned-word check also reports none.
- The strings are:
  - line 1: "15 mL job", "50 mL job", "10 tubes", "2× speed";
  - line 2: "Placed 0 / 10", the "Placed n / 10 · last x mm from the slot centre" lines, and the two "10 / 10 placed · worst … mm" lines;
  - the footer "Simulation".

## What I looked at

ffmpeg is not installed. Frames were taken with a scratch Swift script using macOS AVFoundation, at 0.2, 14.0, 29.0, 30.5, 50.0, 68.0 and 69.2 s. I looked at those, the poster and `hero_start.jpg`, plus full-size crops of the text, the footer and the tubes.

- **`hero_start.jpg`:**
  - Frame 0, no text.
  - Both source racks are full: 50 mL tubes with blue caps at the left, 15 mL tubes with orange caps at the front.
  - The other four racks are empty, and the robot is parked.
- **Poster:** the 15 mL job just after the first placement. Line 1 reads "15 mL job · 10 tubes · 2× speed"; line 2 reads "Placed 1 / 10 · last 0.47 mm from the slot centre".
- **0.2 s:** the start of the video. "Placed 0 / 10", the racks as in the start still.
- **14.0 s:** mid-job, 15 mL. "Placed 4 / 10 · last 0.06 mm from the slot centre"; the gripper is over the destination rack.
- **30.5 s:** the end-of-job hold. "10 / 10 placed · worst 0.47 mm"; ten 15 mL tubes in the destination rack, the arm moving away.
- **50.0 s:** mid-job, 50 mL. Line 1 reads "50 mL job · 10 tubes · 2× speed", line 2 "Placed 5 / 10 · last 0.19 mm from the slot centre".
- **68.0 s and 69.2 s:** the final hold. "10 / 10 placed · worst 0.26 mm"; ten 50 mL tubes in the destination rack, 2 left in the source.

## Checks against step 9 of the task

| Item | What I saw |
|---|---|
| **Overlay** | Two text lines at the top left, each on a translucent mid-grey rounded band (not black, not light), with white text, and a small "Simulation" at the bottom right. There is no bottom chart and no big number. |
| **Overview inset** | **There is no overview inset at the top right in any frame.** The manifest records `"inset": false` for the hero clip, and `tools/t014_render_compare.py` on main sets `"inset": False` for "hero" ("the hero view only"). So the render follows the reviewed code; the task text's "small overview inset" does not match it. Since there is no inset, no text can overlap it. |
| **Progress line** | "Placed n / 10" changes only at placements. The strings and their frames come from the records (`replay_check.json`). Each job ends on its 1.5 s "10 / 10 placed · worst … mm" hold, seen at 30.5 s and 68–69.2 s. |
| **Speed** | Line 1 reads "2× speed". |
| **Start still** | Both source racks full, the other four empty, no text. |
| **Liquid** | Smooth in a full-resolution crop, with no grain. |
| **Bench** | No monitor or keyboard anywhere. The background shows shelves, a sink and a centrifuge on the back counter. |

## Totals and wall time

- **Totals:** 1 clip, 10.79 MB, 69.3 s of video, 2078 frames.
- **Wall time:** 3 h 02 min for the render, plus about 1 min for the replay check. The wall time is not a criterion (Main Reviewer, 9 December 2026).
- **Other load on the machine during the render (D48; the owner allowed every free core this evening):**
  - **18:56 to about 19:25:** dev-T022 ran about 6 processes: 4 × `t008_study.py` and 2 × `identity.py`, each at about 83 % CPU, with a load average up to about 100.
  - **19:30 to 20:40:** T023 V2, 6 shards, in `.worktrees/coord-T023`.
  - **From 20:40:** T023 V2-15 and V2-50, 3 shards each (6 processes), still running when the render finished.

## Large files in the run directory (over 1 MB, not .mp4; not committed)

| Path | Bytes |
|---|---|
| `_poses_hero_hero.npz` | 1,901,742 |
| `_scene/meshes.npz` | 1,943,052 |

The `_bl_hero_hero/` folder holds the intermediate frames (each under 1 MB). It is not committed and was not deleted.

## Committed

- `report.md`, `command.txt`, `env.txt`, `check_log.txt`, `render_log.txt`;
- `render_manifest.json`, `replay_check.json`;
- `hero.json`;
- `hero_poster.jpg` and `hero_start.jpg`.

There is no `hero_replay.json` sidecar in this run.

## Problems

None that stop the run. Notes for the Main Reviewer:
1. **No overview inset:** the hero has no overview inset, which matches the code (`inset: False`) but not the task's description of the look.
2. **Text bands:** the text bands are translucent mid-grey rather than a "light" band. They are not black boxes. This is for the Main Reviewer to judge against the approved preview.
3. **Manifest task field:** `render_manifest.json` says `"task": "T014"` (the script's fixed value), not T021.
4. **Step 4 command:** step 4 ran in the background under `/usr/bin/time -p`, with a redirect instead of `tee`; the log content is the same (see `command.txt`).
