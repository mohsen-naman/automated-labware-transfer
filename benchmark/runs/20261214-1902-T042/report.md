# T042: official renders of the bottle and cryovial top-card videos (D101)

- Task: `docs/tasks/T042-item-videos-render.md`, design `docs/T040-item-renders.md` §7 part 1
- Date: 14 December 2026. Bottles 19:02 to 20:54, cryovials 20:54 to 22:07 (`start_end.txt`)
- Code: main 93a9752, branch `coord/T042`. The bottles were replayed on T039d's commit 17d5a56 (`git archive` to `/tmp/mas_pi_T040_code_17d5a56`) with the current `tools/t040_*.py`. Blender 5.3.0, mujoco 3.8.1, numpy 2.2.6, macOS 26.7.3 (`env.txt`)
- Evidence type: rendered media from replayed, reviewed simulation runs (T039d bottles, T039f cryovials)
- **Outcome: pass.** Both replay steps matched their records (2/2 and 1/1). Both clips rendered, both usable, both under 20 MB, and every check below holds.

## bottles_job

- **Jobs chosen** (`bottles/replay_check.json`): bottle100 job 0 and bottle250 job 0 of T039d (seed base 39700000). Each is "the first job in the record with every transfer placed and no re-seat, recovery, check trip or gate failure". Record matched and setup matched for both.
- **Video:** `.worktrees/coord/benchmark/runs/20261214-1902-T042/bottles/bottles_job.mp4`, 62.8 s, 1885 frames, 10046817 bytes (10.05 MB, under 20 MB).
  - SHA-256 `8dd1602d83ae45c5ba2dd2d97df4fa3ce3bd7692adb1f4cc1fc64571083fa0a8`, recomputed, equal to the manifest.
- **Poster:** `bottles/bottles_job_poster.png`, SHA-256 `9a519ce99b135f880efee18f5549ecbfdf1bdbff15c3ddfddd36cf9a13525a0a`, recomputed, equal to the manifest. The start still `bottles_job_start.png` (not committed) has SHA-256 `cbb5b96685d84fce0af26a5a1ba95a68766300656107af2e99ad2f3eb4f65eee`.
- **`banned_on_screen`:** empty.
  - The on-screen strings are "100 mL bottle job", "250 mL bottle job", "2× speed", "5 bottles", "5 bottles to place" and "Simulation".
  - Ten per-bottle lines: "Bottle n of 5 placed · x mm from the slot centre", with 100 mL values 1.35, 1.13, 0.99, 0.72, 1.18 and 250 mL values 0.35, 1.20, 0.63, 0.64, 0.61.
  - Two end lines: "All 5 placed · worst 1.35 mm" and "All 5 placed · worst 1.20 mm".
- **`upright_check`:** ok. Worst tilt 0.129° (100 mL) and 0.144° (250 mL), limit 10°.
- **`view_check`:** 0 states with a rack cut, of 287 (100 mL) and 312 (250 mL).
- **End lines against the record:** I checked T039d's `jobs.jsonl` job 0 myself.
  - bottle100: 5/5 placed, worst 1.35 mm. The line reads "All 5 placed · worst 1.35 mm", equal.
  - bottle250: 5/5 placed, worst 1.20 mm. The line reads "All 5 placed · worst 1.20 mm", equal.
- **Stills:** I looked at the poster and at frames 10, 450, 940 and 1880.
  - Poster: the robot is at home and five 100 mL bottles are in their source rack, with the title "100 mL bottle job · 5 bottles · 2× speed" and "5 bottles to place".
  - Frame 10 (start): the same scene as the poster.
  - Frame 450 (middle): "Bottle 2 of 5 placed · 1.13 mm". A bottle is in the gripper over the destination, and two bottles stand in the 100 mL destination rack.
  - Frame 940: the 250 mL segment starts from its own setup.
  - Frame 1880 (end): "All 5 placed · worst 1.20 mm". Five 250 mL bottles are upright in their destination rack.

## cryo2_job

- **Job chosen** (`cryo2/replay_check.json`): job 0 of T039f (seed base 40000000), "the first job in the record with every transfer placed and no re-seat, recovery, check trip or gate failure (100 of 100 jobs are such)". Record matched and setup matched.
- **Video:** `.worktrees/coord/benchmark/runs/20261214-1902-T042/cryo2/cryo2_job.mp4`, 40.4 s, 1212 frames, 6753905 bytes (6.75 MB, under 20 MB).
  - SHA-256 `d987b3e25683d5e9b5c8378900c78b9658f59b13ee856bf127a4421c6683eb8f`, recomputed, equal to the manifest.
- **Poster:** `cryo2/cryo2_job_poster.png`, SHA-256 `4bd3ce7ae434d36d282f8168c8c268830409399f3cb75d3ce7f310a351ab8389`, recomputed, equal to the manifest. The start still (not committed) has SHA-256 `1ebd678a3857d1b96de7be08cd2783fd256b918ff7e4267e6b9347526f147d99`.
- **`banned_on_screen`:** empty.
  - The on-screen strings are "2 mL cryovial job", "10 cryovials", "10 cryovials to place", "2× speed" and "Simulation".
  - Ten per-vial lines: "Cryovial n of 10 placed · x mm from the slot centre", with values 0.15, 0.05, 0.25, 0.02, 0.11, 0.58, 0.08, 0.09, 0.05, 0.06.
  - The end line: "All 10 placed · worst 0.58 mm".
- **`upright_check`:** ok. Worst tilt 0.552° (`tube_c2_src_4_2`, state 89), limit 10°.
- **`view_check`:** 0 states with a rack cut, of 389.
- **End line against the record:** T039f `jobs.jsonl` job 0 has 10/10 placed, worst 0.58 mm, equal.
- **Stills:** I looked at the poster and at frames 10, 600 and 1205.
  - Poster: the robot is at home, with the title and "10 cryovials to place". The inset is a close view of the source rack full of vials.
  - Frame 10 (start): the inset is already turning and shows the source rack at its left edge with the robot base on the right. It is not centred on the rack as in the poster.
  - Frame 600 (middle): "Cryovial 5 of 10 placed · 0.11 mm". The arm is over the far shelf side and the inset shows the destination rack with vials.
  - Frame 1205 (end): "All 10 placed · worst 0.58 mm". The destination rack is full and the inset shows it from above.

## Notes

- I pulled the stills from the `.mp4` with Blender's sequencer (Standard view transform), because ffmpeg and OpenCV are not installed. They are kept in the session scratchpad, not in the run directory.
- Both logs show the MuJoCo "ARB_clip_control unavailable" depth warning.
- `_cell/cell.xml` (both parts, identical) is not committed, SHA-256 `1ace42660ea4b4707815fb37862405624fb4f62ebb602f4a454c347c5acb0001`.

## Files

- Committed: `report.md`, `env.txt`, `command.txt`, `start_end.txt`, `render_bottles_log.txt`, `render_cryo_log.txt`, and for each of `bottles/` and `cryo2/`: `render_manifest.json`, `replay_check.json`, `<clip>.json` and `<clip>_poster.png`.
- Not committed: the two `.mp4` files, the `*_start.png` stills and `_cell/`.
