# T047b: official renders (the tube top video, the cryovial "destination not empty" clip and the 250 mL bottle "plate moved" clip)

- **Task:** T047 (`docs/tasks/T047-renders-hero-and-item-clips.md`), run again as T047b in a fresh run directory on the Main Reviewer's go (16 Dec 2026, after T046c). The earlier incomplete run `20261215-2136-T047` is kept unchanged.
- **Date:** 16 Dec 2026, 04:46 to 09:06 CET (4 h 20 min wall time).
- **Branch:** `coord/T047b`, created from `main` d939416.
- **Commands:** `command.txt` (the same text as `run.sh`). Each step ran under `nice -n 10`, one after the other. Nothing else of mine ran at the same time.
- **Environment:** `env.txt` (Python 3.12.16, mujoco 3.8.1, numpy 2.2.6, Blender 5.3.0, macOS 26.7.3).
- **Evidence type:** rendered media from replayed, reviewed simulation runs.

## Outcome: PASS

All 3 clips were rendered and are usable. Every replay matched its record and its setup, and every exit status was 0.

| Clip | Replayed | Replay / setup | Video | Size | Under 20 MB |
|---|---|---|---|---|---|
| hero | T016-15 clean job 0 (seed base 20261214) + T016-50 clean job 0 (seed base 20261215) | matched / matched (both) | 69.267 s, 2078 frames, 1920×1080, 30 fps | 10,778,277 B (10.78 MB) | yes |
| cryo2_blocked | T039e `faults_cryo2`, blocked case 0 (seed base 39900000), on commit a45fdf1 | matched / matched | 22.200 s, 666 frames, 1920×1080, 30 fps | 3,601,506 B (3.60 MB) | yes |
| bottle250_moved | T039c `faults_bottle250`, moved case 0 (seed base 39600000), on commit b980e54 | matched / matched | 31.534 s, 946 frames, 1920×1080, 30 fps | 5,075,948 B (5.08 MB) | yes |

- I read the video lengths with AVFoundation (ffprobe is not installed) and they agree with the manifests (69.3 / 22.2 / 31.5 s).
- Development reference: hero 69.3 s, 10.8 MB; cryo2_blocked 22.2 s, 3.6 MB; bottle250_moved 5.1 MB. All three match.

## Files and SHA-256

I recomputed every hash below. Each one is equal to the value in its `render_manifest.json` and in its sidecar `.json`.

| File (under this run directory) | Bytes | SHA-256 | Committed |
|---|---|---|---|
| `hero/hero.mp4` | 10,778,277 | `ea1cd1b1497e7003cf2788b3770bad1f464cdba180000a5af22743e8e4ace50a` | no (large media) |
| `hero/hero_poster.jpg` | 267,076 | `42943382c9080a4dc8b78225ef7dbd0abe1f6cc93ffbeb0578d0bb18df06a599` | yes |
| `hero/hero_start.jpg` | 243,468 | `ea48bdd43f0f0408fc9b3164ed3db9cb6e622ff25b21f3954fa53b86a965af4f` | yes |
| `cryo2/cryo2_blocked.mp4` | 3,601,506 | `410a540460caf8b64ecd394ef26af4b8cfed6ec6a94684c59bd8548ce776e10c` | no (large media) |
| `cryo2/cryo2_blocked_poster.png` | 948,080 | `3c642308f6d5012161333afa3c6f19a62a9da56f648d70eaeea75919ad11f50e` | yes |
| `bottle250/bottle250_moved.mp4` | 5,075,948 | `c48dddf24b08b874ca559ef72a3e8ead54f4c71897f477c0183dd5cbd78c3f27` | no (large media) |
| `bottle250/bottle250_moved_poster.png` | 940,895 | `70d92c196ae8ae9375e23bd12f7b15969cca784e262d578b99fac4dbe49ad63d` | yes |

Intermediate files, kept on disk and not committed:
- `hero/_bl_hero_hero/`: 1988 Blender frames (.jpg), 4 logs and 4 timing files, 572 MB in all.
- `hero/_poses_hero_hero.npz`: 1.9 MB, SHA-256 `e32b46fd99c822fb86838a90e0952d879e910df3ad16b6a0f517147a7d463215`.
- `hero/_scene/` (`meshes.npz` SHA-256 `d29398cad868f5f9a75a503231feade11291ab13cdace59cc330bb7e12da3b10`, plus `scene.json`).
- `hero/cell.xml`, `cryo2/_cell/cell.xml` and `bottle250/_cell/cell.xml`.

## Checks per clip

### hero (tube top video)
- **Replay:** T016-15 clean job 0 and T016-50 clean job 0. Each matched on all 8 compared fields (`kind, index, conditions, picks, corrections_applied, rack_offsets, memory_chain_ok, transfers`), with setup matched. Each job has 10 transfers, all completed.
- **View check:** `states_with_a_rack_cut` is 0 of 663 states. The robot's closest approach to the image edge is 135.9 px and the racks' closest is 137.3 px.
- **Fields the tube render tool does not write:** `tools/t014_render_compare.py` writes no `replay_check.json`, no `on_screen`/`banned_on_screen` and no `upright_check`; the replay results are in `render_manifest.json` (`sides[].replay_check`). I checked the hero's on-screen text by hand instead:
  - **Strings:** "15 mL job · 10 tubes · 2× speed", "50 mL job · 10 tubes · 2× speed", "10 tubes to place", "Tube N of 10 placed · X mm from the slot centre" and "Simulation".
  - **Banned words:** none of the checks, With/Without or Blender appears in the 20 captions or on the posters and stills I looked at.
- **End lines equal the record:**
  - **Placement captions:** all 20 match the recorded `seat_xy_err_mm` of `cases.jsonl` clean job 0. 15 mL: 0.47, 0.34, 0.21, 0.06, 0.17, 0.15, 0.32, 0.13, 0.12, 0.39 mm. 50 mL: 0.21, 0.17, 0.17, 0.13, 0.19, 0.15, 0.26, 0.20, 0.21, 0.12 mm.
  - **Last caption:** "Tube 10 of 10 placed · 0.12 mm from the slot centre".
- **Images:**
  - **Poster:** the 15 mL job title and "Tube 1 of 10 placed · 0.47 mm from the slot centre". The cell and all four tube racks are in view, and the robot is above the destination rack.
  - **Still at 13.9 s:** the 15 mL job, "Tube 4 of 10 placed · 0.06 mm". The gripper is placing into the 15 mL destination rack, and the tubes are upright.
  - **Still at 34.6 s:** the 50 mL job has started ("10 tubes to place"), and a 50 mL tube is carried in the gripper. The scene starts fresh for the second job, so the 15 mL destination rack is empty again.
  - **Still at 67.2 s:** "Tube 10 of 10 placed · 0.12 mm". The 50 mL destination rack holds the 10 tubes, all upright, and the robot is back at rest.

### cryo2_blocked (2 mL cryovial, destination not empty)
- **Replay:** `replay_check.json` gives blocked case 0, "the run's first blocked case of class returned_reported, returned at the first try". It matched on 47 fields, with `fields_not_in_record` empty, and setup matched.
  - **Recorded outcome:** "operator notified: destination c2_dst [4, 0] occupied, tube returned to its source slot, not transferred".
  - **Follow-up:** `tube_c2_src_0_2` was "placed with correction", seated, 0.35 mm.
- **On-screen text:**
  - **Strings:** "1× speed", "2 mL cryovial", "Destination Not Empty", "Failure · destination slot not empty", "Response · cryovial returned to its own slot", "Made Safe · cryovial returned, operator notified", "Made Safe · cryovial returned, operator notified · next cryovial placed" and "Simulation".
  - **Banned words:** `banned_on_screen` is `[]`.
- **Upright and view checks:**
  - **Upright:** `upright_check` is ok; the worst tilt is 0.558° (limit 10°).
  - **View:** `states_with_a_rack_cut` is 0 of 163 states. The robot's closest approach to the image edge is 113.8 px and the racks' closest is 114.8 px.
- **Outcome line:** the record says returned_reported, operator notified. On screen it reads "Made Safe · cryovial returned, operator notified" (from 18.399 s, at the memory event `operator_notified`), with " · next cryovial placed" at the end. This is as required.
- **Images:**
  - **Poster:** the title and "Failure · destination slot not empty". A red ring marks the occupied slot in the cryovial destination rack, and the close-up inset in the top right shows the source rack.
  - **Still at 4.4 s:** "Response · cryovial returned to its own slot". The gripper is at the cryovial source rack, and the inset shows the put-back.
  - **Still at 11.1 s:** "Made Safe · cryovial returned, operator notified", with a green ring at the source slot and the robot at rest.
  - **Still at 21.5 s:** the end line "Made Safe · cryovial returned, operator notified · next cryovial placed", with one cryovial in the destination rack.
  - **Note:** the title shows "· 1× speed" only part of the time (seen at 11.1 s, absent at 0, 4.4 and 21.5 s). This is a cosmetic point only.

### bottle250_moved (250 mL media bottle, destination plate moved during the job)
- **Replay:** `replay_check.json` gives moved case 0, "the run's first moved case of class completed, every item placed and seated". It matched on 23 fields, with `fields_not_in_record` empty, and setup matched.
  - **Recorded result:** 6 placed and 6 seated. The plate `b250_dst` was moved after 4 transfers and turned 4.666°.
  - **Recorded seat errors:** 0.73, 0.72, 0.84, 0.86, 0.70 and 0.30 mm; one transfer was "placed after re-seat".
- **On-screen text:**
  - **Strings:** "1× speed", "4× speed", "250 mL media bottle", "Plate Moved During the Job", "Running", "Failure · destination plate moved and turned", "Response · camera search: plate found again", "Recovered · job continues", "Recovered · job finished, all 6 placed" and "Simulation".
  - **Banned words:** `banned_on_screen` is `[]`.
- **Upright and view checks:**
  - **Upright:** `upright_check` is ok; the worst tilt is 0.125° (limit 10°).
  - **View:** `states_with_a_rack_cut` is 0 of 267 states. The robot's closest approach to the image edge is 137.8 px and the racks' closest is 115.2 px.
- **Speed:** 4× from 0 to 51.3 s, 1× from 51.3 to 61.7 s (the fault and the response), then 4× to 75.0 s.
- **Outcome line:** the record says class completed, word recovered, 6/6 placed. The end line is "Recovered · job finished, all 6 placed". This is as required.
- **Images:**
  - **Poster:** the title, "· 4× speed" and "Running". All bottle plates and the cryovial racks are in view.
  - **Still at 6.3 s:** "Running". A 250 mL bottle is being placed on the destination plate at the left front, which holds 2 bottles.
  - **Still at 15.8 s:** at 1× just before the fault (sim time about 54.3 s; the fault is at 54.297 s). The destination plate at the left front holds 3 bottles, and the robot carries the next bottle.
  - **Still at 30.6 s:** "Recovered · job finished, all 6 placed". The destination plate now stands at its moved position (right front, turned), with 6 bottles upright on it, and the robot is at rest.

## Unexpected
- The tube tool (`t014_render_compare.py`) writes no `replay_check.json`, `banned_on_screen` or `upright_check` for the hero. Its replay results are inside `render_manifest.json`, and I checked the on-screen strings by hand (above). The tube clip was therefore checked for upright only by eye.
- The hero has 1988 Blender frames for 2078 video frames. The manifest gives `frames` 2078 and the tool reported `[ok]` and usable; I take the gap to be repeated frames.
- The cryovial title shows "1× speed" only part of the time (cosmetic).
- 5 idle orphan python workers from a dev check in `/tmp/mas_pi_dev/T035-layout/check1` were present before the start (parent 1, about 0.7 MB RSS each). They are not mine and I left them alone.
- Warning in the hero log: "ARB_clip_control unavailable while mjDEPTH_ZEROFAR requested, depth accuracy will be limited". This came from the MuJoCo view check and also appeared in the earlier runs.

## Committed
`report.md`, `env.txt`, `command.txt`, `log.txt`, `render_hero_log.txt`, `render_cryo2_log.txt`, `render_bottle250_log.txt`, the three `render_manifest.json`, `cryo2/replay_check.json`, `bottle250/replay_check.json`, the sidecars (`hero/hero.json`, `cryo2/cryo2_blocked.json`, `bottle250/bottle250_moved.json`) and the posters (`hero/hero_poster.jpg`, `hero/hero_start.jpg`, `cryo2/cryo2_blocked_poster.png`, `bottle250/bottle250_moved_poster.png`). The `.mp4` files, the frames, `cell.xml` and the npz files are not committed.
