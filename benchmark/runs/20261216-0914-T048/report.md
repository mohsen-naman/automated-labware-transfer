# T048: official layout stills (tube, cryovial and 250 mL bottle jobs on drawn layouts)

- **Task:** `docs/tasks/T048-layout-stills-official.md`.
- **Date:** 16 Dec 2026, 09:15:14 to 09:18:09 CET.
- **Branch:** `coord/T048`, created from `main` 54a2033.
- **Commands:** `command.txt`, run under `nice -n 10`, one still at a time. The bottle still ran on the run's own commit 1ce5e08 (git archive into `/tmp/T048_code_1ce5e08`, with the current `tools/t040_*.py` copied in).
- **Environment:** `env.txt` (Python 3.12.16, mujoco 3.8.1, numpy 2.2.6, Blender 5.3.0, macOS 26.7.3).
- **Evidence type:** rendered media from replayed, reviewed simulation runs.

## Outcome: PASS

All 3 replays matched their record (layout record included) and their setup. Every view check passed, every lean was under 10°, every still wrote a `.png`, a `_1600.jpg` and a `.json`, and every exit status was 0.

| Still | Run | Job | Moment | Replay / setup | View check | Worst lean |
|---|---|---|---|---|---|---|
| tube_layout | T039j `clean_tube50` (seed base 40700000), main | 3 | transfer 5 of 10, mid carry (place_transit), t = 35.85 s, `tube_r50_src_1_3` | matched / matched | 0 holders cut; robot ≥ 258.6 px and holders ≥ 165.0 px from the edge (6 holders) | 0.172° |
| cryo_layout | T039k `clean_random` (seed base 41100000), main | 2 | transfer 5 of 10, mid carry, t = 34.0 s, `tube_c2_src_5_2` | matched / matched | 0 holders cut; robot ≥ 241.1 px and holders ≥ 155.3 px from the edge (6 holders) | 0.037° |
| bottle_layout | T039h `clean_bottle250` (seed base 40300000), commit 1ce5e08 | 0 | transfer 2 of 5, mid carry, t = 28.934 s, `tube_b250_src_1_0` | matched / matched | 0 holders cut; robot ≥ 261.6 px and holders ≥ 115.3 px from the edge (6 holders) | 0.059° |

The holders are where §3a of `docs/T040-item-renders.md` says, and no layout draw was refused:
- **tube:** the 50 mL source is at L near and the destination at FR near.
- **cryovial:** the source is at R near and the destination at BR far.
- **bottle:** the 250 mL source is at L near and the destination at FR near.

## Files (not committed; path is this run directory)

The SHA-256 values below were recomputed and are equal to those in each `.json` and in the log. All files are far under the 20 MB limit of D24.

| File | Size | Bytes | SHA-256 |
|---|---|---|---|
| `tube_layout.png` | 1920 × 1080 | 920,596 | `8668b3abc8637faf29a42e4497ce3ad0dad26001dd1901dca4617bb98761e95e` |
| `tube_layout_1600.jpg` | 1600 × 900 | 140,615 | `28a483cc7ab78e5a1e1a885a0321e835aece15af03b79dff8aedce1a4deb2349` |
| `cryo_layout.png` | 1920 × 1080 | 874,056 | `25895aa218eadbce5a7506759d7999dbd4bc7b1863bf8cbeabc4e1709797755b` |
| `cryo_layout_1600.jpg` | 1600 × 900 | 132,526 | `b9d94fafd4680957c9c9f2ac10ab75aeff0a0341fb82d53673580f7564e53424` |
| `bottle_layout.png` | 1920 × 1080 | 916,130 | `aa057f4ada326294430708490936e5a4e03208b49382dac358bfdc21326fe9ca` |
| `bottle_layout_1600.jpg` | 1600 × 900 | 137,150 | `9a7c8c2a8b076f3076554472596791307f92bce31961e08a83d43898c18ff2dd` |

**Comparison with the development reference (§3a):** none of the 6 hashes is equal. The sizes differ by only a few bytes:
- **PNG:** tube +16 B, bottle +12 B, cryovial the same size, 874,056 B.
- **JPG:** tube +13 B, bottle +1 B, cryovial −15 B.

The moments (t and transfer) are the same as the reference. The task says a difference in the hashes is not a failure if every check passes, and every check passed. I assume the gap comes from small render noise in Blender EEVEE between renders.

## What each image shows (looked at, `_1600.jpg`)

- **tube_layout:** the full cell view with no text in the image.
  - The robot carries a 50 mL tube upright across the table.
  - Five 50 mL tubes stand in the holder on the right, the filled 15 mL source rack is at the front, and the rest of the 50 mL tubes are in the holder at the back left.
  - All six racks are fully in view.
- **cryo_layout:** the full cell view with no text in the image.
  - The gripper holds a cryovial in the middle of the table; the cryovial is small and hard to see below the gripper.
  - The two cryovial racks are at the front centre and the right, with the bottle plates around them.
  - The robot's arm hides part of one bottle plate at the back. That plate is not cut at the image edge, so the view check passes; this is only a visual note.
- **bottle_layout:** the full cell view with no text in the image.
  - The robot carries a 250 mL bottle upright on the left side of the table.
  - Two bottles stand on one plate at the right, and a plate of 100 mL bottles is at the front right.
  - All plates and the cryovial racks are in view.

## Unexpected

- **Run beside the stills:** one development process ran beside them, the Table Map test `tools/t033_scenarios.py … --jobs moved:9` (PID 75825, about 1.7 GB). This was cleared by the Main Reviewer. Recorded results do not depend on load.
- **Memory watch:** `memwatch.sh` logged free memory every 30 s to `memory_log.txt`, and would have paused the run's processes below 20 % free.
  - **First attempt:** the first watch exited at once, because the run had no separate process group. The second, which follows child processes, ran from 09:15:28.
  - **Free memory:** lowest 52 %, never paused.
- **Speed:** the three stills took 3 minutes in all, not 10–20 min each. Blender rendered each image in about 8 s.
- **Evidence label:** each `.json` says "development render, not evidence" in its `evidence` field. That is the tool's fixed text; this run is the official one, from the task file.
- **Log warning:** "ARB_clip_control unavailable…", from the MuJoCo view check, as in earlier runs.

## Committed

`report.md`, `env.txt`, `command.txt`, `log.txt`, `tube_log.txt`, `cryo_log.txt`, `bottle_log.txt`, `tube_layout.json`, `cryo_layout.json`, `bottle_layout.json`, `memory_log.txt` and `memwatch.sh`. The `.png` and `.jpg` images are not committed.
