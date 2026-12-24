# T050c: official overview still, one row per side (layout v3)

- **Task:** `docs/tasks/T050c-overview-one-row.md`.
- **Date:** 16 Dec 2026, 10:05 to 10:06 CET.
- **Branch:** `coord/T050c`, created from `main` c56b031.
- **Commands:** `command.txt` (`nice -n 10 .venv/bin/python tools/t040_overview.py "$R"`). The exit status was 0.
- **Environment:** `env.txt` (Python 3.12.16, mujoco 3.8.1, numpy 2.2.6, Blender 5.3.0, macOS 26.7.3; free memory at the start 42 %).
- **Evidence type:** a static picture of the cell models. **No job is replayed.** `overview.json` gives `what`: "static overview, no job replayed; holder places chosen for the picture".
- **Earlier runs:** T050 and T050b are unchanged.

## Outcome: PASS

### Holder places (from `overview.json`; equal to §3b v3)

The full row is at y = −0.52 m and the empty row at y = +0.52 m, mirrored. The x centres are those of §3b: −0.498, −0.324, −0.131, 0.073, 0.299 and 0.498 m.

| Left to right | Type | x (m) | Full (y −0.52) slot reach (m) | Empty (y +0.52) slot reach (m) | Table margin (m) | Hidden |
|---|---|---|---|---|---|---|
| cryo_a | rackSBS24 | −0.4979 | 0.679–0.776 | 0.664–0.762 | 0.2372 | 0 % / 0 % |
| rack15 | rack15 | −0.324 | 0.508–0.718 | 0.508–0.718 | 0.164 | 0 % / 0 % |
| rack50 | rack50 | −0.1305 | 0.452–0.622 | 0.452–0.622 | 0.1715 | 0 % / 0 % |
| plate100 | plateB100 | 0.073 | 0.441–0.611 | 0.441–0.611 | 0.150 | 0 % / 0 % |
| plate250 | plateB250 | 0.2985 | 0.494–0.706 | 0.494–0.706 | 0.127 | 0 % / 0 % |
| cryo_b | rackSBS24 | 0.4979 | 0.679–0.776 | 0.664–0.762 | 0.2372 | 0 % / 0 % |

### Checks
- **Smallest gap:** 0.03 m (cryo_a_full to rack15_full), against the 30 mm rule. Pass. The row gaps are exactly 30 mm by design (§3b); the .json gives 0.03.
- **On the table:** every holder is on it; the smallest table margin is 127 mm (the 250 mL plates). Pass.
- **Within reach:** every slot is between 0.441 and 0.776 m, inside the reach of 0.22–0.78 m; `slots_outside_reach` is `{}`. Pass.
- **Hidden by the robot:** 0.0 % for all 12 holders. Pass.
- **View, cut at the edge:** 0 holders cut in all three parts. The closest holder is 81.3 px from the edge (item2, the second cryovial pair), and the robot 177.5 px. Pass.
- **Upright:** worst tilt 0.0° (36 tube items, 24 bottles and cryovials, and 12 cryovials). Pass.
- **Overall:** `ok: true`; `on_screen` is empty (no text).

### Files (not committed; in this run directory)

| File | Size | Bytes | SHA-256 |
|---|---|---|---|
| `overview.png` | 1920 × 1080 | 988,132 | `2ed4fd80825aea9cf9d1bada76dcc00baabd408728003344a4c3ab90ee60f395` |
| `overview_1600.jpg` | 1600 × 900 | 148,670 | `70e1cbf01a9d7d05b59947a77ee3e16ede14d5d337cfb45948d8de9fb1fa81c6` |

- **Hashes:** recomputed, and equal to the .json and the log.
- **Development reference (§3b):** 988,134 B `47001c92…c797` and 148,670 B `94c2eaee…80bc`. Neither hash is equal; the PNG differs by 2 bytes and the JPG is the same size. The task calls this a small difference, not a failure.
- **Size limit:** both images are far under 20 MB.

### What the picture shows (looked at, `overview_1600.jpg`)
The hero view has no text in the image. The robot is at rest with the gripper open.
- **Front row (full):** the cryovial rack, the 15 mL rack, the 50 mL rack, the 100 mL plate, the 250 mL plate and the cryovial rack, in that order. It runs diagonally across the left half of the image.
- **Back row (empty):** the same order, mirrored, to the right of the robot; it is fully visible.
- **Items:** every item stands upright.
- **Visual note:** from this camera the front row's first cryovial rack (cryo_a_full, at the far end of the row) stands behind the 15 mL tubes. Only its edge and a few vials show. This is cover by other items, not by the robot, so `hidden_shares` (robot only) does not count it.

## Unexpected
- **Evidence label:** `overview.json` says "development render" in its `evidence` field. That is the tool's fixed text; this is the official run.
- **Programs running beside it:** two development processes from other agents ran beside the render, the T033 `t033_scenarios.py` (about 1.4 GB) and the T035 `t035_layout_check.py`. A static picture does not depend on load.

## Committed
`report.md`, `env.txt`, `command.txt`, `overview_log.txt` and `overview.json`. The images are not committed.
