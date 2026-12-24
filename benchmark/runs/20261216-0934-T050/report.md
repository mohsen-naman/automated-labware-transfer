# T050: official overview still (every item type on one table)

- **Task:** `docs/tasks/T050-overview-still-official.md`.
- **Date:** 16 Dec 2026, 09:34 CET; the render took 21.3 s of wall time.
- **Branch:** `coord/T050`, created from `main` cef9557.
- **Commands:** `command.txt` (`nice -n 10 .venv/bin/python tools/t040_overview.py "$R"`).
- **Environment:** `env.txt` (Python 3.12.16, mujoco 3.8.1, numpy 2.2.6, Blender 5.3.0, macOS 26.7.3; free memory at the start 49 %). The exit status was 0.
- **Evidence type:** a static picture of the cell models. **No job is replayed**: `overview.json` gives `what: "static overview, no job replayed"`.

## Outcome: PASS

### Holder places (from `overview.json`; all 8 are equal to §3b of `docs/T040-item-renders.md`)

| Holder | Type | Spot | xy (m) | State |
|---|---|---|---|---|
| b250_src | plateB250 | F far | (0.0, 0.58) | full |
| b250_dst | plateB250 | FR far | (0.4101, 0.4101) | empty |
| c2_src | rackSBS24 | R near | (0.5, 0.0) | full |
| c2_dst | rackSBS24 | BR near | (0.3536, −0.3536) | empty |
| r50_src | rack50 | B near | (0.0, −0.5) | full |
| r50_dst | rack50 | BL near | (−0.3536, −0.3536) | empty |
| b100_src | plateB100 | L far | (−0.58, 0.0) | full |
| r15_src | rack15 | FL near | (−0.3536, 0.3536) | full |

Holders built off the table and not drawn: `r15_dst`, `r15_aux` and `r50_aux` (tube cell) and `b100_dst` (item cell).

### Checks
- **Footprint gap:** the smallest is 121.5 mm (b100_src to r15_src), against the 30 mm rule. Pass.
- **View, tube cell:** 0 holders cut. Robot ≥ 177.5 px and racks ≥ 244.9 px from the edge (r15_src, r50_src, r50_dst). Pass.
- **View, item cell:** 0 holders cut. Robot ≥ 177.5 px and holders ≥ 194.1 px from the edge (c2_src, c2_dst, b100_src, b250_src, b250_dst). Pass.
- **Upright:** the worst tilt is 0.0° in both cells (36 tube items and 24 bottles and cryovials shown). Pass.
- **Overall:** `ok: true`; `on_screen` is empty (no text in the image).

### Files (not committed; in this run directory)

| File | Size | Bytes | SHA-256 |
|---|---|---|---|
| `overview.png` | 1920 × 1080 | 934,435 | `57a78f2ce0c98af1186d76925218b5c80bb661ce99703ee7318b979ae7fedbcb` |
| `overview_1600.jpg` | 1600 × 900 | 141,491 | `17ca18c0613c515656fe105361f6fa828b6ae4d746375caf59fe60b78f8322b0` |

- **Hashes:** recomputed, and equal to the .json and the log.
- **Development reference (§3b):** 934,441 B `8ee29e14…01f1` and 141,498 B `c0be0c6a…01b1`. Neither hash is equal, and the sizes differ by 6 and 7 bytes. The task calls this a small difference, not a failure, because every check passes.
- **Size limit:** both images are far under 20 MB.

### What the picture shows (looked at, `overview_1600.jpg`)
The hero view of the lab cell shows all 8 holders on one table, with the robot at rest and the gripper open, and no text in the image.
- **Full sources:** the 100 mL bottle plate, the 15 mL rack (orange caps), the 250 mL bottle plate, the 50 mL rack (blue caps) and the cryovial rack.
- **Empty destinations:** the 250 mL plate, the cryovial rack and the 50 mL rack.
- **Items:** all stand upright.
- **Note:** the robot's base hides the front part of the 15 mL rack. The view check counts only cuts at the image edge, and it passes.

## Unexpected
- **Evidence label:** `overview.json` says "development render" in its `evidence` field. That is the tool's fixed text; this run is the official one, from the task file.
- **Programs running beside it:** two development processes from other agents ran beside the render. One was the T033 test `tools/t033_scenarios.py … --jobs moved:12` (about 1.7 GB); the other was the T035 `t035_layout_check.py`. A static picture does not depend on load.

## Committed
`report.md`, `env.txt`, `command.txt`, `overview_log.txt` and `overview.json`. The images are not committed.
