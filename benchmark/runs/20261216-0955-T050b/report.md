# T050b: official overview still with 12 holders (every item type on one table)

- **Task:** `docs/tasks/T050b-overview-12-holders.md`. The "T050b changes" section replaces the 8-holder expectation.
- **Date:** 16 Dec 2026, 09:55 CET; the render took 34.4 s of wall time.
- **Branch:** `coord/T050b`, created from `main` 0b81eef.
- **Commands:** `command.txt` (`nice -n 10 .venv/bin/python tools/t040_overview.py "$R"`). The exit status was 0.
- **Environment:** `env.txt` (Python 3.12.16, mujoco 3.8.1, numpy 2.2.6, Blender 5.3.0, macOS 26.7.3; free memory at the start 52 %).
- **Evidence type:** a static picture of the cell models. **No job is replayed.** `overview.json` gives `what`: "static overview, no job replayed; holder places chosen for the picture, not a layout from the 16 spots".
- **Earlier run:** the T050 run (`20261216-0934-T050`) is unchanged.

## Outcome: PASS

### Holder places (from `overview.json`)

| Holder | Type | xy (m) | State | Row | Slot reach (m) | Table margin (m) | Hidden by robot |
|---|---|---|---|---|---|---|---|
| rack15_full | rack15 | (0.15, −0.30) | full | inner | 0.231–0.440 | 0.384 | 0.0 |
| rack15_empty | rack15 | (0.15, 0.30) | empty | inner | 0.231–0.440 | 0.384 | 0.0 |
| cryo_a_full | rackSBS24 | (0.35, −0.30) | full | inner | 0.417–0.519 | 0.386 | 0.0 |
| cryo_a_empty | rackSBS24 | (0.35, 0.30) | empty | inner | 0.404–0.506 | 0.386 | 0.0 |
| cryo_b_full | rackSBS24 | (0.55, −0.30) | full | inner | 0.578–0.685 | 0.186 | 0.0 |
| cryo_b_empty | rackSBS24 | (0.55, 0.30) | empty | inner | 0.568–0.675 | 0.186 | 0.0 |
| plate250_full | plateB250 | (−0.25, −0.59) | full | outer | 0.535–0.747 | 0.057 | 0.0 |
| plate250_empty | plateB250 | (−0.25, 0.59) | empty | outer | 0.535–0.747 | 0.057 | 0.0 |
| plate100_full | plateB100 | (0.00, −0.59) | full | outer | 0.512–0.671 | 0.080 | 0.0 |
| plate100_empty | plateB100 | (0.00, 0.59) | empty | outer | 0.512–0.671 | 0.080 | 0.0 |
| rack50_full | rack50 | (0.25, −0.59) | full | outer | 0.552–0.730 | 0.1015 | 0.0 |
| rack50_empty | rack50 | (0.25, 0.59) | empty | outer | 0.552–0.730 | 0.1015 | 0.0 |

The six full holders are on the camera side (y < 0). The six empty ones are their mirror on the far side.

### Checks
- **Smallest footprint gap:** 44 mm (rack15_full to plate100_full), against the 30 mm rule. Pass.
- **On the table:** every holder is on it; the smallest table margin is 57 mm (the 250 mL plates). Pass.
- **Within reach:** every slot is between 0.231 and 0.747 m, inside the reach of 0.22–0.78 m; `slots_outside_reach` is `{}`. Pass.
- **Hidden by the robot:** 0.0 % for all 12 holders, against the 5 % limit. Pass.
- **View, cut at the edge:** 0 holders cut in all three parts (tube, item, item2). The robot is ≥ 177.5 px from the edge; the holders are ≥ 126.7 px (tube), 210.1 px (item) and 138.3 px (item2). Pass.
- **Upright:** worst tilt 0.0° (36 tube items, 24 bottles and cryovials, and 12 more cryovials). Pass.
- **Overall:** `ok: true`; `on_screen` is empty.

### Files (not committed; in this run directory)

| File | Size | Bytes | SHA-256 |
|---|---|---|---|
| `overview.png` | 1920 × 1080 | 1,025,768 | `ca8f782d6730a414eea189774046ae285bcb94512c294a76479b11b5134c8e84` |
| `overview_1600.jpg` | 1600 × 900 | 155,422 | `f7d1b2fa7a7531aeaf4b55a9cd995de83b64a7646c1b0c605181873d986adae5` |

- **Hashes:** recomputed, and equal to the .json and the log.
- **Development reference (§3b):** 1,025,775 B `0570dd2a…7f3e` and 155,419 B `6fc49cc3…ef13`. Neither hash is equal, and the sizes differ by 7 and 3 bytes. The task calls this a small difference, not a failure, because every check passes.
- **Size limit:** both images are far under 20 MB.

### What the picture shows (looked at, `overview_1600.jpg`)
The hero view of the lab cell has no text in the image. The robot is at rest with the gripper open, and every item stands upright.
- **Six full holders in front:** the 250 mL and 100 mL bottle plates, the 50 mL rack, the 15 mL rack and two cryovial racks.
- **Six empty holders behind the robot:** the same six types.
- **Visibility:** all 12 holders are in view and none is covered by the robot. In the camera's perspective the full bottle plates and the 50 mL rack look close together at the front left, but their footprints are at least 44 mm apart.

## Unexpected
- **Task text:** its "Expected" paragraph still says 8 holders on the §3b spots (text from T050). I checked against the "T050b changes" section instead: 12 holders placed for the picture.
- **Evidence label:** `overview.json` says "development render" in its `evidence` field. That is the tool's fixed text; this is the official run.
- **Programs running beside it:** two development processes from other agents ran beside the render, the T033 `t033_scenarios.py` (about 1.4 GB) and the T035 `t035_layout_check.py`. A static picture does not depend on load.

## Committed
`report.md`, `env.txt`, `command.txt`, `overview_log.txt` and `overview.json`. The images are not committed.
