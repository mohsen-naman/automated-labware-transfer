# T010 · Render the article videos: report

- **Task:** T010 (`docs/tasks/T010-render-videos.md`)
- **Date:** 2026-12-07, run started 17:16 local time
- **Git commit:** `95f05f6` (main, "Note that T010 runs before T008"), on branch `coord/T010`
- **Evidence type:** rendered media from a simulation run. These are plain MuJoCo offscreen renders from the fixed `overview` camera, not Blender photorealistic renders. Blender was used only to encode H.264.
- **Environment:** `uv pip install -r requirements.txt` reported "Checked 19 packages" and installed nothing. Blender `Blender 5.3.0` was as expected (`env_sync.txt`). The renderer is "MuJoCo 3.8.1 offscreen; encoded H.264 by Blender", at 1280×720 and 30 fps.
- **Outcome: PASS.** 4/4 clips rendered, every outcome matches T007, and every clip is at most 12 MB (the largest is 7.96 MB).

Log: four `[ok]` lines, then `4/4 clips rendered`, then the expected MuJoCo warning `WARNING: ARB_clip_control unavailable while mjDEPTH_ZEROFAR requested, depth accuracy will be limited`. The whole script took 5 min 6 s of wall-clock time.

## Clips (from `render_manifest.json`)

| clip | case | outcome | frames | video_s | sim_s | speed | wall_s |
|---|---|---|---|---|---|---|---|
| hero | clean job | 36 of 36 transfers placed and seated | 1702 | 56.7 | 453.62 | 8× | 241.6 |
| spare_slot | blocked_15 | placed in spare slot (actions: spare_slot; as_expected true) | 451 | 15.0 | 30.03 | 2× | 24.8 |
| slip_regrasp | slip_lift_50 | placed after put_back and regrasp (actions: put_back, regrasp; as_expected true) | 427 | 14.2 | 28.43 | 2× | 23.0 |
| shifted_rack | shifted_dst_15 | placed with correction (actions: none; as_expected true) | 267 | 8.9 | 17.74 | 2× | 13.7 |

## Videos (not committed; they stay in the run directory for the Article Builder)

The SHA-256 of each file on disk was recomputed after the run and matches the manifest.

| path | bytes | SHA-256 |
|---|---|---|
| benchmark/runs/20261207-1716-T010/hero.mp4 | 7964915 (7.96 MB) | 28016e8644d1a65615e50d9a23b197adb98e1c7f8be707e484b7002c926a2004 |
| benchmark/runs/20261207-1716-T010/spare_slot.mp4 | 1698542 (1.70 MB) | 932ff043beae667f20a19637640ba85ae4038f00d0befba43f8d9310e1f67bbc |
| benchmark/runs/20261207-1716-T010/slip_regrasp.mp4 | 1622670 (1.62 MB) | d506cc471fc414c2e21450e71da70b6b49d106eb6079f1a611494aa1dc6e1965 |
| benchmark/runs/20261207-1716-T010/shifted_rack.mp4 | 1026642 (1.03 MB) | 47ebd4d9330e2775aaa64209664f8367801cfdc8d7a6348899121d3145e36462 |

The four clips total 12.31 MB.

## Posters (committed)

| poster | bytes | SHA-256 | what it shows |
|---|---|---|---|
| hero_poster.jpg | 101789 | 6caacb6706f017512203c668710e7835192179c44da2d06f81ebf757698db414 | Mid-job. The gripper is down in the front-centre 15 mL rack, which has a few tubes left. The 15 mL rack on the right is mostly filled with orange caps, and the 50 mL rack on the left is still full. |
| spare_slot_poster.jpg | 103091 | 9740ecbdb1630a0980962de965de7150baa1cf1f1feebc6f9740a3d100aeb798 | The open gripper is above the back-right rack. Two single 15 mL tubes stand in two of the right-hand racks, which would be the blocker and the tube placed in the spare rack. The source racks are full. |
| slip_regrasp_poster.jpg | 104679 | a2be66d2a8d33f4316c7fe9488e6c8015b2db97225b1164a8266c9ba359f6881 | The gripper is down at the 50 mL source rack on the left, at the put-back or regrasp step. The other racks are empty, apart from the full 15 mL source rack. |
| shifted_rack_poster.jpg | 104017 | 28ce4b81ff2a64657b10d798ac422c5464ddad4a0dd9f60cfa3b3c5cf1db6544 | The gripper holds one 15 mL tube just above the full front-centre 15 mL rack. The image does not show the shifted rack's offset visibly. |

## Notes

1. **The shifted_rack clip lasts 8.9 s,** slightly under the "about 10–25 s" in the task's Expected section. This is not a pass criterion: its outcome and size meet the criteria. The case's simulated time is 17.74 s at 2×.
2. **The hero clip's sim time is 453.62 s,** against 449.51 s of transfer time in T004. The difference probably comes from the start or park and the settle time included in the clip. This has not been checked.
3. **From the posters alone I can't say for certain which rack is a source, destination or spare,** because the overview camera angle differs from the T004 end renders. The rack assignments in the descriptions above are inferred from the tube counts and cap colours.
4. **The four clips total 12.31 MB.** D24 limits each clip to 12 MB and the whole article page to 25 MB.

## Files committed

`command.txt`, `env_sync.txt`, `log.txt`, `render_manifest.json`, `cell.xml` (55532 B, SHA-256 70507749a8b8b47f15466dd457dd6e9b03056c6a83c81d3a7cb4d03bdd820456, the same as T006 and T007), the four `*_poster.jpg` and `report.md`. The `.mp4` files are excluded by `.gitignore` (`*.mp4`).
