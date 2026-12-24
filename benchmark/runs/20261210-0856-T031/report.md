# T031 · Missing Tube clip re-rendered without the removed tube

- **Task:** T031 (`docs/tasks/T031-missing-clip-rerender.md`)
- **Date:** 10 December 2026, 08:56 to 09:10
- **Commit:** def1dedc9f6811489f0c0c5f1ed02a8b9a69ab52 (main, which contains the f0bba91 merge of dev/T031), branch coord/T031
- **Evidence type:** rendered media from a simulation run (the recorded V2 run `benchmark/runs/20261209-1930-T023-V2`)
- **Environment:** MuJoCo 3.8.1, numpy 2.2.6, Blender 5.3.0 EEVEE, macOS 26.6.2 (25G83) (`env.txt`)
- **Outcome:** **pass.**
  - The replay matched its record, 1 of 1.
  - The clip rendered and is usable, at 1.79 MB.
  - Every SHA-256 matches the manifest.
  - None of the banned words appears on screen.
  - No tube stands on the table at any point.

## Clip (from `render_manifest.json`)

| Clip | Case | Outcome | Frames | video_s | MB | SHA-256 |
|---|---|---|---|---|---|---|
| v2_missing | V2 missing 1 (50 mL) | completed, "skipped: source empty", actions [skip] | 329 | 11.0 | 1.79 (1,794,933 B) | 461c1fed6b885b43f46bb9b7cf5ac949362e0a60e575fb5d91f8369732f0214f |

- **Poster:** `v2_missing_poster.jpg`, SHA-256 504c23b4449a5a45880eb4a1086ff30bab67b3683a805b66f856015714f1d08e.
- **Stills:**
  - `v2_missing_still_fault.jpg`: frame 73, SHA-256 d7ad1385…d544;
  - `v2_missing_still_key.jpg`: frame 85, SHA-256 6a10a185…654f;
  - `v2_missing_still_end.jpg`: frame 328, SHA-256 da9b9c55…7cd0.
- **SHA-256:** recomputed for the mp4, the poster and the three stills; all five match the manifest.
- **Outcome against the record:** the manifest outcome is "completed", "skipped: source empty" and actions [skip]. The V2 record `cases.jsonl` (missing, index 1) gives the same.
- **Replay check:** "1/1 replays matched their records", with setup matched and 0 diffs.
- **The fix in the code:** `removed_tube(case_row)` is passed to Blender as `--hide` for missing cases (`tools/t014_render_compare.py:1754`, `:2122`).

## On-screen text (`replay_check.json`)

- **The 14 distinct strings:**
  - speed labels: "0.5× slow motion", "2× speed", "4× speed";
  - title parts: "50 mL", "Missing Tube";
  - state lines: "FAILURE · tube missing from its slot", "RESPONSE · empty slot skipped", "RECOVERED · empty slot skipped", "RECOVERED · empty slot skipped · next tube placed";
  - stage labels: "look", "grasp", "carry", "place";
  - "Simulation".
- **The 2 captions:** "A tube is missing from its source slot" and "The camera sees the empty slot, so the robot skips it and takes the next tube".
- **Banned words:** I searched all of them for "\x4dAS", "With", "Without", "supervisor", "checks off", "full system" and "Blender", and found none. The tool's own check also reports none.
- **State order:** FAILURE at frame 0, RESPONSE at frame 73 (3.025 s), RECOVERED at frame 213 (8.667 s).

## Stills and frames looked at

- **Poster:** "RESPONSE · empty slot skipped" in 0.5× slow motion, with a red ring on the empty slot and a green ring on the next tube. The far right corner of the table is empty. In T027's poster (`benchmark/runs/20261210-0110-T027/v2_missing_poster.jpg`) a pink tube stands there.
- **Fault still (frame 73):** RESPONSE in slow motion, the red ring on the empty source slot, the gripper over the rack. No tube on the table.
- **Key still (frame 85):** the same view, with the green ring on the next tube and the red ring on the empty slot.
- **End still (frame 328):** "RECOVERED · empty slot skipped · next tube placed" at 4× speed. The pink tube stands in the destination rack at the back right, and the robot is back at rest. No tube on the table.
- **Video frames at 0.1, 2.0, 4.5, 6.5, 8.5 and 10.9 s:**
  - 0.1 s and 2.0 s: FAILURE, with the red ring on the empty slot and the table corner empty;
  - 4.5 s: carry, with the tube in the gripper;
  - 6.5 s: place, with the tube lowered into the destination rack;
  - 8.5 s and 10.9 s: RECOVERED.
  - No frame shows a tube standing on the table.
- **In every image:**
  - "Simulation" is bottom right;
  - the whole cell (robot, table and all six racks) is in frame;
  - the rings are visible while the state shows FAILURE and RESPONSE;
  - nothing reads "the checks".

## Wall time

- **Replay check:** 08:56:52 to 08:57:01 (9 s).
- **Render:** 08:57:03 to 09:09:40 (12.6 min). The tool reports a wall time of 753.5 s, and EEVEE took about 13.7 s per frame on 4 workers. T027's missing clip took 890 s.

## Problems and notes

- **No crash** and no replay mismatch. The logs end with the usual MuJoCo "ARB_clip_control unavailable" warning.
- **Not committed (over 1 MB or media):**
  - `v2_missing.mp4`: 1,794,933 B, SHA-256 461c1fed…214f;
  - `_scene/meshes.npz`: 1,943,052 B, SHA-256 d29398ca…3b10;
  - `_bl_v2_missing_closeup/`: the frame sequence, 61 MB;
  - `_poses_v2_missing_closeup.npz`: 204,660 B;
  - `cell.xml`: 55,531 B.
- **Over 1 MB and not `.mp4`:** only `_scene/meshes.npz`.
