# T053: the cinematic film, official render

- Task: T053 (`docs/tasks/T053-film-official.md`), Coordinator B, `.worktrees/coord-b`, branch `coord/T053`
- Date: 22 Dec 2026, 06:18:25 to 08:43:50 (CET)
- Code: 940de93 (bottle replays on 17d5a56, cryovial replay on 14401e4, as docs/T053-film.md 10.1)
- Evidence type: rendered media (motion replayed from reviewed runs), not a simulation study
- **Outcome: pass**

## Result

The cut summary: 1342 frames, 44.73 s, 12.73 MB, 1920x1080, 30 fps, 32 samples (`cut.log`).

| Check | Result |
|---|---|
| replays_matched | true (record and setup, all 5 sources) |
| upright_ok | true (worst tilt 0.57 deg, limit 10) |
| under_limit_mb | true (12.73 MB, limit 20) |
| slow_motion_only_in_close_ups | true |
| no_speed_up | true |
| transfers_continuous | 14 of 14 ok |
| angle_changes | 21 of 21 ok (smallest measured change 50.5 deg) |
| only_agent_labels | true ("15 mL tube", "50 mL tube"); banned words on screen: none |
| file title | none |

AI shot: 36 of 36 items labelled.

Coordinator's extra checks: all 1342 source frames decode completely at 1920x1080. The six stills and the frames on each side of the three memory stops (66/67, 77/78, 88/89 of `e_final`) were looked at in reduced size: no visible break. The video itself was not watched through, and sharpness was not judged at full size.

## Time and memory

- Prepare 3 min 33 s; render 2 h 20 min 17 s, of which Blender 8206 s (2 h 16 min 46 s) for 1282 frames, about 6.4 s per frame; cut 1 min 35 s.
- Memory stops: 3, all in the last shot `e_final`, at 6 %, 14 % and 12 % free (limit 15 %), at frames 67, 78 and 89. One logged wait at 21 % before a restart. The render resumed on its own each time. Lowest free memory in the other shots: 29 %.
- The cause of the memory drop was not recorded. At the start, another session's `ursim_m43_test.py` and a virtual machine were running (not started by this run).

## To note

1. The manifest's `evidence` field says "development render (D36): a check, never evidence". This text is fixed in `tools/t053_film.py` line 1066; this run is the official render. Not changed here.
2. The manifest lists `banned_bytes_found: the checks 2`. Both are in the compressed picture data (`mdat`, bytes 7558161 and 9729799), between random bytes, not in the metadata (`moov`): chance matches, not text.
3. Added around the commands of 10.1, as written in `command.txt`: absolute run directory (two steps change folder), stop at the first failure, times, `caffeinate -i`, and `python -u` for the render log.

## Media (not committed)

Folder: `.worktrees/coord-b/benchmark/runs/20261222-0618-T053/film/`

| File | Bytes | SHA-256 |
|---|---|---|
| cell_film.mp4 (44.733 s) | 12728403 | 10d51813661e1b7375fdc8c1d54ad26c76851e1ff3a99f152456340c5d7e419a |
| stills/cell_film_b100_liquid.png | 588741 | f885e319a24e0300515ce5a81f7f416e2db671ba0ae3a643cabc7ee28b864429 |
| stills/cell_film_b250_carry1.png | 615652 | 9d527597b724a39d9e6088315864bb518076ff236ff5d81e7534dd6dadddb3c0 |
| stills/cell_film_c1_place.png | 776202 | a890d2352b0dd5372af09c35fe833bb854ea29b74de038ab8ce0ed7e75f65d21 |
| stills/cell_film_e_final.png | 894961 | 85d054b885eba97e98af15fcaa0220dc0806abb0ed6faa15e803a9822e3c0f30 |
| stills/cell_film_f_open.png | 547169 | 385e4cfeade1d89a3c69ea0d964fb121264306bf64564564e5d6a9f1d0f79dcd |
| stills/cell_film_t15_grip.png | 707885 | 231d9a80ecc97822230b9390cad263fb96465a64593cf26dfd332140966d0c52 |

Also kept there, not committed: the source frames, scenes and poses (`film/shots/`), and the code archives `code_14401e4/` and `code_17d5a56/`.
Committed: command, environment, logs, the film manifest, and each shot's `prep.json` and `render.json`.
