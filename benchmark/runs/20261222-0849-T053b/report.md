# T053b: web encode of the film, same resolution

- Task: T053b (`docs/tasks/T053b-film-web.md`), Coordinator B, `.worktrees/coord-b`, branch `coord/T053b`
- Date: 22 Dec 2026, 08:49:22 to 08:50:18 (CET)
- Code: 404b172
- Evidence type: rendered media (the frames of `benchmark/runs/20261222-0618-T053`, encoded again; no render)
- **Outcome: pass**

## Result

1342 frames, 44.73 s, 30 fps, 1800 kb/s, **1920x1080** (manifest, and read from the mp4's own video header), 9.60 MB (T053: 12.73 MB).

| Check | Result |
|---|---|
| replays_matched | true |
| upright_ok | true (worst tilt 0.57 deg) |
| under_limit_mb | true |
| slow_motion_only_in_close_ups | true |
| no_speed_up | true |
| transfers_continuous | 14 of 14 ok |
| angle_changes | 21 of 21 ok |
| only_agent_labels | true; banned words on screen: none |
| file metadata | banned words: none; no title |
| T053 unchanged | true: SHA-256 of all 1507 files in its `film/` folder equal before and after, mp4 `10d51813...` included |

## To note

1. The stills are saved before encoding, so they are byte-identical to T053's and do not show the lower bitrate. The web video itself was not watched; its picture quality at 1800 kb/s still needs a look.
2. The mp4's index (`moov`) is at the end of the file, as the encoder writes it. Browsers normally cope by requesting that part first, if the server supports range requests.
3. The manifest's `evidence` field still has the fixed text "development render", as in T053.
4. Added to the task's commands (`command.txt`): hashes of the T053 folder before and after, times, stop at the first failure.

## Media (not committed)

Folder: `.worktrees/coord-b/benchmark/runs/20261222-0849-T053b/film/` (`shots` there is a link to T053's frames)

| File | Bytes | SHA-256 |
|---|---|---|
| cell_film_web.mp4 (44.733 s) | 9601210 | 0429dd07c472edfbdd924e3e37d89e8ea092cb6ab3781fca03119f21f8677cce |
| stills/cell_film_web_b100_liquid.png | 588741 | f885e319a24e0300515ce5a81f7f416e2db671ba0ae3a643cabc7ee28b864429 |
| stills/cell_film_web_b250_carry1.png | 615652 | 9d527597b724a39d9e6088315864bb518076ff236ff5d81e7534dd6dadddb3c0 |
| stills/cell_film_web_c1_place.png | 776202 | a890d2352b0dd5372af09c35fe833bb854ea29b74de038ab8ce0ed7e75f65d21 |
| stills/cell_film_web_e_final.png | 894961 | 85d054b885eba97e98af15fcaa0220dc0806abb0ed6faa15e803a9822e3c0f30 |
| stills/cell_film_web_f_open.png | 547169 | 385e4cfeade1d89a3c69ea0d964fb121264306bf64564564e5d6a9f1d0f79dcd |
| stills/cell_film_web_t15_grip.png | 707885 | 231d9a80ecc97822230b9390cad263fb96465a64593cf26dfd332140966d0c52 |
