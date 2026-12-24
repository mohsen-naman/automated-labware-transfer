# T035 replay recording: official recording for the article

- **Task:** `docs/tasks/T035-replay-recording.md`
- **Date:** 10 December 2026, 18:52 to 19:06 CET
- **Commit:** a289c93 on main. The task named 9609cb2; between the two, only `docs/tasks/A105-replay-swap-and-safety-line.md` changed (one line), so the code is identical. Branch `coord/T035-replay`.
- **Protocol:** `benchmark/protocols/T035-protocol.md`, addendum "the replay recording for the article" (D76). Seed base 35200000, `--official`.
- **Verdict: pass** (P1–P4 all hold)
- **Environment:** MuJoCo 3.8.1, numpy 2.2.6, macOS 26.6.2 (25G83), 10 cores. The load average at the start was 18.68 / 17.64 / 20.05.

## Criteria

| Criterion | Result | Evidence |
|---|---|---|
| P1 normal jobs | PASS | `record-15.log`: `normal True … moved 24 of 24`. `record-50.log`: `normal True … moved 12 of 12`. Both reports have 0 messages, 0 notices, 0 stops and 0 swaps, and both pre-checks (rest and look) read `pass`. |
| P2 same as the tube system | PASS | `recordings/15/verify.json`: `same_as_direct: true`, 24 transfers, no differences. `recordings/50/verify.json`: `same_as_direct: true`, 12 transfers, no differences. |
| P3 player | PASS | `replay built … 15 files, 7.62 MB`. The check finds the manifest ok, no mismatches, no unlisted files, and 7.62 MB, under the 20 MB limit. |
| P4 replay check | PASS | The file and static web sessions each passed all 13 checks (ran, fit, taps, targets, job_screen, check, live, speed, pause, report, downloads, local, words). `all pass: True`, `exit 0`. |

## Per size

| Size | Moved | Job time (= working, waited 0) | Tube time | Frames | Video | same_as_direct | Seed | Wall time |
|---|---|---|---|---|---|---|---|---|
| 15 mL | 24 of 24 | 128.642 s | 122.59 s | 1336 (133.6 s) | 4.19 MB | true | (35200000, 1, 0) | 607.7 s |
| 50 mL | 12 of 12 (one load) | 83.919 s | 77.97 s | 865 (86.5 s) | 2.72 MB | true | (35200000, 2, 0) | 395.7 s |

The two sizes were recorded in parallel, as the task file says. The check took 2.5 min.

## Player

There are 15 files under `player/` plus `player-manifest.json`, 7,619,343 B in the manifest's total. The check counts 7,621,781 B because it includes the manifest. SHA-256 values come from `player/player-manifest.json`:

| File | Bytes | SHA-256 |
|---|---|---|
| app.css | 6,635 | c7ef54de27bd86219fc70fc3b35b4d0b30819e106083bdddbefa30fbc95f7ea0 |
| app.js | 39,694 | 08b5ee7f27518a84c62f7dcdb94a1b708ec56f873dc27e58d1c05607c21f74d9 |
| data-15.js | 392,607 | f123ddd9c0ffecfdbeecdc2d0357230a533c65f625b2f667002894a26f8e37cb |
| data-50.js | 196,253 | c5197375e2d411f88e6d39849e4d972d633db942de156c20ba42d7237e3c7639 |
| index.html | 640 | 27c88519b251a09e84891bf2d72319f0fdabf3f89b65f29de3ade6d965fd2d7c |
| rec15/J-DEMO-15.csv | 2,881 | 471b3acc965cc32c6d6276d555c2999f7468491e58ccbcc74419085dd49a8afd |
| rec15/live.mp4 | 4,191,511 | f46b876da87890ad60f80d85e4763d0ba97a45d94667001cf404bd30af99a0a4 |
| rec15/report.html | 8,039 | 275d66a4044f906bd25a62ac9e2c488106dd24423bc46584ed9d1703120fbe2a |
| rec15/report.json | 19,719 | a0911ecc25e58e05501c5567099fb236bc2e37eea78ee611550859dd95bae629 |
| rec50/J-DEMO-50.csv | 1,508 | 89046b5e9c5c75b6ea30f19939eae52b610f2000fb4df75e40eb2c745addd187 |
| rec50/live.mp4 | 2,721,438 | 2f01f409467e0da3b1acabd0bec2ca553866427e04613a26f9473f53ee970d6e |
| rec50/report.html | 6,439 | e9d8d55baf1254c736dee25bc9fe7a66851f4f4a53fb349d2ae83b69a07f78c2 |
| rec50/report.json | 11,861 | 3cfb06a1571ab79f476f7778141451a2f6c83d8bc8c4576b227d5362c6edf8cc |
| replay.js | 6,980 | f3c782ad85bf0ef75670117ae26b563e0a39ac047304889b61220f9817785229 |
| style.css | 13,138 | 1ac8d62a958633cf8b08363c7f3ca69b847341b69ef3fa2aefa4e31785e5d5e6 |

Manifest sha of each recording: 15 mL `e223ce2a…b2bd`, 50 mL `02c66a17…4adf` (full values in `player-manifest.json`).

## Not committed (left on disk in this folder)

| Path | Bytes | SHA-256 |
|---|---|---|
| recordings/15/live.mp4 (same file as player/rec15/live.mp4) | 4,191,511 | f46b876da87890ad60f80d85e4763d0ba97a45d94667001cf404bd30af99a0a4 |
| recordings/50/live.mp4 (same file as player/rec50/live.mp4) | 2,721,438 | 2f01f409467e0da3b1acabd0bec2ca553866427e04613a26f9473f53ee970d6e |
| player/rec15/live.mp4 | 4,191,511 | f46b876da87890ad60f80d85e4763d0ba97a45d94667001cf404bd30af99a0a4 |
| player/rec50/live.mp4 | 2,721,438 | 2f01f409467e0da3b1acabd0bec2ca553866427e04613a26f9473f53ee970d6e |
| check/file/*.png, check/web/*.png (28 screenshots) | 3,014,456 in total | per file in `check/png_sha256.txt` (committed) |
| recordings/15/live.mp4.sb-d0400451-IXYFIv | 4,183,304 | dc6f1003477461e518d4f1be1924c726b762c1d7b32d8e088b0423b7ce8517a6 |
| recordings/50/live.mp4.sb-d0400451-KPnQNO | 2,715,866 | 090326fe21c47dcc2c639ad00b9d786229bf49b9907c6755048066ccd640da8e |

No recording or player file is over 1 MB except the two MP4s. The largest text file is `recordings/15/timeline.json` (378,699 B), so it is committed.

## Unexpected

- **Leftover files:** each recording folder has an extra `live.mp4.sb-d0400451-…` file, a little smaller than `live.mp4`, written at the same minute. It looks like a leftover from the sandbox's file writes while the video was written. The player and the check use only `live.mp4`, whose SHA-256 matches the player manifest. I left both leftovers in place and did not commit them.
- **Commit recorded:** main had moved to a289c93 (a docs-only change), so the recordings and the check record that commit, not 9609cb2.
- **Check run record:** `check/summary.json` records `"official": false` and `"seed_base": null` for the check run itself. The check takes no seed. The recordings were made with `--official` and seed base 35200000.
- **Warnings:** the logs show only the usual MuJoCo `ARB_clip_control` line, once in each record log. There were no numpy RuntimeWarnings.
