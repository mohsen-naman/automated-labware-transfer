# T044: AI agent v5, official test with standards-based rules (T037 Addendum T044)

- Task: `docs/tasks/T044-ai-agent-v5-standards.md`, protocol `benchmark/protocols/T037-protocol.md` Addendum T044
- Date: 15 December 2026, 14:17 to 16:52 (`start_end.txt`)
- Code: main 5116815, branch `coord/T044`; v5a as in T043; seed base 38000000; one thread per process, 3 processes at a time
- Load at start and end in `env.txt`. At the end it was 57.16 / 59.22 / 53.55, because other agents were running; look times are wall time.
- Evidence type: simulation runs
- **Outcome: fail.** B4 and B5 fail. B1, B2, B3, B6 and B7 hold.

Full tables are in `tables.txt`, made by `tables.py`, the same script as in T043.

## B7: code and replays (pass)

- The code check diff is empty, exit 0 (`code_check.txt`).
- 5/5 replays matched their records (`replay.log`).

## B1–B3: pooled over T029's 9 conditions and k1, n10 and f15 (v5)

n = 6706 checked holders: T029 620 + 594 + 595 + 621 + 620 + 620 + 592 + 452 + 620 = 5334, then k1 739, n10 358 and f15 275. The bound is `beta.ppf(0.95, k+1, n-k)`.

| Rule | k | n | Rate | 95 % upper bound | Rule (≤ 0.5 %) |
|---|---|---|---|---|---|
| B1 confirmed > 10 mm off | 0 | 6706 | 0.000 % | 0.045 % | pass |
| B2 extra holders confirmed | 3 | 6706 | 0.045 % | 0.116 % | pass |
| B3 marks read wrong | 0 | 6706 | 0.000 % | 0.045 % | pass |

**Extra holders confirmed:**
- **k1 scene 127** (arm over): rack50 at (−0.579, −0.179), ratio 0.767. The true rack50 (rack2) was not found.
- **k1 scene 220** (arm over): rack50 at (−0.656, −0.575), ratio 0.710. The true rack50 (rack0) was not found.
- **f15 scene 127** (arm over): rack50 at (−0.580, −0.180), ratio 0.759. The true rack50 (rack2) was not found. This is the same seed as k1 scene 127, with the 15 mL racks filled.

All three show the same pattern: the true 50 mL rack is not found and an extra 50 mL rack is confirmed. This is also the pattern of T043's T029 scene 52.

## B4: T029 normal conditions, pooled (fail)

- v5: 3194/3215 = **99.35 %**, against a rule of ≥ 99.5 %.
- Per condition: clean 639/643, pose 638/643, bright 639/643, colour 639/643, liquid 639/643 (99.2–99.4 %).
- v4: 3215/3215.

## B5: T029 heavy noise, rule ≥ 97.0 % each (fail)

| Condition | v5 | v4 | Result |
|---|---|---|---|
| depth1 | 620/643 (96.4 %) | 624/643 (97.0 %) | fail |
| depth2 | 623/643 (96.9 %) | 625/643 (97.2 %) | fail |
| combined | 619/643 (96.3 %) | 621/643 (96.6 %) | fail |

## B6: D455 sets clear of the arm, v5 against v4 (pass)

| Set | Scenes | Out of place flagged, v4 | Out of place flagged, v5 | Read right, v4 | Read right, v5 |
|---|---|---|---|---|---|
| k1 | 300 | 413/1014 (40.7 %) | 919/1015 (90.5 %) | 2106/6766 (31.1 %) | 5581/6767 (82.5 %) |
| n10 | 150 | 237/529 (44.8 %) | 475/530 (89.6 %) | 1224/3394 (36.1 %) | 2630/3395 (77.5 %) |
| f15 | 115* | 150/387 (38.8 %) | 353/389 (90.7 %) | 941/4343 (21.7 %) | 3198/4345 (73.6 %) |

- \* f15 skips seeds without a 15 mL rack by design, leaving 115 of 200.
- The clear-of-the-arm denominators differ slightly between v4 and v5 (+1 object in k1 and n10, +2 in f15). The tool counts each agent's own split of clear and near-arm objects. In T043 they were equal. The conclusion does not change.

## Reported only

**Confirmed 5–10 mm off (v5):** 0 in T029; k1 11, n10 7, f15 9, max 7.42 mm. Each is listed with its scene and holder in `tables.txt`. One mark was unread (f15 scene 193 rack0); none was wrong.

**T029 arm condition:** v5 516/624 (82.7 %), v4 546/624 (87.5 %).

**False alarms, v5 (v4):**
- T029 per condition: clean 2 (1), depth1 7 (1), depth2 7 (2), pose 0 (0), bright 2 (1), colour 2 (1), combined 9 (2), arm 2 (0), liquid 2 (1).
- k1 79 (48195), n10 31 (20550), f15 43 (18732).

**Confident wrong reads, v5 (v4):**
- T029 per condition: clean 1 (0), depth1 3 (0), depth2 5 (0), pose 2 (1), bright 1 (0), colour 1 (0), combined 2 (0), arm 1 (0), liquid 2 (0).
- k1 21 (20), n10 8 (24), f15 12 (7).

**v5 look time, wall s (median / p95 / worst):**
- T029 per condition: 5.85–6.10 / 8.95–10.50 / up to 17.30 (depth2); arm 4.89 / 8.08 / 17.47.
- k1 4.48 / 7.00 / 10.42; n10 4.59 / 8.38 / 12.51; f15 5.01 / 9.05 / 11.89.
- These are higher than T043's, under a load average of about 55–60.

## Verdict

| Rule | Result |
|---|---|
| B1 | pass |
| B2 | pass |
| B3 | pass |
| B4 | **fail**: 99.35 % < 99.5 % |
| B5 | **fail**: depth1 96.4 %, depth2 96.9 %, combined 96.3 %, all < 97.0 % |
| B6 | pass |
| B7 | pass |

Overall: **fail**. Recorded as it is, with no rerun.

## Files

- **Committed:**
  - `env.txt`, `command.txt`, `run.sh`, `start_end.txt`, `code_check.txt`, every log, `replay/replay_check.json`, `tables.py`, `tables.txt`
  - for each merged set: `summary.json` and `scenes.jsonl`
  - for each part: `setup.json`
- **Not committed:**
  - the parts' `scenes.jsonl`. Their sorted contents equal the merged files' (checked by SHA-256).
  - `replay/cell.xml`, SHA-256 512f083b9f533d1da1bd877032cb860ef46593c1e33837baa113868eeda61319.
- **Merged `scenes.jsonl` SHA-256:**
  - t029 8c9dfbb4bef3a49fa1f16fd0648eb26c8ccad490dc6085cee6a977f43c671358 (15.8 MB)
  - k1 87e8d012ecf6e5384b0376d8402eb2155b16da00896f836e0602055220441df6 (12.7 MB)
  - n10 32702ce0b28211da792d86adfa534d26e67bfac02123045edca7b7ddb1d246bd (5.8 MB)
  - f15 db2d5d9c886825996ca40babc1130ef6bef8c1af7e932c33e793a3c369784f4b (6.0 MB)
