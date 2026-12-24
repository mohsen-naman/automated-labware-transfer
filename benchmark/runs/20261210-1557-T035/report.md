# T035 official check · The operator interface

- **Task:** T035 official check (`docs/tasks/T035-official-check.md`)
- **Protocol:** `benchmark/protocols/T035-protocol.md`
- **Date:** 10 December 2026, 15:57 to 16:29
- **Commit:** 172861577aa352f245bc0399633cb048cceb489a (main 1728615), branch coord/T035, with a clean tree apart from untracked run folders
- **Evidence types, kept apart below:**
  - simulation runs: the scripted check in `check/`;
  - offline checks: the browser sessions in `browser/`.
- **Environment:** MuJoCo 3.8.1, numpy 2.2.6, macOS 26.6.2 (25G83), 10 cores, Google Chrome present (`env.txt`)
- **Load at the start:** load averages 11.18, 13.02, 13.55
- **Seed base:** 35100000 (official). Both tools ran with `--official`.
- **Owner's server:** nothing was listening on port 8035 when the browser step started. The browser tool used its own port.
- **Verdict:** **pass.** R0 and O1–O7 all PASS, and `t035_criteria.py` exits 0 ("ALL PASS").

## Criteria (from `criteria.txt` and the two `summary.json`)

| Criterion | Measured | Result |
|---|---|---|
| R0 Run record | Both runs are from one commit (1728615…) with seed base 35100000, and both are official (True/True). The browser run was compared with this check run. 9/9 scenarios and 7/7 sessions ran. | PASS |
| O1 Truth | In every runner scenario the truth, report-field and contact checks pass, with no problems listed. | PASS |
| O2 Messages | Every message matches its cause, and the expected messages are present (the list is below). | PASS |
| O3 Clock | Finished − Started = working + waited in every scenario, and waited equals the scripted wait (table below). | PASS |
| O4 No change to the tube system | S1 = R1 is identical over 24 transfers, and S2 = R2 over 12. Neither has a difference. | PASS |
| O5 Held tube (S4) | Details below | PASS |
| O6 Rack swap (S6b) | Details below | PASS |
| O7 Browser | All 7 sessions are ok and the same as the scripted runs. Every download returned 200: printable HTML, CSV and JSON, 21 of 21. | PASS |

### O5, the held tube (S4)

- **Limits:** the finger opening must be at least 14.0 mm, which is the tube body minus 3 mm. The camera must see at least 15 points.
- **"Tube removed" tapped before the tube is taken out:**
  - the finger opening reads **19.86 mm**;
  - the corner camera sees **111 points before** and **110 after**;
  - so the gripper is not empty, and the answer is refused.
- **After the tube is taken out:**
  - the finger opening reads **0.40 mm**;
  - the camera sees 111 points before and **0 after**;
  - so the gripper is confirmed empty.
- **Only 1 check happened before the removal,** with no problems listed.

### O6, the rack swap (S6b): racks put down off position and turned (limits 1.0 mm and 0.5°)

| Rack (load 2) | Found centre (m) | True centre (m) | Error | Found turn | True turn | Turn error |
|---|---|---|---|---|---|---|
| r50_src | (0.0586, −0.5060) | (0.05863, −0.50600) | 0.03 mm | 1.5° | 1.5° | 0.0° |
| r50_dst | (0.0431, 0.5113) | (0.04311, 0.51136) | 0.06 mm | −2.0° | −2.0° | 0.0° |

All 24 tubes were placed. In S6, where the racks are put back in place, the errors are 0.1 mm and 0.0 mm, and 0.0° and 0.03°.

## Per scenario (scripted check; simulated time)

| Scenario | End | Moved / total | Messages (id, kind, cause, slot, answer) | Job s = working + waited (scripted wait) | Wall s |
|---|---|---|---|---|---|
| S1 clean 15 mL, Pause/Resume | done | 24/24 | none | 151.599 = 128.599 + 23.0 (23.0) | 250.0 |
| S2 clean 50 mL | done | 12/12 | none | 88.262 = 85.262 + 3.0 (3.0) | 166.0 |
| S3 tube put into a destination slot | done | 11/12 | M1 notice, destination_occupied, B3, continue | 73.209 = 70.209 + 3.0 (3.0) | 115.1 |
| S4 destination rack taken away while holding | done | 7/8 | M1 stop, rack_not_found_holding, A4, continue; M2 stop, gripper_not_empty, A4, tube_removed | 110.097 = 53.097 + 57.0 (57.0) | 80.3 |
| S5 source rack taken away, then Stop job | stopped | 3/8 | M1 stop, rack_not_found, A4, stop | 39.239 = 21.239 + 18.0 (18.0) | 35.0 |
| S6 two loads with a rack swap | done | 24/24 | M1 attention, rack_swap, continue | 258.109 = 165.109 + 93.0 (93.0) | 313.6 |
| S6b rack swap, racks put down off position | done | 24/24 | M1 attention, rack_swap, continue | 260.999 = 167.999 + 93.0 (93.0) | 292.8 |
| R1 (S1 job without the interface) | | 24 transfers | | | 251.2 |
| R2 (S2 job without the interface) | | 12 transfers | | | 160.1 |

The check ran 3 processes and took 573.5 s of wall time in all.

## Per session (browser, headless Chrome)

| Session | Window | Taps | Wall s | Same as scripted | ok |
|---|---|---|---|---|---|
| S1 | 1280 × 800 | 10 | 227.8 | yes | yes |
| S2 | 1920 × 1080 | 11 | 201.1 | yes | yes |
| S3 | 2560 × 1440 | 22 | 175.2 | yes | yes |
| S4 | 1000 × 700 | 22 | 123.1 | yes | yes |
| S5 | 1280 × 800 | 16 | 65.4 | yes | yes |
| S6 | 1920 × 1080 | 9 | 281.9 | yes | yes |
| S6b | 1280 × 800 | 9 | 205.3 | yes | yes |

## Wall time

- **Step 0:** 15:57, under 1 min.
- **Step 1** (scripted check): 15:57:43 to 16:07:18, 9.6 min.
- **Step 2** (browser sessions): 16:07:25 to 16:28:46, 21.4 min.
- **Step 3** (criteria): 16:28:54, about 1 s.

## Problems and notes

None of these affected a result. There is no Traceback in any log.

- **MuJoCo:** "WARNING: ARB_clip_control unavailable while mjDEPTH_ZEROFAR requested, depth accuracy will be limited", 9 times, once per scenario log.
- **numpy matmul RuntimeWarnings** (divide by zero, overflow, invalid value):
  - from `supervisor/vision.py`: lines 55 and 308, 4 times each; lines 333, 337 and 351, 2 times each;
  - from `supervisor/agent_id.py` line 129, once. That line has not appeared in earlier runs' logs.
- **R1 and R2 have no ok field:** a grep for "error" matched their log line `{"scenario": "R1", "ok": null, "error": null, "problems": null}`. They are the regression runs without the interface, compared in O4.

## Not committed

- **70 PNG screenshots** under `browser/S*/`: 13,365,790 B in all, the largest 600,718 B (`browser/S3/03-live-tube-1.png`). Their SHA-256 are in `png_sha256.txt`, which is committed.
- **10 `cell.xml` files,** 55,636 B each: `check/{S1,S2,S3,S4,S5,S6,S6b,R1,R2}/cell/` and `browser/reports/_cell/`. They are not on the include list.
- **No file in the run is over 1 MB.**
