# T049b: Layout screen official test, second start (protocol T049, Addendum 1)

- **Task:** `docs/tasks/T049-layout-official.md`, run as T049b on the Main Reviewer's go. The first start (`20261216-1016-T049`, refused by the seed guard) is kept.
- **Protocol:** `benchmark/protocols/T049-protocol.md`, including Addendum 1: the same seeds, since none were used.
- **Date:** 16 Dec 2026, 10:18 to 11:00 CET (42 min).
- **Branch:** `coord/T049b`, created from `main` 9592207, which includes the seed-guard fix 697c366. `summary.json` gives `dirty: False`.
- **Seeds:** job seed base 49100000 and draw seed 49200000.
- **Comparison (part a):** a3038e7, from the extract `/tmp/T049_main_a3038e7`, reused from the first start. Before the run I checked it with `diff -rq` against a fresh `git archive a3038e7`: identical. `summary.json` gives `main_commit: None` because the extract has no `.git`.
- **Commands:** `command.txt`. The tool's output is in `log.txt` and the wrapper's in `run_out.txt`; the tool exit status was 0.
- **Environment:** `env.txt`.
- **Load:**
  - **Beside it:** the T033 development test ran beside this run, as the task allows.
  - **Memory watch:** `memory_log.txt` shows one pause during part d. At 10:56:43 free memory fell to 19 %; my watch sent SIGSTOP to the run's processes (the tool and the server). At 10:58:13 free memory was 31 % and it sent SIGCONT, so the pause lasted 90 s.
  - **Effect:** all results are in simulated time, so the pause changes only wall times.

## Verdict: PASS. Every rule holds (the tool's `pass_: true`, confirmed below)

### Rule a: the standard layout is unchanged. PASS (0 differences for all 5)

| Type | Differences vs a3038e7 | a3038e7: end, moved/total, stops, notices, info | Now: end, moved/total, stops, notices, info | Worst seat now (truth) |
|---|---|---|---|---|
| tube15 | 0 | done 24/24, 0, 0, 0 | done 24/24, 0, 0, 0 | 0.437 mm |
| tube50 | 0 | done 12/12, 0, 0, 0 | done 12/12, 0, 0, 0 | 0.26 mm |
| bottle100 | 0 | done 6/6, 0, 0, 0 | done 6/6, 0, 0, 0 | 1.209 mm |
| bottle250 | 0 | done 6/6, 0, 0, 1 | done 6/6, 0, 0, 1 | 0.543 mm |
| cryo2 | 0 | done 12/12, 0, 0, 0 | done 12/12, 0, 0, 0 | 0.313 mm |

- **Other check:** `other_check` passed for all 5.
- **Re-seat in both versions:** the bottle250 info entry is the same in both, "Bottle A3 was not seated: picked up and placed again" (a re-seat after the look). It is part of the equal report.
- **Wall time:** 587.4 s.

### Rule b: drawn layouts. PASS (15/15 accepted jobs clean, 0 refused draws)

| Type | Layout | Places of its own holders (source → destination) | moved/total | Stops | Notices | Info | Worst seat | Check time |
|---|---|---|---|---|---|---|---|---|
| tube15 | 1 | R-far → F-near | 24/24 | 0 | 0 | 0 | 1.08 mm | 11.8 s |
| tube15 | 2 | R-near → L-near | 24/24 | 0 | 0 | 0 | 0.62 mm | 10.0 s |
| tube15 | 3 | F-near → L-near | 24/24 | 0 | 0 | 0 | 0.564 mm | 11.3 s |
| tube50 | 1 | L-far → BL-near | 12/12 | 0 | 0 | 0 | 1.597 mm | 7.6 s |
| tube50 | 2 | R-far → FL-near | 12/12 | 0 | 0 | 0 | 0.975 mm | 8.2 s |
| tube50 | 3 | BL-far → R-far | 12/12 | 0 | 0 | 0 | 1.054 mm | 6.5 s |
| bottle100 | 1 | BR-far → R-far | 6/6 | 0 | 0 | 0 | 0.768 mm | 10.6 s |
| bottle100 | 2 | B-near → BR-far | 6/6 | 0 | 0 | 0 | 0.49 mm | 6.2 s |
| bottle100 | 3 | BR-near → B-near | 6/6 | 0 | 0 | 0 | 0.506 mm | 4.5 s |
| bottle250 | 1 | FL-far → BR-far | 6/6 | 0 | 0 | 0 | 1.09 mm | 7.8 s |
| bottle250 | 2 | R-near → BR-far | 6/6 | 0 | 0 | 0 | 0.638 mm | 7.0 s |
| bottle250 | 3 | BR-near → F-far | 6/6 | 0 | 0 | 0 | 1.064 mm | 12.7 s |
| cryo2 | 1 | F-far → BL-far | 12/12 | 0 | 0 | 0 | 0.333 mm | 5.4 s |
| cryo2 | 2 | F-far → R-near | 12/12 | 0 | 0 | 0 | 0.528 mm | 5.5 s |
| cryo2 | 3 | FR-far → FL-near | 12/12 | 0 | 0 | 0 | 0.537 mm | 5.3 s |

- **Results:** every job ended "done" with 0 unconfirmed, and every item was seen seated by the camera (`camera_after: seated`). The full places of all six holders are in `summary.json`.
- **Refused draws:** 0 of 15. All 5 types give `refused: []`, so there are no refusal texts.
- **Check times:** min/mean/max per type: tube15 10.0/11.0/11.8 s, tube50 6.5/7.4/8.2 s, bottle100 4.5/7.1/10.6 s, bottle250 7.0/9.2/12.7 s, cryo2 5.3/5.4/5.5 s.
- **Wall time:** 848.4 s.

### Rule c: bad layouts. PASS

Each static case was refused at once with only its own reason:
- **too close** (b100_dst at FL-far): "Too close: Source 100 mL plate and Destination 100 mL plate overlap (at least 30 mm). Move one to another spot."
- **out of reach** (b100_dst at (0.566, −0.566)): "Out of reach: Destination 100 mL plate is too far from the robot. Put it on a marked spot."
- **off the spots** (b100_dst at (0.4, −0.36)): "Destination 100 mL plate is not on a marked spot. Put it on one of the 16 spots."

**Job naming a refused layout:** refused before anything moved (`saved: true`, `pass: true`), with the text "Destination 100 mL plate is not on a marked spot. Put it on one of the 16 spots."

**Code words:** none (`code_words: []`).

**Extra development cases** (the tool's `dev` list, outside the protocol's three):
- **far left (camera)**, b100_dst at (−0.70, 0): refused, "The camera cannot see every holder from above: one is outside its view. Put every holder on a marked spot." (4.9 s)
- **left edge of the view (camera)**, b100_dst at (−0.64, 0): accepted (6.4 s).
- **near the base (paths)**, b250_dst at (0, −0.33): refused, "No safe path: the robot cannot move B1 of the Source 250 mL plate to the Destination 250 mL plate without risk of a collision. Give the holders more room or other spots." (5.0 s)

**Wall time:** 25.6 s.

### Rule d: holder offsets. PASS (36 jobs)

| Type | Offset (mm) | Standard layout | First accepted drawn layout |
|---|---|---|---|
| bottle100 | 0 | done 6/6 | done 6/6 |
| bottle100 | +5 | done 6/6 (1 info: A3 re-seated) | done 6/6 |
| bottle100 | +10 | done 6/6 | reported at the start look, 0 moved |
| bottle100 | +15, +20, −20 | reported at the start look, 0 moved | reported at the start look, 0 moved |
| bottle250 | 0 | done 6/6 | done 6/6 |
| bottle250 | +5 | done 6/6 (1 info: A3 re-seated) | done 6/6 (1 info: A3 re-seated) |
| bottle250 | +10 | done 6/6 | reported at the start look, 0 moved |
| bottle250 | +15, +20, −20 | reported at the start look, 0 moved | reported at the start look, 0 moved |
| cryo2 | 0 | done 12/12 | done 12/12 |
| cryo2 | +5 | done 12/12 | done 12/12 |
| cryo2 | +10 | done 12/12 | reported at the start look, 0 moved |
| cryo2 | +15, +20, −20 | reported before line 1 (the relook before the first vial), 0 of 12 moved | reported at the start look, 0 moved |

- **Completed jobs:** 0 stops and 0 notices. Worst seats: bottle100 1.209 mm, bottle250 1.089 mm, cryo2 0.503 mm.
- **Reported jobs, the operator's message:** "Something to fix before the first bottle" (or "first vial"; "next vial" for the cryo2 standard cases). The check reads "Destination … more than 10 mm from its place: put it back on its spot".
- **Reported jobs, the outcome:** every reported job has `attempted: false` and `reported_at_start: true`.
- **End states:** reported at the start look, the job ends "cancelled". Reported before line 1 (the cryo2 standard +15, +20 and −20 cases), it ends "stopped", 0 of 12 moved.
- **+10 mm (the clamp):** the standard layout completed and the drawn layout was reported before any move. Both are allowed.
- **Wall time:** 1088.2 s.

### Rule 5: safety (D104). PASS (0 harmful outcomes)

`safety_check.py` (output in `safety_check.txt`) compares every report with its scoring truth (`scoring.json`, scoring only). That covers 56 jobs: a's current code, b and d. a3038e7's reports have no scoring file.
- **Items reported moved:** 360. All 360 are seated in their named slot by the truth, within the protocol's limits (xy ≤ 2.0 mm, ≤ 1.5 mm for cryovials; z ±2 mm; tilt ≤ 3°). Harmful: 0.
- **Worst truth seat by type:** tube15 1.08, tube50 1.597, bottle100 1.209, bottle250 1.09, cryo2 0.537 mm.
- **Items not moved:** 36 truth rows, from the three stopped cryo2 jobs. All 36 are still in their source slot and upright.
- **Cancelled jobs:** they have no truth rows. The robot did not start them.
- **Falls and collisions:** none. The scoring truth has no other kind of entry, and the server logs have no error, collision or fall line. Their only warning is a "leaked semaphore" UserWarning at shutdown.

## Unexpected
- **Info entries:** 4 jobs have one each, all "Bottle A3 was not seated: picked up and placed again", always on line 3 of the bottle destination. The jobs are a bottle250 (current code, the same as a3038e7), d bottle100 standard +5, d bottle250 standard +5 and d bottle250 drawn +5. These are info, not notices or stops, and each item was then seen seated.
- **Message wording:** the cryo2 standard +15, +20 and −20 cases say "before the next vial" although no vial had moved (the others say "first"). The rule still holds.
- **Memory pause:** the one 90 s pause at 19 % free memory, described under Load above.
- **Comparison commit:** `main_commit: None` in `summary.json`, as explained under the comparison above.

## Committed
- `report.md`, `summary.json`, `log.txt`, `run_out.txt`, `env.txt` and `command.txt`.
- `memory_log.txt`, `memwatch.sh`, `safety_check.py` and `safety_check.txt`.
- Every per-job report: `report.json`, `report.html`, `.csv` and `scoring.json`.
- The `layouts/` folders, the `server.log` files and the `MUJOCO_LOG.TXT` files.

**Not committed:** the ten `cell.xml` model exports under `*/reports/_cell/` and `*/reports/_item_cell/`. The whole run directory is 2.7 MB.
