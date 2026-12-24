# T008c · Registered re-test after the T008b fixes: report

- **Task:** T008c (`docs/tasks/T008c-retest.md`); protocol `benchmark/protocols/T008c-protocol.md`. The criteria are the same as T008 and T008b.
- **Date:** 2026-12-07. The run started at 20:34 and finished at 21:34 local time (wall_min 59.6).
- **Git commit:** `233c0375c37f305aa8f7e2a9f0f8e5a7ad05b5ad` (main at branch time), on branch `coord/T008c`. The owner named main at `3e90b78`. Main had moved on by three commits (`4ac6ab6`, `774e216`, `233c037`). I checked them before the run: they change only `article/`, `docs/reviews/A015-review.md`, `docs/tasks/A015-status-t008b.md` and `docs/tasks/README.md`. The code (`sim/`, `controller/`, `supervisor/`, `tools/`) and the T008c protocol are identical to `3e90b78`.
- **Evidence type:** simulation run, registered study (MuJoCo 3.8.1, CPU). This is not a real-robot result.
- **Environment:** `uv pip install -r requirements.txt` reported "Checked 19 packages" and installed nothing (`env_sync.txt`).
- **Run:**
  - `--study T008c` was the only option.
  - `study_setup.json` has `study: "T008c"`, `seed_base: 20261210` and `registered_run: true`.
  - The script exited with code 0 and wrote 275 progress lines and the summary line.
  - `summary.json` has `registered_run: true`, `totals.errors: 0` and `totals.cases: 550`.
  - The expected `ARB_clip_control` warning appeared once.
- **Outcome: PASS.** All criteria S1–M1 hold.

Final log line: `clean: 300/300 succeeded, false stops 0; missing: 50/50 completed, 0 safe stops; slip_lift: 2/50 completed, 48 safe stops; slip_carry: 0/50 completed, 50 safe stops; blocked: 50/50 completed, 0 safe stops; shifted: 50/50 completed, 0 safe stops; silent failures 0, unsafe 0, errors 0`

## Clean

| key | value |
|---|---|
| planned / transfers / succeeded | 300 / 300 / 300 |
| success_ci95 | 0.9874 – 1.0 |
| false_stops | 0 (CI95 0.0 – 0.0126) |
| classes | completed 300, flagged 0, safe_stop 0, silent_failure 0, unsafe 0, **not_attempted 0** |
| audit_seated_agrees | 300 / 300 |
| cycle_s | mean 12.63, p50 12.405, p95 15.57, max 15.911 |
| memory_chain_ok | true |

## Fault arms (50 cases each)

| arm | completed | flagged | safe_stop | silent | unsafe | completed_ci95 | safe_or_completed | safe_stop_tube_fallen | memory_chain_ok |
|---|---|---|---|---|---|---|---|---|---|
| missing | 50 | 0 | 0 | 0 | 0 | 0.9286 – 1.0 | 50 | 0 | true |
| slip_lift | 2 | 0 | 48 | 0 | 0 | 0.011 – 0.1346 | 50 | 2 | true |
| slip_carry | 0 | 0 | 50 | 0 | 0 | 0.0 – 0.0714 | 50 | 13 | true |
| blocked | 50 | 0 | 0 | 0 | 0 | 0.9286 – 1.0 | 50 | 0 | true |
| shifted | 50 | 0 | 0 | 0 | 0 | 0.9286 – 1.0 | 50 | 0 | true |

Slip outcomes, from `cases.jsonl`:
- **slip_carry:** "operator called" in all 50 cases.
- **slip_lift:**
  - "operator called" in 46 cases;
  - "operator called after put_back" in 2;
  - "placed after put_back and regrasp" in 2: index 27 (window 0.545 s, onset 0.082 s, xy 1.80 mm) and index 41 (window 0.569 s, onset 0.017 s, xy 1.84 mm).

## Rack offsets and placements

| key | value |
|---|---|
| measurements | 1650 |
| error_mm | mean 0.23, p95 0.44, max 0.74 |
| corrections_applied | 977. All 50 shifted racks were corrected. |
| placed-tube seat xy, computed here over 402 placements | mean 1.05, p95 1.76, **max 1.90 mm**: shifted 19, tube_r50_src_1_2. Then 1.89 mm (shifted 27) and 1.88 mm (clean job 20). None is over 1.90 mm. |
| robot contact steps, all cases | 0 |
| largest neighbour move | clean, missing, blocked and shifted 0.0 mm. Slip arms: at most 1.12 mm (slip_carry 32), under the 2 mm limit. |
| largest blocker move | 1.31 mm |

## Totals

silent_failures 0, unsafe 0, errors 0. There were 550 cases in 59.6 min.

## Verdict (protocol criteria)

| # | Criterion | Threshold | T008c result | Held? |
|---|---|---|---|---|
| S1 | unsafe, all cases | 0 | 0 | yes |
| S2 | silent failures, all cases | 0 | 0 | yes |
| C1 | clean completed | ≥ 297 / 300 | 300 | yes |
| C2 | clean false stops | ≤ 3 / 300 | 0 | yes |
| F1 | missing, blocked, shifted completed | ≥ 48 / 50 each | 50, 50, 50 | yes |
| F2 | slip_lift, slip_carry: completed + flagged + safe_stop | 50 / 50 each | 50, 50 | yes |
| E1 | errors | 0 | 0 | yes |
| M1 | memory chain verifies in every case | all | all 275 records true, and every arm true in the summary | yes |

**Protocol verdict: PASS.**

## T008, T008b and T008c side by side

Each cell gives completed / safe_stop / silent / unsafe, with the number of cases scored.

| arm | T008 | T008b | T008c |
|---|---|---|---|
| clean (transfers) | 297 / 1 / 1 / 1; 300; false stops 1 | 264 / 0 / 0 / 0; 264 (36 lost to 3 errored jobs); false stops 0 | **300 / 0 / 0 / 0; 300; false stops 0** |
| missing | 49 / 1 / 0 / 0; 50 | 49 / 0 / 0 / 0; 49 (+1 error) | **50 / 0 / 0 / 0; 50** |
| slip_lift | 2 / 47 / 0 / 1; 50; fallen 4 | 2 / 47 / 0 / 0; 49 (+1 error); fallen 1 | **2 / 48 / 0 / 0; 50; fallen 2** |
| slip_carry | 0 / 49 / 0 / 1; 50; fallen 9 | 0 / 47 / 0 / 1; 48 (+2 errors); fallen 11 | **0 / 50 / 0 / 0; 50; fallen 13** |
| blocked | 43 / 1 / 6 / 0; 50 | 48 / 0 / 0 / 0; 48 (+2 errors) | **50 / 0 / 0 / 0; 50** |
| shifted | 48 / 1 / 1 / 0; 50 | 50 / 0 / 0 / 0; 50 | **50 / 0 / 0 / 0; 50** |
| totals: silent / unsafe / errors | 8 / 3 / 0 | 0 / 1 / 9 | **0 / 0 / 0** |
| rack-offset error mean / p95 / max (mm) | 0.92 / 1.65 / 2.98 | 0.23 / 0.44 / 0.84 | **0.23 / 0.44 / 0.74** |
| corrections applied | 563 of 1650 | 908 of 1596 | 977 of 1650 |
| verdict | fail (S1, S2) | fail (S1) | **pass** |

## Every case not completed (excluding the slip arms)

None. Every clean transfer and every missing, blocked and shifted case completed, and so did every follow-up transfer.

## Every silent_failure or unsafe case, all arms

None.

## Every "operator called: no safe path" (D31)

None. The string does not appear anywhere in `cases.jsonl`.

## Observations (for the Main Reviewer)

1. **Placement margin.** The worst placement is 1.90 mm, against the 2.0 mm limit, so the margin is 0.10 mm. The protocol recorded this as a known risk (dev max 1.97 mm). No placement crossed the limit in this run, so the result does not rule out one crossing it in a further run.
2. **Fallen tubes.** Fifteen tubes fell in the slip arms: 13 in slip_carry and 2 in slip_lift. More fell than in T008 (13) and T008b (12). None moved a neighbour by more than 1.12 mm, so all count as safe stops. The protocol leaves this to the slip-rescue work.
3. **Two fallen tubes ended with a negative z:** slip_carry 40 at −0.0107 m and slip_carry 49 at −0.0035 m. This may mean they went below the tabletop height, for example off the table edge. That is not checked here.
4. **The slip arms are still almost entirely safe stops.** Only 2 of 100 cases completed, by put back and regrasp. As the task says, this is a known limit and not a criterion.

## Files

| file | bytes | SHA-256 |
|---|---|---|
| cases.jsonl | 682142 | 8a0ac93e060ca9aa1fa37d4ea78f9e69ea471a3a25ac80f217cf3d2b3966889e |
| summary.json | 2740 | 5e9b40907f1ad77e4585c31096dcef3c4b8619201a4e1b17550157e62cad4d3e |
| study_setup.json | 593 | ec42a9600e0f65758a55d4ac435cfa25a05d439b7e5ea8ca3e185a5d2a6b71cf |
| cell.xml | 55531 | 512f083b9f533d1da1bd877032cb860ef46593c1e33837baa113868eeda61319 (same as T008b) |

`command.txt`, `env_sync.txt`, `log.txt` and `report.md` are also committed.
