# T052j: demo built from T052i's clean layouts, and browser check

- Task: docs/tasks/T052-demo-layouts.md, section T052j; protocol benchmark/protocols/T052-protocol.md, Addendum 9 (as clarified on main 969d570, before the build)
- Branch coord/T052j from main 969d5705af21fdce9a90bcdf2ebd1bbbc4d1e1e2; build and check both record dirty false
- Date: 19 Dec 2026; build finished 12:24:13, browser check 12:24:18 to 12:31:28
- Evidence type: offline build and browser check. No recording, no seeds.
- **Outcome: PASS.**

## Precondition
- The task first asked for an empty `git status --short` of T052i's run folder. It printed 928 lines (927 untracked .json.gz library files and demo/), so nothing was built and the Main Reviewer was asked. Ruling, recorded in Addendum 9 before the build: no tracked change, and every library file listed in the 4 manifests present with a matching SHA-256, with no unlisted .json.gz.
- Met before the build (precheck.log) and again after the check (postcheck.log): 0 tracked changes; 129 + 132 + 302 + 384 files listed, 0 missing, 0 mismatched, 0 unlisted.

## Build (pass)
- `demo built in .../demo: 24 files, 6.76 MB` (full line in build.log).
- Size: 6,781,144 bytes (6.78 MB by the check, 6.76 MB by the build, which leaves out the manifest file). Limit 10 MB: met.
- `left_out`: `["tubes-layout-1"]` in the tube recording's entry (`layouts[1].left_out`), `[]` in the item recording's. The manifest has no top-level `left_out`.
- demo-manifest.json SHA-256 2f06d063b70bcd9726ca01a4881a6cb96235ef17db7692975c7a48e077eec1de; it holds both recordings' layouts and summary SHA-256.

| lane | states | transfers | body_deg_before_correction |
|---|---|---|---|
| 15L1 | 53 | 618 | 46.62 |
| 15L2 | 106 | 1316 | 48.84 |
| 50L1 | 21 | 106 | 3.43 |
| 50L2 | 40 | 251 | 3.42 |
| 15@tubes-layout-2L1 | 96 | 772 | 2.78 |
| 15@tubes-layout-2L2 | 200 | 2449 | 2.8 |
| 50@tubes-layout-2L1 | 28 | 158 | 3.37 |
| 50@tubes-layout-2L2 | 56 | 356 | 3.46 |
| cryo2L1 | 20 | 111 | 2.75 |
| cryo2L2 | 38 | 239 | 3.17 |
| bottle100L1 | 9 | 22 | 1.18 |
| bottle100L2 | 16 | 53 | 0.91 |
| bottle250L1 | 10 | 24 | 0.92 |
| bottle250L2 | 18 | 59 | 1.06 |
| cryo2@layout-1L1 | 13 | 78 | 3.17 |
| cryo2@layout-1L2 | 24 | 155 | 3.07 |
| bottle100@layout-1L1 | 13 | 32 | 46.22 |
| bottle100@layout-1L2 | 24 | 77 | 46.22 |
| bottle250@layout-1L1 | 13 | 28 | 1.05 |
| bottle250@layout-1L2 | 36 | 114 | 1.06 |
| cryo2@layout-2L1 | 13 | 78 | 2.73 |
| cryo2@layout-2L2 | 24 | 155 | 2.16 |
| bottle100@layout-2L1 | 9 | 22 | 88.33 |
| bottle100@layout-2L2 | 17 | 56 | 80.61 |
| bottle250@layout-2L1 | 19 | 40 | 1.15 |
| bottle250@layout-2L2 | 44 | 137 | 14.08 |

file: 62 contrast scans, 4344 texts, 0 low

web: 40 contrast scans, 2736 texts, 0 low

The limit is 90. Highest: bottle100@layout-2, 88.33 (L1) and 80.61 (L2). T052h's report gives 88.49 for the same L1 lane.

## Browser check (pass)
- All 18 items pass in both sessions, problems none: ran, fit, taps, targets, job_screen, check, live, view, pause, stop, swap, report, downloads, local, words, items, hook, layout. file 1440x900, 171 taps; web 390x844, 129 taps.
- `started_without_stream`: true in both.
- `layout_lists` (same in both): 15 and 50 mL: Standard layout, Random layout 1. cryo2, bottle100, bottle250: Standard layout, Random layout 1, Random layout 2.
- `layout_jobs`:

| session | type | layout (library) | slots | loads | moved |
|---|---|---|---|---|---|
| file | 15 mL | Random layout 1 (tubes-layout-2) | A1, B3, C2, D4 | 2 | 8 |
| file | cryo2 | Random layout 1 (layout-1) | A2, A5, C3 | 2 | 6 |
| file | bottle250 | Random layout 2 (layout-2) | all | 1 | 6 |
| web | bottle100 | Random layout 1 (layout-1) | all | 2 | 12 |
| web | 50 mL | Random layout 1 (tubes-layout-2) | A2, B1, C3 | 1 | 3 |

- `layout_jobs_skipped`: absent in both, so nothing was skipped (tools/t035_demo_browser.py:281 writes it only when a job is skipped, and never in an official build).

## Standard-layout jobs against T052h (same)
- compare_t052h.py / compare_t052h.log: all 7 standard-layout reports (file jobs 1 to 4, web jobs 1 to 3) match T052h's in every field except Job and Start time, the two fields T052h's own comparison left out. Later jobs in the log are layout jobs; they differ by design.
- data-15, data-50, data-cryo2, data-bottle100, data-bottle250 and engine.js are byte-identical to T052h's demo.

## Files
- Committed: command.txt, env.txt, precheck.py, precheck.log, postcheck.log, build.log, check.log, check.start, check.end, compare_t052h.py, compare_t052h.log, report.md, demo/, browser/summary.json, the 12 job .csv files, browser_png_sha256.txt.
- Not committed: 89 browser screenshots (8422244 bytes), in benchmark/runs/20261219-1224-T052j/browser. SHA-256 per file in browser_png_sha256.txt (its SHA-256: 8e3407e81d25285b121ea873838d34ed7f03c32922164e8662f2550bda659bbc).
