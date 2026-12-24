# T052g report (Coordinator B)

- Task: T052g (docs/tasks/T052-demo-layouts.md, section "T052g"; protocol Addendum 6)
- Run directory: benchmark/runs/20261217-0629-T052g
- Folder / branch: .worktrees/coord-b, coord/T052g from main ddea48c (check summary: dirty false)
- Input: benchmark/runs/20261216-2150-T052c/layouts, read only; `git status --short` empty before and after.
- Dates: 17 Dec 2026; build 06:29, browser check 06:34:12 to 06:40:04. Only this one browser check ran.
- **Outcome: PASS.**

## Free memory (memory_gate.log)
- Immediately before the build: 23 % (06:29:02; the build has no gate).
- Before the browser check: read every 30 s from 06:29:40 (24 %); the check started at 06:34:12 at **30 %**, with no other browser check running.

## Build
- `demo built in .../demo: 22 files, 3.22 MB`; per-lane summary identical to T052e's apart from path and size (largest body_deg_before_correction 88.49, bottle100@layout-2L1, limit 90).
- Files differing from T052e's demo: **app.css and demo-manifest.json only**; the other 20 are byte-identical.
- Size by the check: 3,227,756 bytes (3.23 MB, +854 vs T052e), limit 20 MB, manifest ok, no mismatch, no unlisted file. Growth over the article demo (T045, 2,870,869): +356,887 bytes (+12.4 %).
- demo-manifest.json SHA-256: e8e53cdb54db5a5e8f754167f5d39ff326b754635da4c714a7e49086d4de9acf

## Browser check
- file (1440x900) and web (390x844): all 18 checks pass, problems none (110 and 61 taps); "all pass: True". Same check results as T052e.
- report_contrast (min, limit 4.5): file 6 measurements light 17.92 / dark 14.11; web 4 measurements light 17.92 / dark 14.11.
- dialog_contrast (Paused dialog, limit 4.5): file 2 measurements light 11.97 / dark 14.11; web: not recorded (no entry in the web session's notes; its pause check passes).

### contrast_scan (limit 3.0)
| session | screen | scans per display | texts light / dark | low |
|---|---|---|---|---|
| file | job | 4 | 241 / 241 | 0 |
| file | check | 6 | 357 / 357 | 0 |
| file | live | 5 | 318 / 318 | 0 |
| file | paused | 2 | 138 / 138 | 0 |
| file | layout | 2 | 128 / 128 | 0 |
| file | report | 6 | 653 / 653 | 0 |
| web | job | 3 | 176 / 176 | 0 |
| web | check | 4 | 225 / 225 | 0 |
| web | live | 2 | 123 / 123 | 0 |
| web | layout | 1 | 64 / 64 | 0 |
| web | report | 4 | 406 / 406 | 0 |

Totals: file 50 scans, 3,670 texts, 0 low; web 28 scans, 1,988 texts, 0 low. The web session has no paused-screen scan.

## Jobs compared with T052e (all columns except Job id and Start time)
All 10 reports identical (file 6, web 4), including the 15 mL stop job. Layout jobs: file Random layout 1 cryo2 (12 moved), Random layout 2 bottle250 (6 moved); web Random layout 1 bottle100 (6 moved).

## Files
- Committed: command.txt, env.txt, build.log, check.log, check_run_out.txt, memory_gate.log, report.md, demo/ (22 files), browser/summary.json, browser/*/downloads/*.csv, browser_png_sha256.txt.
- Not committed: 68 browser screenshots (6.9M). SHA-256 per file in browser_png_sha256.txt (its SHA-256: 5f7a072a37022645e5929a99b480d6c5ea85b107b746d346709d5849b0fb56b2).
