# T054: the demo without the Layout screen

- Task: T054 (docs/tasks/T054-demo-no-layout.md). Date: 22 Dec 2026, 03:34. Commit: main 69aecf4 (69aecf4). Coordinator, .worktrees/coord, branch coord/T054.
- **Outcome: PASS.** Evidence type: offline build and browser check of recorded libraries; no new simulation.

## Build (pass)
- `demo built in .../demo: 15 files, 2.91 MB` — as expected. No `data-layouts.js`, no `data-*--*.js` (no file with "layout" in demo/).
- Files: app.css app.js data-15.js data-50.js data-bottle100.js data-bottle250.js data-cell.js data-cryo2.js demo-manifest.json demo.js engine.js index.html report-css.js robot-model-licence.txt style.css.
- Libraries: benchmark/runs/20261211-1051-T035-demo/library and coord-b .../20261215-2010-T045/library-items (read only).

## Browser check (pass)
- all_pass true; size 2.91 MB (limit 20), manifest ok. Wall 203.5 s.
- file (1440x900, 52 taps) and web (390x844, 32 taps): all 18 items pass, problems none: ran fit taps targets job_screen check live view pause stop swap report downloads local words items hook layout.
- Layout items: the walk ran no layout screens (has_layouts false); no `layout_lists`/`layout_jobs`/`layout_jobs_skipped` notes in summary.json. Screenshots 21 (file) and 14 (web), none of the Layout screen.
- Layout button: the check has no explicit "button absent" assertion; I looked at browser/file/02-job-15.png: the Job screen has no Layout button.

## Standard-layout jobs against T052j (same)
- compare_t052j.log: all 7 jobs (file 1-4, web 1-3) match T052j's first 7 jobs line for line in every field except Job and Start (s). T052j's further jobs (3 file, 2 web) were layout jobs, absent here by design.

## Committed
command.txt, env.txt, build.log, check.log, compare_t052j.py/.log, report.md, demo/, browser/summary.json, the 7 job .csv files, browser_png_sha256.txt (35 PNGs, 3.4 MB in browser/, not committed).
