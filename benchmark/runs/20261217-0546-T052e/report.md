# T052e report (Coordinator B)

- Task: T052e (docs/tasks/T052-demo-layouts.md, section "T052e"; protocol benchmark/protocols/T052-protocol.md, Addendum 4)
- Run directory: benchmark/runs/20261217-0546-T052e
- Folder / branch: .worktrees/coord-b, coord/T052e from main 64daf98 (check summary: dirty false)
- Input: T052c's recording benchmark/runs/20261216-2150-T052c/layouts, read only. `git status --short` of it was **empty** before and after.
- Dates: 17 Dec 2026; build 05:46, browser check 05:47:21 to 05:53:16. Only this one browser check ran on the Mac.
- **Outcome: PASS** on all registered checks, with one procedure deviation (below).

## Procedure deviation: memory at the check start
The task says to start the browser check only if free memory is at least 30 %. Free memory was 27 % at env.txt (05:46:37), 64 % right after the build, and **24 % when the check started** (05:47:21, logged in check_run_out.txt). I read the 64 % and started the check without a fresh reading at launch, so it started below the 30 % rule. The check ran to the end without a problem and every check passed. Not rerun, as the task says.

## Build
Summary line: `demo built in .../demo: 22 files, 3.21 MB`. The per-lane summary is identical to T052d's (only the path differs): all lanes have the same states, edges, body_deg_before_correction (largest bottle100@layout-2L1 88.49, limit 90) and descend_turns_differ (bottle100@layout-1L1 ["B1/-1>B2"], bottle250@layout-2L1 ["A1/0>A2", "A2/-1>A3"]).
- Size by the check: 3,226,902 bytes (3.23 MB; T052d 3,226,737, +165 bytes); limit 20 MB, manifest ok, no mismatch, no unlisted file. Growth over the article demo (T045, 2,870,869 bytes): +356,033 bytes (+12.4 %).
- **Files differing from T052d's demo: app.css and demo-manifest.json only** (as expected). The other 20 files are byte-identical (cmp).
- demo-manifest.json SHA-256: 34cdb00c85d6f7dd0b292469b0afd96bf2e0c8f5b78c8d33631ba492e9b3b183

## Browser check
- file session (1440x900): all 18 checks pass, **report: pass**; problems none; 110 taps.
- web session (390x844): all 18 checks pass, **report: pass**; problems none; 61 taps.
- Same check names and results as T052d; "all pass: True".
- Layout jobs: file: Random layout 1 cryo2 (12 moved), Random layout 2 bottle250 (6 moved); web: Random layout 1 bottle100 (6 moved).

## Jobs compared with T052d (all columns except Job id and Start time)
- 9 of 10 reports identical (file: 50 mL, cryovial, 250 mL bottle, layout cryovial, layout 250 mL bottle; web: all 4).
- file 15 mL stop job: stopped after line 3 here (line 4 B5 not moved), after line 4 in T052d; the same as T045. The stop is a timed click; the stop check passes.

## Files
- Committed: command.txt, env.txt, build.log, check.log, check_run_out.txt, report.md, demo/ (22 files), browser/summary.json, browser/*/downloads/*.csv, browser_png_sha256.txt.
- Not committed: 68 browser screenshots (6.8M). Per-file SHA-256 in browser_png_sha256.txt (its SHA-256: d6d611fd3b8dc858d717c4e734b0b1c28eb2841dea59a3714bfd9405f96483ea).
