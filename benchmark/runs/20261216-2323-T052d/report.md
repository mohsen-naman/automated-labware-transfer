# T052d report (Coordinator B)

- Task: T052d (docs/tasks/T052-demo-layouts.md, section "T052d"; protocol benchmark/protocols/T052-protocol.md, Addendum 3)
- Run directory: benchmark/runs/20261216-2323-T052d
- Folder / branch: .worktrees/coord-b, coord/T052d from main 809d4ae (check summary: dirty false)
- Input: T052c's recording benchmark/runs/20261216-2150-T052c/layouts, read only. `git status --short` of it was **empty** before the build and after it.
- Dates: 16 Dec 2026; build 23:23, browser check 23:23:35 to 23:29:22 (free memory 44 % at the check start, at least 30 % required)
- **Outcome: PASS.** Build passed; browser check "all pass: True" in both sessions.

## Accepted layouts and refusals (from T052c, not re-recorded)
- Random layout 1: "Vials back and front right, 100 mL front and right, 250 mL back left and front left"
- Random layout 2: "Vials back right and back, 100 mL right and left, 250 mL front left and back left"
- One draw refused (bottle100 "No safe path ..."). The 3 refused cases (Too close, Out of reach, Off the spots) pass with texts identical to T049b's. See benchmark/runs/20261216-2150-T052c/report.md.
- Libraries (T052c): library_log empty for both; states 13/7/7, edges 23/11/11 (cryo2/b100/b250) for each layout.

## Build
Summary line (build.log): `demo built in .../demo: 22 files, 3.21 MB`. The build was not refused.

body_deg_before_correction per lane (limit 90):

| lane | states | edges | body deg | descend_turns_differ |
|---|---|---|---|---|
| 15L1 / 15L2 | 53 / 106 | 618 / 1316 | 46.62 / 48.84 | [] |
| 50L1 / 50L2 | 21 / 40 | 106 / 251 | 3.43 / 3.42 | [] |
| cryo2L1 / L2 | 20 / 38 | 111 / 239 | 2.75 / 3.17 | [] |
| bottle100L1 / L2 | 9 / 16 | 22 / 53 | 1.18 / 0.91 | [] |
| bottle250L1 / L2 | 10 / 18 | 24 / 59 | 0.92 / 1.06 | [] |
| cryo2@layout-1L1 | 13 | 23 | 2.67 | [] |
| bottle100@layout-1L1 | 7 | 11 | 0.91 | ["B1/-1>B2"] |
| bottle250@layout-1L1 | 7 | 11 | 0.27 | [] |
| cryo2@layout-2L1 | 13 | 23 | 1.87 | [] |
| **bottle100@layout-2L1** | 7 | 11 | **88.49** | [] |
| bottle250@layout-2L1 | 7 | 11 | 0.33 | ["A1/0>A2", "A2/-1>A3"] |

Note: bottle100@layout-2L1 needs 88.49 degrees, 1.51 below the 90-degree limit.

- Size: 3.21 MB at build; 3,226,737 bytes (3.23 MB) by the check (limit 20 MB, manifest ok, no mismatch, no unlisted file). Growth over the current article demo (T045, 2,870,869 bytes): +355,868 bytes (+12.4 %).
- Against T045's demo: data-15, data-50, data-cryo2, data-bottle100, data-bottle250, engine.js, style.css, report-css.js and the licence are byte-identical. Changed: app.css, app.js, demo.js, index.html, view3d.js, data-cell.js, demo-manifest.json. New: 6 layout lane files and data-layouts.js.
- demo-manifest.json SHA-256: b92d06ca2582d2449b027cafa8c81c590829b2cb7450bdf3cb96973cc5e0c476

## Browser check (check.log)
- file session (1440x900): ran, fit, taps, targets, job_screen, check, live, view, pause, stop, swap, report, downloads, local, words, items, hook, layout: all pass; problems none; 110 taps.
- web session (390x844): the same 18 checks all pass; problems none; 61 taps.
- Compared with T045: the same 17 checks plus the new "layout" check; none changed.
- Layout jobs run: file: Random layout 1 cryo2 (12 moved), Random layout 2 bottle250 (6 moved, 3 lines "not seated: picked up and placed again", M1-M3, all ended seated); web: Random layout 1 bottle100 (6 moved).
- Layout screen screenshots: standard, random layout 1, random layout 2, too close, out of reach, off the spots, unrecorded, job with layout (both sessions).

## Standard-layout jobs vs the current demo's check (T045)
Compared on every column except Job id and Start time:
- file: 50 mL (24 lines), 2 mL cryovial (4), 250 mL bottle (12): identical; start times shift by -1.3 to +1.4 s.
- file 15 mL stop job (6 lines): different. In T045 the job was stopped after line 3 (lines 4-6 not moved); here after line 4 (line 4 moved, 4.8 s, lines 5-6 not moved). The stop is a timed click in the browser; the stop check passes in both.
- web: 50 mL (4), 15 mL (24), 100 mL bottle (6, 2 moved / 4 not moved): identical apart from job id and start.

## Files
- Committed: command.txt, env.txt, build.log, check.log, check_run_out.txt, report.md, demo/ (22 files, as T045 committed its demo), browser/summary.json, browser/*/downloads/*.csv, browser_png_sha256.txt.
- Not committed: 68 browser screenshots (browser/**/*.png, 6.8 MB). Per-file SHA-256 in browser_png_sha256.txt (that list's SHA-256: cabb50d737661b8f21d562552bc2b174ac342dee884a9609791bf656f4c4399d).
