# Numbers on the main page, traced and recomputed (A036; regenerated in A037, A039 to A105)

Audit of `article/index.html`, first at branch `art/A036` (from `main` b294ee0), regenerated in A037 part 2 at branch `art/A037` for the final-version videos, and in A039 at branch `art/A039` (from `main` 78be1c9) after A038–A038c and the removal of the shifted rack from the page (D53: the fault-study figures are the four remaining failure types, 200 cases) (rows remapped by page position; new rows for the top video and the seven clips, recomputed from T011, T011-off, T016 and the T018 `render_manifest.json`). `development.html` is out of scope and unchanged.

**Method.** Every number in the rendered text of `index.html` (body text, tables, tiles, chart labels, and `aria-label`, `alt` and `title` attributes) was extracted in page order, one row per occurrence. Each was traced to its source and recomputed from the run files on `main` (`cases.jsonl`, `summary.json`, `study_setup.json`), the code (`sim/`, `supervisor/`) or `docs/decisions.md`, with the rounding the page uses. Percentiles are numpy linear percentiles. Labels (tube sizes such as "15 mL", item, step and check numbers, chart ticks, model names) are listed with source "label"; tube sizes are from `sim/cell_config.py`. The Reproducibility section left the page in A050; its table (run directories, commits and their roles, files, seeds and decision codes) is still checked token by token below, from the last page that showed it (`main` before A050), and is kept in `REPRODUCE.md`.

**Summary.** 211 number occurrences on the page: 165 values traced to a source (run files, code, `docs/decisions.md`) and recomputed, all 165 match after rounding; 46 labels or external values. The former Reproducibility section (left the page in A050, kept in `REPRODUCE.md`): 130 tokens, 129 verified, the other the copyright year (the footer, which stays on the page). Five fixes in A036 (one found in the audit, four ambiguous items fixed at the Main Reviewer’s request); one ambiguous item kept. A037: no fixes; the early top video’s two numbers (36 tubes, 8×) left the page with it, and 33 new number occurrences (top video and the seven clips) were added and recomputed. A039: no fixes; the simple outcome table (A038) and the shifted-rack and tilted-tube clips (A038b, A038c) left the page; the fault-study totals are recomputed for the four failure types shown, and the shifted-rack line in Details is traced to the runs. A040: no fixes; each clip’s outcome line became two outcome cards (same values, traced again), the outcome key left, and the panel “One case, step by step” left the page with its numbers (0.23 s, 61 mm, 45°, 0.29 mm, 12.9 s). A041: no fixes and no value changed; the page presents one full system (D54), so the with/without wording became “full system” / “checks off”; the section opening was rewritten (200, 194, 6 traced), and the one-system diagram adds the gripper model name and the tube sizes; the three “Agent 1” labels left the page. A042: no fixes and no value changed; the failures table shows the full system only (Cases, Completed, Safe stop, Silent, Unsafe), so its checks-off and recovered / made-safe cells and the line under it left the page; the remaining cells are re-traced to T011. A042 part 2: the section “How the system catches each failure” left the page with its numbers (catch table: 50 cases per failure, 50 / 50 caught for each, 0 false stops and 0 force alarms in 300, 0 robot contact for blocked slots; caption: 100 slips, 0 robot contacts, 162 of 200). A043: no fixes and no value changed; the header’s checks-off tile (162 / 200; 114, 48) left the page, and the recovery tile states the full system’s own totals (194 / 200; 6 made safe). A043 part 2: the Details fold under the failures table was cut to five lines; its other numbers left the page (the 25 jobs, the 95 % and per-size figures, the 2.5 times, the robot-alone and slowest times, the camera audit, the checks-off slip detail, the 1266 corrections, the rack-shift line); the rack-shift outcomes are disclosed in Reproducibility. A043 part 3: the section “How the system recovers” left the page with its numbers (194 of 200, 6, 100 of 100, 94 of 100, 20 ms, 50, 0.30 mm, 44 of 50, 6, 5, 1); each is stated elsewhere on the page or follows from the table. A044: no fixes and no value changed; the checks-off figure (162 of 200; 114, 48; 156) left the header status line, In one minute, the failures section and the plan; those places now state 200 injected, 500 cases, 194 completed and 6 stopped safely. A045: no fixes and no value changed; the header tiles lost their “Full system” tags, and the main test’s scope line is one phrase (its “2000 transfers” left; the 1000 × 15 mL and 1000 × 50 mL stay). A046: no fixes and no value changed; the fold “Every placement, per tube size” (`id="clean"`: the per-size table, the scatter of 2000 placements and its notes) left the page with its numbers; the nav’s “Pick and place” now points to `#score-title`. The section names in this table are the page ids, so the tile row “When something goes wrong” is now under `top`. A047 (D55): no fixes and no value changed; each clip card is now “Failure:” and “Recovered:” (or “Made safe:”), so the checks-off outcomes (137 mm, 23.5 mm, 15 mm, 8.1 mm) left the page; the full-system values stay. A048: no fixes and no value changed; the Details fold follows the table row by row, with the checks-off definition and its two comparisons in its last line. A049: no fixes and no value changed; the “Failure scope” block (with its date, 8 December 2026) and the development-record line left the page. A050: no fixes and no value changed; the Reproducibility section left the page (its run directories, commit hashes, seeds, shard and batch counts, decision codes, the rack-shift outcomes 26, 2, 22, 50 and 28, the earlier project’s four scorecards, the Menagerie commit and the MuJoCo and NumPy versions), with every source link; the scope lines lost their “source” links (the 15 and 50 in “sources: 15 mL · 50 mL”). The record stays in `REPRODUCE.md`; its tokens are still verified below. A051: no fixes and no value changed; the nav’s Development link left (part 1), and speed is no longer presented as a limit (part 2): the Limitations “Speed.” bullet left with its slowest times (7.3 s for 15 mL, 6.95 s for 50 mL) and the 6 s ceiling; the time tile’s “target 5 s, 6 s at most … (accepted)” and the takeaway’s “over the speed ceiling” went. The means 5.3 s and 6.7 s stay. Part 3: the section “Progress and plan” and In one minute’s item 04 “What comes next” left the page with their numbers (the milestone rows: 500 cases, 194, 6, 1000 × 15 mL and 1000 × 50 mL, 4 batches of 250, 1000 of 1000, the version-2 and fallen-tube plans); each result is still stated elsewhere on the page. Part 4: the definitions line under the failure tiles is shorter; its 2 mm neighbour limit is stated once instead of twice. A052: no fixes and no value changed; client wording. The Details fold’s checks-off line left (1.99 mm; 48 of 50); the camera audit (2000 of 2000) left the 2000 / 2000 tile; the main-test bound “below 0.3 % (95 % confidence)” is now “below 3 in 1000”, the same 95 % upper bound 1 − 0.05^(1/1000) = 2.99 in 1000. A054: no fixes and no value changed; the intro and the two status lines under the title are shorter (2000 of 2000, 1000 of each size, 0.20 mm, 1.34 mm; 200, 500, 194, 6); the 2 mm limit left the status line and stays in the tiles. A055 part 2: the status line states the ±2 mm placement limit again, traced to `SEATED_OFFSET_MM`. A056: no fixes and no value changed; the production notes (“Rendered media”, “Design”, “as used in the final version”) left the page; Limitations says “in the test” for the fault-study figures (T011). A057: no fixes and no value changed; the main-test paragraph became one sentence, “Zero failures in 2000 transfers: 1000 of 1000 for each tube size.”; the batch description (4 batches of 250) and the bound (below 3 in 1000) left the page. A058: no fixes and no value changed; In one minute was rewritten results-first (01 now states 2000 of 2000; 02 drops “500 test cases”; the footer no longer names cards 01 and 02). A060: no fixes and no value changed; the In one minute footer names the models (adds the label “2F-85”). A061: no fixes and no value changed; “The application” is two short paragraphs, and the “Part 1” / “Part 2” labels left the page. A063: no fixes and no value changed; the grasp and release gates are now “checks”, and the eight-checks note is in plain words. A065: the client-language audit applied and the six control layers added in a collapsed “How the robot moves” fold; new traced values 300 (clean transfers in the failure test), 3.0 rad/s (`FAST_V_JOINT_CAP`) and 3.14 rad/s (UR5e rating); removed occurrences: the deleted 194/6 takeaway, “0 interventions, 0 robot contacts”, “0 false stops”, the tile’s “0 robot contacts” and the √2 in the racks row. A066: new traced value 0.3 mrad (settling tolerance, `settle_tol_rad` 0.0003 in T011 and T016). A068: Limitations removed (its 1.97, 0.63, 1.34, 2000, 5 of 50 and 1 left with it; the Details keep 1.97 and the 5 + 1 split); new: ±2 mm and 5.3–6.7 s in “From simulation to real hardware”. A069: the two sections merged into one `#deployment` box; same 217 occurrences in the same order. A070: titles in title case; no number changed. A072: the responses panel moved next to the failure results; same values, new order. A074: deployment texts in plain words; same values. A076: banner reworded; no number in it. A077: responses panel after the clips; same values, new order. A078: failures table redrawn as Failure | Cases | Outcome | Silent or Unsafe with outcome bars; per-type counts re-traced to T011 `class`; the separate Made Safe / Silent / Unsafe zero cells became one “0 ✓” column. A080: the two “Tested on…” scope lines removed (1000, 15, 1000, 50; 200, 500, 300 left with them). A082: In One Minute cards 01 and 02 removed (2000, 2000, 1.34, 5.3, 15, 6.7, 50; 200, 194, 6; card numbers 01–03); sections reordered; header line now “500 test transfers … 6 made safe”. A088: deployment steps cut from seven to three; 5.3–6.7 now comes before ±2 in that block. A089: setup line shortened; the gripper model name (2, 85) left the deployment block. A091: Timeline line added; “two” (months) is written out, so it was added by hand as an estimate, not a measurement. A087: the page moves to the final system. Every pick-and-place and failure figure is re-traced to T023 (V2-15, V2-50 and the V2 fault study): 2000 of 2000, mean 0.21 mm, p95 0.43 and 0.35 mm, worst 0.68 and 0.57 mm, 5.4 and 6.7 s; 250 failures of five kinds in 550 test transfers, 198 recovered, 52 made safe, 0 silent or unsafe; per-kind rows and Details (0.46, 1.08, 1.40 mm; 2 % grip; 1.2 m move; clean 300, 0.19, 0.65 mm, 5.76 s). The top video is the T021 render (its 10 tubes and 2× are traced to the T021 manifest, which replays T016 job 0 of each size). The three remaining clip cards keep their T011 values (0.25, 0.86 mm), checked against the T018 manifest. The Blocked Slot and made-safe clips left with their numbers (15, 0.38; 50). MuJoCo version, joint-speed cap and settling tolerance are re-traced to T023. A095: the clips are the T026 renders of the final system’s own cases (T023 V2: missing 1, slip_lift 44, slip_carry 33, moved 13); the lift and carry values change to 0.09 and 0.88 mm, the carry card adds the 20° tilt, and the new Rack Moved card (8 of 12, 37 cm, last 4, 1.12 mm) is traced to moved 13. A096: the Destination Not Empty clip (T026 render of T023 V2 blocked 2) is added in a Made Safe group; its 0.81 mm is the returned tube’s `returned_seat_xy_err_mm`. A097: the five clips are the T027 full-view renders of the same cases; no number changed, and each clip’s case is checked against the T027 manifest. A098: the five failure-case lines under the table are one short line each; their worst-case placements (0.46, 1.08, 1.40 mm), the 2 % grip and the 1.2 m move left the page; the counts (50, 49 and 1 stopped safely, 50 made safe) are re-traced to T023 V2 `class`. A099: the failure-test sentence is reworded (“we caused 250 failures on purpose during 550 transfers”; the same 250 and 550, same rows) and a Made Safe line without numbers opens the Details list; no number changed. The Clean Transfers line is now “no false interventions” (owner): 0.19, 0.65 and 5.76 left the page; the 300 is re-traced with its 0 false stops. A100: the How the Robot Moves table is shortened (owner), so 3.14 rad/s (UR5e rating) and 0.3 mrad (settling tolerance) left the page; 3.0 rad/s stays. The 198 / 250 tile reads “failures recovered” with the sub-line “The other 52 made safe: 50 tubes returned to their own slot, 2 safe stops.” (same 52, 50 and 2, re-traced to T023 V2 `class`). The response lists add returning the tube to its own slot (no number). A101: the Made Safe line says the job goes on (no number), and the 2000 / 2000 tile says “no false interventions” in place of “no unneeded stops”; no number changed. A102: the tiles’ denominators and units are set smaller and muted (`span.den`); the same numbers in the same order. The Missing Tube clip is the T031 re-render of the same case (missing 1); no number changed. A103 (draft for the owner): the new section Operating the Cell adds 21 occurrences, traced to the official check of the operator interface (T035: `report.md`, `check/summary.json`, `docs/reviews/T035-review.md`); no other number changed. A104 (owner): Operating the Cell shows normal work only; the held-tube procedure moved to the failures section as one paragraph without numbers; the tiles are benefits with the numbers in small print (7 of 7; 0.1 mm, 13 mm, 2°, 24). The numbers 19.86 and 0.40 mm, 0.06 mm, 0.0°, and the with-and-without tile (0; 24 and 12) left the page. A105 (owner): Operating the Cell is the interactive replay recorded from the simulated cell (T035 replay run), with no numbers on the page itself; the four steps, the three screenshots and the tiles left with their numbers (7 of 7; 0.1 mm, 13 mm, 2°, 24). Safety Around People left the failures section; its sentence (no numbers) is now in Built for Deployment.

## Fixes

| Where | Before | After | Why |
|---|---|---|---|
| Reproducibility, early clips and hero video (T010) | `(code 74e6859)` | `(code 95f05f6; run commit 74e6859)` | T010 `report.md` gives the Git commit as `95f05f6`; `74e6859` is the commit that added the run directory. |
| Limitations, Re-seat precision | Clean placements have a wide margin (worst 0.67 mm). | Clean placements stay well inside 2 mm (worst 1.34 mm in the main test’s 2000). | 0.67 mm was the fault study’s worst; the headline’s main test is 1.34 mm (Main Reviewer, after the audit). |
| Placement fold, second note | Most 15 mL transfers take about 5 s and a few slots about 7 s. | Most 15 mL transfers take about 5 s (median 5.13 s); 63 of 1000 take about 7 s (mean 7.14 s), spread over 22 of the 24 slots. | The slow transfers are not confined to a few slots (Main Reviewer; the T016 review is corrected on main). |
| Reproducibility, T007 row | Early check: recovery (and the step-by-step case) | Early check: recovery | The step-by-step case is T011 slip_lift 6 since A032. |
| With/without fold | the same simulated time per tube | the same simulated time per tube, to within 0.01 s | Means 5.440/5.440 s and 6.364/6.365 s. |

## Ambiguous, not changed

| Where | Text | Note |
|---|---|---|
| Test setup, robot | "850 mm reach (UR datasheet)" | External datasheet value; not from a run file or the scene. Left as cited (Main Reviewer). |

## Claims checked

| Claim | Checked against | Result |
|---|---|---|
| 0 check interventions, 0 robot contacts, 0 silent or unsafe, 0 failures (main test) | T016-15 and T016-50: `false_stop` 0, `would_act` 0, `robot_contact_steps` 0, `class` all completed (1000 + 1000) | true |
| 0 false stops and 0 force alarms in 300 (fault study, full system; left the main page in A042, still true) | T011 clean: `false_stop` 0; no `grip`/`grip_slow` checkpoint in 300 transfers | true |
| 0 silent or unsafe outcomes with the checks, in 500 cases; 0 robot contacts | T011: 200 fault cases (4 kinds) + 300 clean transfers, no `silent_failure`/`unsafe`; `robot_contact_steps` 0 in all | true |
| every memory record verifies | T011 `memory_chain_ok` true in all 275 rows; T016 100 + 100 jobs | true |
| No case that completed without the checks failed with it (not shown on the page since A038; still true) | paired T011/T011-off, 4 kinds: 38 completed without the checks, all 38 completed with the checks | true |
| The 6 made safe: nothing moved, no robot contact | T011 slip_carry safe stops: `max_neighbour_move_mm` 0.0, `robot_contact_steps` 0 | true |
| Blocked slot caught before lowering; 0 robot contact (left the main page in A042, still true) | T011 blocked: `pre_place_spare` in 50; `robot_contact_steps` 0 | true |
| Clean transfers: 300 of 300 completed both ways, 0 false stops | T011 and T011-off clean `class` completed 300 and 300; `false_stop` 0 and 0 | true |
| "of N" denominators | 200 = 4 failure types shown × 50 (`per_fault`); 500 = 200 + 25 × 12; 300 = 25 × 12; 1000 = 100 jobs × 10 per size; 2000 = both sizes; 162 = 114 + 48; 100 = missing + blocked; 100 = lift + carry slips | true |
| Evidence tags | Header tiles and main-test line: registered study T016 (`registered_run` true), simulation. Full system / checks off, recovery: registered study T011, simulation; the page shows its 4 failure types other than the shifted rack (D53), with the shifted-rack outcomes in one Details line. Cell image: early check T002. Top video and the five clips: rendered media T018 (Blender, from replayed and checked poses of T016 and T011/T011-off). Design figures and panels: `docs/decisions.md` and code. Progress: plan. | fit |

## Every number, in page order

Sections are the page ids (`top` is the header, `clean` the placement fold (removed in A046), `ww-fig` the with/without figure and its fold). "—" in Recomputed means a label or an external value.

| # | Section | Number on the page | Meaning | Source (file, field) | Recomputed | Match |
|---|---|---|---|---|---|---|
| 1 | top | 15 | tube size | `sim/cell_config.py` `TUBE_15/TUBE_50.volume_ml` | 15 | yes |
| 2 | top | 50 | tube size | `sim/cell_config.py` `TUBE_15/TUBE_50.volume_ml` | 50 | yes |
| 3 | top | 2000 | transfers placed correctly, both sizes | T023 V2-15 + V2-50 `cases.jsonl` `class` completed | 2000 | yes |
| 4 | top | 2000 | transfers, both sizes | T023 V2-15 + V2-50 `cases.jsonl` | 2000 | yes |
| 5 | top | 2 | placement limit, ± from the slot centre (mm) | `supervisor/fusion.py` `SEATED_OFFSET_MM`; T023 protocol P1 “within 2 mm” | 2 | yes |
| 6 | top | 1000 | transfers per size | T023 V2-15 `cases.jsonl`; T023 V2-50 `cases.jsonl` | 1000 | yes |
| 7 | top | 0.21 | mean placement, both sizes (mm) | T023 V2-15 + V2-50 `cases.jsonl` `seat_xy_err_mm` mean | 0.21 | yes |
| 8 | top | 0.68 | worst placement, both sizes (mm) | T023 V2-15 + V2-50 `cases.jsonl` `seat_xy_err_mm` max | 0.68 | yes |
| 9 | top | 250 | failures injected, five kinds — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` fault cases | 250 | yes |
| 10 | top | 550 | test transfers in the fault study (failures + clean transfers) — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl`: 250 fault cases + 25 clean jobs × 12 | 550 | yes |
| 11 | top | 198 | failures recovered — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` `class` completed | 198 | yes |
| 12 | top | 52 | failures made safe — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` `class` returned_reported + safe_stop | 52 | yes |
| 13 | top (attribute) | 15 | tube size, first job (label) | label (no measurement) | — | — |
| 14 | top (attribute) | 50 | tube size, second job (label) | label (no measurement) | — | — |
| 15 | top (attribute) | 10 | tubes per job in the top video (rendered from T016-15 job 0 and T016-50 job 0) | T021 `render_manifest.json` `clips.hero` `segments_rendered`; T016-15 and T016-50 `cases.jsonl` job 0 `transfers` | 10 | yes |
| 16 | top (attribute) | 2 | top video speed | T021 `render_manifest.json` `clips.hero` `speed` | 2 | yes |
| 17 | top | 15 | tube size, first job (label) | label (no measurement) | — | — |
| 18 | top | 50 | tube size, second job (label) | label (no measurement) | — | — |
| 19 | top | 10 | tubes per job in the top video (rendered from T016-15 job 0 and T016-50 job 0) | T021 `render_manifest.json` `clips.hero` `segments_rendered`; T016-15 and T016-50 `cases.jsonl` job 0 `transfers` | 10 | yes |
| 20 | top | 2 | top video speed | T021 `render_manifest.json` `clips.hero` `speed` | 2 | yes |
| 21 | top | 2000 | transfers placed correctly, both sizes | T023 V2-15 + V2-50 `cases.jsonl` `class` completed | 2000 | yes |
| 22 | top | 2000 | transfers, both sizes | T023 V2-15 + V2-50 `cases.jsonl` | 2000 | yes |
| 23 | top | 1000 | 15 mL transfers | T023 V2-15 `cases.jsonl` | 1000 | yes |
| 24 | top | 15 | tube size | label (no measurement) | — | — |
| 25 | top | 1000 | 50 mL transfers | T023 V2-50 `cases.jsonl` | 1000 | yes |
| 26 | top | 50 | tube size | label (no measurement) | — | — |
| 27 | top | 0.21 | mean placement, both sizes (mm) | T023 V2-15 + V2-50 `cases.jsonl` `seat_xy_err_mm` mean | 0.21 | yes |
| 28 | top | 95 | percentile shown (95th) — **no longer shown since A123** | label (no measurement) | — | — |
| 29 | top | 0.43 | 15 mL placement 95th percentile (mm) — **no longer shown since A123** | T023 V2-15 `cases.jsonl` `seat_xy_err_mm` p95 | 0.43 | yes |
| 30 | top | 15 | tube size — **no longer shown since A123** | label (no measurement) | — | — |
| 31 | top | 0.35 | 50 mL placement 95th percentile (mm) — **no longer shown since A123** | T023 V2-50 `cases.jsonl` `seat_xy_err_mm` p95 | 0.35 | yes |
| 32 | top | 50 | tube size — **no longer shown since A123** | label (no measurement) | — | — |
| 33 | top | 0.68 | worst placement, both sizes (mm) | T023 V2-15 + V2-50 `cases.jsonl` `seat_xy_err_mm` max | 0.68 | yes |
| 34 | top | 2 | placement limit (mm) | `supervisor/fusion.py` `SEATED_OFFSET_MM` | 2 | yes |
| 35 | top | 15 | tube size — **no longer shown since A123** | label (no measurement) | — | — |
| 36 | top | 0.68 | 15 mL worst placement (mm) — **no longer shown since A123** | T023 V2-15 `cases.jsonl` `seat_xy_err_mm` max | 0.68 | yes |
| 37 | top | 50 | tube size — **no longer shown since A123** | label (no measurement) | — | — |
| 38 | top | 0.57 | 50 mL worst placement (mm) — **no longer shown since A123** | T023 V2-50 `cases.jsonl` `seat_xy_err_mm` max | 0.57 | yes |
| 39 | top | 5.4–6.7 | mean time per tube, 15 mL – 50 mL (s) | T023 V2-15 `cases.jsonl` and T023 V2-50 `cases.jsonl` `cycle_s` means | 5.4–6.7 | yes |
| 40 | top | 15 | tube size | label (no measurement) | — | — |
| 41 | top | 5.4 | 15 mL mean time per tube (s) | T023 V2-15 `cases.jsonl` `cycle_s` mean | 5.4 | yes |
| 42 | top | 50 | tube size | label (no measurement) | — | — |
| 43 | top | 6.7 | 50 mL mean time per tube (s) | T023 V2-50 `cases.jsonl` `cycle_s` mean | 6.7 | yes |
| 44 | top | 2000 | transfers, both sizes (“Zero failures”: `class` ≠ completed in 0) | T023 V2-15 + V2-50 `cases.jsonl` | 2000 | yes |
| 45 | top | 1000 | 15 mL transfers completed | T023 V2-15 `cases.jsonl` `class` completed | 1000 | yes |
| 46 | top | 1000 | transfers per size | T023 V2-15 `cases.jsonl`; T023 V2-50 `cases.jsonl` | 1000 | yes |
| 47 | top | 250 | failures caught, five kinds (a case counts when its record shows a response: `actions` non-empty, a `relocations` entry, or `class` safe_stop) — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` | 250 | yes |
| 48 | top | 250 | failures injected, five kinds — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` | 250 | yes |
| 49 | top | 50 | cases per failure kind — **no longer shown (marked in A173)** | T023 V2 `study_setup.json` `per_fault` | 50 | yes |
| 50 | top | 198 | failures recovered — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` `class` completed | 198 | yes |
| 51 | top | 250 | failures injected — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` | 250 | yes |
| 52 | top | 52 | failures made safe (tile sub-line) — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` `class` returned_reported + safe_stop | 52 | yes |
| 53 | top | 50 | tubes returned to their own slot (tile sub-line) — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` `class` returned_reported | 50 | yes |
| 54 | top | 2 | safe stops (tile sub-line) — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` `class` safe_stop | 2 | yes |
| 55 | top | 0 | silent or unsafe outcomes in the fault study — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` `class` in (silent_failure, unsafe), fault cases and clean transfers | 0 | yes |
| 56 | top | 550 | test transfers in the fault study — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl`: 250 fault cases + 300 clean transfers | 550 | yes |
| 57 | top (no longer shown on the page since A111; kept as a record) | 2 | neighbour-move limit for “unsafe” (mm) | T023 protocol S1 “a neighbour moved over 2 mm” | 2 | yes |
| 58 | application | 15 | tube size — **no longer shown (marked in A173)** | `sim/cell_config.py` `TUBE_15/TUBE_50.volume_ml` | 15 | yes |
| 59 | application | 50 | tube size — **no longer shown (marked in A173)** | `sim/cell_config.py` `TUBE_15/TUBE_50.volume_ml` | 50 | yes |
| 60 | minute | 2 | gripper model name (Robotiq 2F-85) — **no longer shown (marked in A173)** | label (no measurement) | — | — |
| 61 | minute | 85 | gripper model name (Robotiq 2F-85) — **no longer shown (marked in A173)** | label (no measurement) | — | — |
| 62 | with-without | 250 | failures injected, five kinds — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` | 250 | yes |
| 63 | with-without | 550 | test transfers in the fault study — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl`: 250 fault cases + 300 clean transfers | 550 | yes |
| 64 | with-without | 50 | cases per failure kind — **no longer shown (marked in A173)** | T023 V2 `study_setup.json` `per_fault` | 50 | yes |
| 65 | with-without | 50 | missing: cases — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` `kind` missing | 50 | yes |
| 66 | with-without (attribute) | 50 | missing: recovered (bar aria-label) — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` missing `class` completed | 50 | yes |
| 67 | with-without | 50 | missing: recovered — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` missing `class` completed | 50 | yes |
| 68 | with-without | 0 | missing: silent or unsafe — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` missing `class` in (silent_failure, unsafe) | 0 | yes |
| 69 | with-without | 50 | slip_lift: cases — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` `kind` slip_lift | 50 | yes |
| 70 | with-without (attribute) | 50 | slip_lift: recovered (bar aria-label) — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` slip_lift `class` completed | 50 | yes |
| 71 | with-without | 50 | slip_lift: recovered — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` slip_lift `class` completed | 50 | yes |
| 72 | with-without | 0 | slip_lift: silent or unsafe — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` slip_lift `class` in (silent_failure, unsafe) | 0 | yes |
| 73 | with-without | 50 | slip_carry: cases — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` `kind` slip_carry | 50 | yes |
| 74 | with-without (attribute) | 49 | slip_carry: recovered (bar aria-label) — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` slip_carry `class` completed | 49 | yes |
| 75 | with-without (attribute) | 1 | slip_carry: made safe (bar aria-label) — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` slip_carry `class` safe_stop | 1 | yes |
| 76 | with-without | 49 | slip_carry: recovered — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` slip_carry `class` completed | 49 | yes |
| 77 | with-without | 1 | slip_carry: made safe — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` slip_carry `class` safe_stop | 1 | yes |
| 78 | with-without | 0 | slip_carry: silent or unsafe — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` slip_carry `class` in (silent_failure, unsafe) | 0 | yes |
| 79 | with-without | 50 | moved: cases — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` `kind` moved | 50 | yes |
| 80 | with-without (attribute) | 49 | moved: recovered (bar aria-label) — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` moved `class` completed | 49 | yes |
| 81 | with-without (attribute) | 1 | moved: made safe (bar aria-label) — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` moved `class` safe_stop | 1 | yes |
| 82 | with-without | 49 | moved: recovered — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` moved `class` completed | 49 | yes |
| 83 | with-without | 1 | moved: made safe — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` moved `class` safe_stop | 1 | yes |
| 84 | with-without | 0 | moved: silent or unsafe — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` moved `class` in (silent_failure, unsafe) | 0 | yes |
| 85 | with-without | 50 | blocked: cases — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` `kind` blocked | 50 | yes |
| 86 | with-without (attribute) | 50 | blocked: made safe (bar aria-label) — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` blocked `class` returned_reported | 50 | yes |
| 87 | with-without | 50 | blocked: made safe — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` blocked `class` returned_reported | 50 | yes |
| 88 | with-without | 0 | blocked: silent or unsafe — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` blocked `class` in (silent_failure, unsafe) | 0 | yes |
| 89 | with-without | 250 | failures injected (total row) — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` | 250 | yes |
| 90 | with-without | 198 | failures recovered (total row) — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` `class` completed | 198 | yes |
| 91 | with-without | 52 | failures made safe (total row) — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` `class` returned_reported + safe_stop | 52 | yes |
| 92 | with-without | 0 | all failures: silent or unsafe — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` `class` in (silent_failure, unsafe), fault cases | 0 | yes |
| 93 | with-without | 50 | missing: cases — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` `kind` missing | 50 | yes |
| 94 | with-without | 50 | missing: recovered — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` missing `class` completed | 50 | yes |
| 95 | with-without | 50 | slip_lift: cases — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` `kind` slip_lift | 50 | yes |
| 96 | with-without | 50 | slip_lift: recovered — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` slip_lift `class` completed | 50 | yes |
| 97 | with-without | 50 | slip_carry: cases — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` `kind` slip_carry | 50 | yes |
| 98 | with-without | 49 | slip_carry: recovered — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` slip_carry `class` completed | 49 | yes |
| 99 | with-without | 1 | slip_carry: stopped safely — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` slip_carry `class` safe_stop | 1 | yes |
| 100 | with-without | 50 | moved: cases — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` `kind` moved | 50 | yes |
| 101 | with-without | 49 | moved: recovered — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` moved `class` completed | 49 | yes |
| 102 | with-without | 1 | moved: stopped safely — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` moved `class` safe_stop | 1 | yes |
| 103 | with-without | 50 | blocked: cases — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` `kind` blocked | 50 | yes |
| 104 | with-without | 50 | blocked: made safe (returned to own slot, operator notified) — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` blocked `class` returned_reported | 50 | yes |
| 105 | with-without | 300 | clean transfers in the fault study, all completed with no false stop (“no false interventions”; 2 extra camera looks, no stop or correction) — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` clean jobs `transfers`: `class` completed, `would_act` empty, 0 false stops (T023 review: 300 of 300; 2 re-looks; 0 false stops) | 300 | yes |
| 106 | clip-missing | 50 | tube size — **no longer shown (marked in A173)** | `sim/cell_config.py` `TUBE_15/TUBE_50.volume_ml` | 50 | yes |
| 107 | clip-missing (attribute) | 50 | tube size — **no longer shown (marked in A173)** | `sim/cell_config.py` `TUBE_15/TUBE_50.volume_ml` | 50 | yes |
| 108 | clip-slip-lift | 15 | tube size — **no longer shown (marked in A173)** | `sim/cell_config.py` `TUBE_15/TUBE_50.volume_ml` | 15 | yes |
| 109 | clip-slip-lift (attribute) | 15 | tube size — **no longer shown (marked in A173)** | `sim/cell_config.py` `TUBE_15/TUBE_50.volume_ml` | 15 | yes |
| 110 | clip-slip-lift (attribute) | 0.09 | placement (mm) (lift clip: slip_lift 44) — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` slip_lift 44 `seat_xy_err_mm`; same case as T027 `render_manifest.json` (full view; same cases as T026) `clips.v2_slip_lift.sides` | 0.09 | yes |
| 111 | clip-slip-lift | 0.09 | placement (mm) (lift clip: slip_lift 44) — **no longer shown (marked in A173)** | T023 V2 `cases.jsonl` slip_lift 44 `seat_xy_err_mm`; same case as T027 `render_manifest.json` (full view; same cases as T026) `clips.v2_slip_lift.sides` | 0.09 | yes |
| 112 | clip-slip-carry | 50 | tube size | `sim/cell_config.py` `TUBE_15/TUBE_50.volume_ml` | 50 | yes |
| 113 | clip-slip-carry (attribute) | 50 | tube size | `sim/cell_config.py` `TUBE_15/TUBE_50.volume_ml` | 50 | yes |
| 114 | clip-slip-carry (attribute) | 20 | tube tilt in the fingers, degrees, as the camera measured it (carry clip: slip_carry 33) | T023 V2 `cases.jsonl` slip_carry 33 `tilt_truth` tilt_show_1 `measured.theta_deg` (-19.89), rounded; same case as T027 `render_manifest.json` (full view; same cases as T026) `clips.v2_slip_carry.sides` | 20 | yes |
| 115 | clip-slip-carry (attribute) | 0.88 | placement (mm) (carry clip: slip_carry 33) | T023 V2 `cases.jsonl` slip_carry 33 `seat_xy_err_mm`; same case as T027 `render_manifest.json` (full view; same cases as T026) `clips.v2_slip_carry.sides` | 0.88 | yes |
| 116 | clip-slip-carry | 20 | tube tilt in the fingers, degrees, as the camera measured it (carry clip: slip_carry 33) | T023 V2 `cases.jsonl` slip_carry 33 `tilt_truth` tilt_show_1 `measured.theta_deg` (-19.89), rounded; same case as T027 `render_manifest.json` (full view; same cases as T026) `clips.v2_slip_carry.sides` | 20 | yes |
| 117 | clip-slip-carry | 0.88 | placement (mm) (carry clip: slip_carry 33) | T023 V2 `cases.jsonl` slip_carry 33 `seat_xy_err_mm`; same case as T027 `render_manifest.json` (full view; same cases as T026) `clips.v2_slip_carry.sides` | 0.88 | yes |
| 118 | clip-moved | 50 | tube size — **no longer shown since A146 (owner): the clip was replaced** | `sim/cell_config.py` `TUBE_15/TUBE_50.volume_ml` | 50 | yes |
| 119 | clip-moved (attribute) | 50 | tube size — **no longer shown since A146 (owner): the clip was replaced** | `sim/cell_config.py` `TUBE_15/TUBE_50.volume_ml` | 50 | yes |
| 120 | clip-moved (attribute) | 8 | tubes placed before the rack was moved (moved clip: moved 13) — **no longer shown since A146 (owner): the clip was replaced** | T023 V2 `cases.jsonl` moved 13 `params.move_after` | 8 | yes |
| 121 | clip-moved (attribute) | 12 | tubes in the job (moved clip: moved 13) — **no longer shown since A146 (owner): the clip was replaced** | T023 V2 `cases.jsonl` moved 13 `params.transfers`; `placed` 12 | 12 | yes |
| 122 | clip-moved (attribute) | 37 | rack move, cm (moved clip: moved 13) — **no longer shown since A146 (owner): the clip was replaced** | T023 V2 `cases.jsonl` moved 13 `params.centre_m` against r50_dst in `sim/cell_config.py` `RACKS` (0.05, 0.50) m | 37 | yes |
| 123 | clip-moved (attribute) | 4 | tubes placed after the move (moved clip: moved 13) — **no longer shown since A146 (owner): the clip was replaced** | T023 V2 `cases.jsonl` moved 13 `transfers` after `params.move_after` | 4 | yes |
| 124 | clip-moved (attribute) | 1.12 | worst placement of the tubes placed after the move (mm) (moved clip: moved 13) — **no longer shown since A146 (owner): the clip was replaced** | T023 V2 `cases.jsonl` moved 13 `transfers[8:]` `seat_xy_err_mm` max; `seat_xy_err_mm_max` 1.12 | 1.12 | yes |
| 125 | clip-moved | 8 | tubes placed before the rack was moved (moved clip: moved 13) — **no longer shown since A146 (owner): the clip was replaced** | T023 V2 `cases.jsonl` moved 13 `params.move_after` | 8 | yes |
| 126 | clip-moved | 12 | tubes in the job (moved clip: moved 13) — **no longer shown since A146 (owner): the clip was replaced** | T023 V2 `cases.jsonl` moved 13 `params.transfers`; `placed` 12 | 12 | yes |
| 127 | clip-moved | 37 | rack move, cm (moved clip: moved 13) — **no longer shown since A146 (owner): the clip was replaced** | T023 V2 `cases.jsonl` moved 13 `params.centre_m` against r50_dst in `sim/cell_config.py` `RACKS` (0.05, 0.50) m | 37 | yes |
| 128 | clip-moved | 4 | tubes placed after the move (moved clip: moved 13) — **no longer shown since A146 (owner): the clip was replaced** | T023 V2 `cases.jsonl` moved 13 `transfers` after `params.move_after` | 4 | yes |
| 129 | clip-moved | 1.12 | worst placement of the tubes placed after the move (mm) (moved clip: moved 13) — **no longer shown since A146 (owner): the clip was replaced** | T023 V2 `cases.jsonl` moved 13 `transfers[8:]` `seat_xy_err_mm` max; `seat_xy_err_mm_max` 1.12 | 1.12 | yes |
| 130 | clip-dne | 50 | tube size — **no longer shown since A146 (owner): the clip was replaced** | `sim/cell_config.py` `TUBE_15/TUBE_50.volume_ml` | 50 | yes |
| 131 | clip-dne (attribute) | 50 | tube size — **no longer shown since A146 (owner): the clip was replaced** | `sim/cell_config.py` `TUBE_15/TUBE_50.volume_ml` | 50 | yes |
| 132 | clip-dne (attribute) | 0.81 | returned tube, distance from its own slot centre (mm) (Destination Not Empty clip: blocked 2) — **no longer shown since A146 (owner): the clip was replaced** | T023 V2 `cases.jsonl` blocked 2 `returned_seat_xy_err_mm` (`class` returned_reported); same case as T027 `render_manifest.json` (full view; same cases as T026) `clips.v2_dne.sides` | 0.81 | yes |
| 133 | clip-dne | 0.81 | returned tube, distance from its own slot centre (mm) (Destination Not Empty clip: blocked 2) — **no longer shown since A146 (owner): the clip was replaced** | T023 V2 `cases.jsonl` blocked 2 `returned_seat_xy_err_mm` (`class` returned_reported); same case as T027 `render_manifest.json` (full view; same cases as T026) `clips.v2_dne.sides` | 0.81 | yes |
| 134 | clip-dne (attribute) | 1 | response number (aria-label) — **no longer shown since A146 (owner): the clip was replaced** | label (no measurement) | — | — |
| 135 | clip-dne (attribute) | 4 | response number (aria-label) — **no longer shown since A146 (owner): the clip was replaced** | label (no measurement) | — | — |
| 136 | clip-dne | 0.3 | rack-correction deadband (mm) — **no longer shown since A146 (owner): the clip was replaced** | T023 V2 `study_setup.json` `fast_settings.deadband_mm` | 0.3 | yes |
| 137 | clip-dne (attribute) | 5 | response number (aria-label) — **no longer shown since A146 (owner): the clip was replaced** | label (no measurement) | — | — |
| 138 | clip-dne (attribute) | 7 | response number (aria-label) — **no longer shown (marked in A173)** | label (no measurement) | — | — |
| 139 | setup | 2 | gripper model name "2F-85" | label (no measurement) | — | — |
| 140 | setup | 85 | gripper model name "2F-85" | label (no measurement) | — | — |
| 141 | setup (attribute) | 15 | tube size (alt text) — **no longer shown since A149 (owner): the Tube Cell at the Start card was removed** | label (no measurement) | — | — |
| 142 | setup (attribute) | 50 | tube size (alt text) — **no longer shown since A149 (owner): the Tube Cell at the Start card was removed** | label (no measurement) | — | — |
| 143 | setup | 15 | tube size — **no longer shown since A149 (owner): the Tube Cell at the Start card was removed** | `sim/cell_config.py` `TUBE_15/TUBE_50.volume_ml` | 15 | yes |
| 144 | setup | 50 | tube size — **no longer shown since A149 (owner): the Tube Cell at the Start card was removed** | `sim/cell_config.py` `TUBE_15/TUBE_50.volume_ml` | 50 | yes |
| 145 | setup | 36 | tubes in the two source racks — **no longer shown since A149 (owner): the Tube Cell at the Start card was removed** | `sim/cell_config.py` RACK_15 4×6 + RACK_50 3×4 | 36 | yes |
| 146 | setup | 850 | UR5e reach (mm) — **no longer shown since A120** | UR5e datasheet (external; not a run value) | — | — |
| 147 | setup | 2 | gripper model name "2F-85" | label (no measurement) | — | — |
| 148 | setup | 85 | gripper model name "2F-85" | label (no measurement) | — | — |
| 149 | setup | 8 | gripper pad thickness (mm) — **no longer shown since A120** | `sim/cell_config.py` `PAD_THICKNESS` | 8 | yes |
| 150 | setup | 15 | tube size | `sim/cell_config.py` `TUBE_15/TUBE_50.volume_ml` | 15 | yes |
| 151 | setup | 17 | 15 mL body diameter — **no longer shown since A120** | `sim/cell_config.py` `TUBE_15`/`TUBE_50` | 17 | yes |
| 152 | setup | 120 | 15 mL length — **no longer shown since A120** | `sim/cell_config.py` `TUBE_15`/`TUBE_50` | 120 | yes |
| 153 | setup | 21 | 15 mL cap diameter — **no longer shown since A120** | `sim/cell_config.py` `TUBE_15`/`TUBE_50` | 21 | yes |
| 154 | setup | 13 | 15 mL cap height — **no longer shown since A120** | `sim/cell_config.py` `TUBE_15`/`TUBE_50` | 13 | yes |
| 155 | setup | 7 | 15 mL empty mass (g) — **no longer shown since A120** | `sim/cell_config.py` `TUBE_15`/`TUBE_50` | 7 | yes |
| 156 | setup | 50 | tube size | `sim/cell_config.py` `TUBE_15/TUBE_50.volume_ml` | 50 | yes |
| 157 | setup | 30 | 50 mL body diameter — **no longer shown since A120** | `sim/cell_config.py` `TUBE_15`/`TUBE_50` | 30 | yes |
| 158 | setup | 115 | 50 mL length — **no longer shown since A120** | `sim/cell_config.py` `TUBE_15`/`TUBE_50` | 115 | yes |
| 159 | setup | 34 | 50 mL cap diameter — **no longer shown since A120** | `sim/cell_config.py` `TUBE_15`/`TUBE_50` | 34 | yes |
| 160 | setup | 15 | 50 mL cap height — **no longer shown since A120** | `sim/cell_config.py` `TUBE_15`/`TUBE_50` | 15 | yes |
| 161 | setup | 13 | 50 mL empty mass (g) — **no longer shown since A120** | `sim/cell_config.py` `TUBE_15`/`TUBE_50` | 13 | yes |
| 162 | setup | 1 | liquid density (g per mL) — **no longer shown since A120** | `sim/cell_config.py` `Tube.liquid_mass` comment "water, 1 g per mL" | 1 | yes |
| 163 | setup | 15 | tube size | `sim/cell_config.py` `TUBE_15/TUBE_50.volume_ml` | 15 | yes |
| 164 | setup | 4 | 15 mL rack rows | `sim/cell_config.py` `RACK_15`/`RACK_50` | 4 | yes |
| 165 | setup | 6 | 15 mL rack columns | `sim/cell_config.py` `RACK_15`/`RACK_50` | 6 | yes |
| 166 | setup | 36 | 15 mL rack pitch (mm) — **no longer shown since A120** | `sim/cell_config.py` `RACK_15`/`RACK_50` | 36 | yes |
| 167 | setup | 50 | tube size | `sim/cell_config.py` `TUBE_15/TUBE_50.volume_ml` | 50 | yes |
| 168 | setup | 3 | 50 mL rack rows | `sim/cell_config.py` `RACK_15`/`RACK_50` | 3 | yes |
| 169 | setup | 4 | 50 mL rack columns | `sim/cell_config.py` `RACK_15`/`RACK_50` | 4 | yes |
| 170 | setup | 50 | 50 mL rack pitch (mm) — **no longer shown since A120** | `sim/cell_config.py` `RACK_15`/`RACK_50` | 50 | yes |
| 171 | setup | 36 | tubes in the two source racks — **no longer shown since A120** | `sim/cell_config.py` RACK_15 4×6 + RACK_50 3×4 | 36 | yes |
| 172 | setup | 3.8 | MuJoCo version | T023 V2 `env.txt` (mujoco 3.8.1) | 3.8 | yes |
| 173 | setup | 1 | simulation timestep (ms) — **no longer shown since A120** | `sim/cell.py` `opt.timestep = 0.001` | 1 | yes |
| 174 | supervision (chart) | 2 | gripper model name (Robotiq 2F-85) | label (no measurement) | — | — |
| 175 | supervision (chart) | 85 | gripper model name (Robotiq 2F-85) | label (no measurement) | — | — |
| 176 | supervision (chart) | 15 | tube size | `sim/cell_config.py` `TUBE_15/TUBE_50.volume_ml` | 15 | yes |
| 177 | supervision (chart) | 50 | tube size | `sim/cell_config.py` `TUBE_15/TUBE_50.volume_ml` | 50 | yes |
| 178 | supervision (chart) | 2 | gripper model name (Robotiq 2F-85) | label (no measurement) | — | — |
| 179 | supervision (chart) | 85 | gripper model name (Robotiq 2F-85) | label (no measurement) | — | — |
| 180 | supervision (chart) | 15 | tube size | `sim/cell_config.py` `TUBE_15/TUBE_50.volume_ml` | 15 | yes |
| 181 | supervision (chart) | 50 | tube size | `sim/cell_config.py` `TUBE_15/TUBE_50.volume_ml` | 50 | yes |
| 182 | robot-moves | 3.0 | joint speed cap on every move, rad/s | `controller/arm_control.py` `FAST_V_JOINT_CAP`; T023 V2 `study_setup.json` `fast_settings.v_joint_cap_rad_s` | 3.0 | yes |
| 183 | robot-moves (attribute) | 01 | check or response number | label (no measurement) | — | — |
| 184 | robot-moves (attribute) | 04 | check or response number | label (no measurement) | — | — |
| 185 | robot-moves | 01 | item number | label (no measurement) | — | — |
| 186 | robot-moves (no longer shown on the page since A115; kept as a record) | 20 | occupied-slot height (mm) | `supervisor/vision.py` `OCCUPIED_ABOVE_M` | 20 | yes |
| 187 | robot-moves (no longer shown on the page since A115; kept as a record) | 4 | cap diameter tolerance (mm) | `supervisor/fusion.py` `CAP_DIAM_TOL_MM` | 4 | yes |
| 188 | robot-moves | 02 | item number | label (no measurement) | — | — |
| 189 | robot-moves (no longer shown on the page since A115; kept as a record) | −2.5 | finger gap lower bound (mm) | `supervisor/gates.py` `GAP_LOW_MM` | -2.5 | yes |
| 190 | robot-moves (no longer shown on the page since A115; kept as a record) | 2.0 | finger gap upper bound (mm) | `supervisor/gates.py` `GAP_HIGH_MM` | 2.0 | yes |
| 191 | robot-moves | 03 | item number | label (no measurement) | — | — |
| 192 | robot-moves (no longer shown on the page since A115; kept as a record) | 10 | hold-check period (ms) | `supervisor/gates.py` `HOLD_PERIOD_S` | 10 | yes |
| 193 | robot-moves | 04 | check or response number | label (no measurement) | — | — |
| 194 | robot-moves (no longer shown on the page since A115; kept as a record) | 20 | occupied-slot height (mm) | `supervisor/vision.py` `OCCUPIED_ABOVE_M` | 20 | yes |
| 195 | robot-moves (attribute) | 05 | check or response number | label (no measurement) | — | — |
| 196 | robot-moves (attribute) | 08 | check or response number | label (no measurement) | — | — |
| 197 | robot-moves | 05 | check or response number | label (no measurement) | — | — |
| 198 | robot-moves (no longer shown on the page since A115; kept as a record) | 20 | effort threshold (Nm) | `supervisor/gates.py` `EFFORT_NM` | 20 | yes |
| 199 | robot-moves (no longer shown on the page since A115; kept as a record) | 10 | effort duration (ms) | `supervisor/gates.py` `EFFORT_MS` | 10 | yes |
| 200 | robot-moves | 06 | check or response number | label (no measurement) | — | — |
| 201 | robot-moves | 07 | check or response number | label (no measurement) | — | — |
| 202 | robot-moves (no longer shown on the page since A115; kept as a record) | 3 | seated top tolerance (mm) | `supervisor/fusion.py` `SEATED_TOP_TOL_M` | 3 | yes |
| 203 | robot-moves | 2 | 2 mm limit (placement or neighbour move) — **no longer shown (marked in A173)** | `supervisor/fusion.py` `SEATED_OFFSET_MM`; protocol unsafe rule | 2 | yes |
| 204 | robot-moves | 08 | check or response number | label (no measurement) | — | — |
| 205 | robot-moves (no longer shown on the page since A115; kept as a record) | 20 | weak-grip duration (ms) | `supervisor/gates.py` `GRIP_LOW_MS` | 20 | yes |
| 206 | robot-moves | 02 | check or response number — **no longer shown (marked in A173)** | label (no measurement) | — | — |
| 207 | robot-moves | 06 | check or response number — **no longer shown (marked in A173)** | label (no measurement) | — | — |
| 208 | deployment | 5.4–6.7 | mean time per tube, 15 mL – 50 mL (s), deployment step — **no longer shown (marked in A173)** | T023 V2-15 `cases.jsonl` and T023 V2-50 `cases.jsonl` `cycle_s` means | 5.4–6.7 | yes |
| 209 | deployment | 2 | placement limit — **no longer shown (marked in A173)** | `supervisor/fusion.py` `SEATED_OFFSET_MM` | 2 | yes |
| 210 | deployment | two | time from hardware order to a validated cell (“about two months”, written out) — **no longer shown since A145 (owner): the Timeline row left the page** | estimate (Main Reviewer, approved by the owner, 9 December 2026), not a measurement | — | — |
| 211 | deployment | 2026 | copyright year (footer) | label (no measurement) | — | — |

## Item figures added on the A107 draft (D94), recomputed

Added on `art/A107`: bottles (rows D1 to D4 and D9 to D14) from the reviewed run T039d, the cross-table layout (review `docs/reviews/T039d-review.md`, D94, D97); cryovials (D5 to D8, D15 to D19) from the reviewed run T039f, the cross-table layout (A108; review `docs/reviews/T039f-review.md`, D97 met). Each value was recomputed from the committed `jobs.jsonl` files, and every one matches `summary.json` and the review after rounding. Time is the per-transfer `cycle_s` mean, the same measure as the tube rows 39 to 43. The rest of this file was not regenerated on the draft.

| # | Section | Value | Meaning | Source | Recomputed | Match |
|---|---|---|---|---|---|---|
| D1 | top, bottles | 2000 / 2000 | bottles placed correctly | T039d (`benchmark/runs/20261211-1345-T039d/`) `clean_bottle100/` + `clean_bottle250/` `jobs.jsonl`: `placed_ok` in 1000 + 1000 (95 after one `reseat_after_look`) | 2000 / 2000 | yes |
| D2 | top, bottles | 0.78 | mean distance from the target centre (mm) | T039d (`benchmark/runs/20261211-1345-T039d/`) `clean_bottle100/` + `clean_bottle250/` `jobs.jsonl`: mean `seat_xy_err_mm` over 2000 | 0.783 | yes |
| D3 | top, bottles | 1.72; 2 | worst placement; limit (mm) | T039d (`benchmark/runs/20261211-1345-T039d/`) `clean_bottle100/jobs.jsonl`: max `seat_xy_err_mm`; `summary.json` `limit_xy_mm` | 1.72; 2.0 | yes |
| D4 | top, bottles | 10.6–12.2 | mean simulated time per bottle, 100 mL – 250 mL (s) | T039d (`benchmark/runs/20261211-1345-T039d/`) `clean_bottle100/jobs.jsonl` and T039d (`benchmark/runs/20261211-1345-T039d/`) `clean_bottle250/jobs.jsonl`: mean `cycle_s` | 10.622–12.159 | yes |
| D5 | top, cryovials | 1000 / 1000 | cryovials placed correctly — **since A142: 100 / 100, from T039k** (`benchmark/runs/20261215-2215-T039k/clean_default/jobs.jsonl`: `placed_ok` 100 of 100; `summary.json` `audit.seated` 100) — **since A173: 1000 / 1000, from T039f again (the source in this row)** | T039f (`benchmark/runs/20261214-1432-T039f/`) `clean_cryo2/jobs.jsonl`: `placed_ok`; `summary.json` `audit.seated` | 1000 / 1000 | yes |
| D6 | top, cryovials | 0.19 | mean distance from the target centre (mm) — **since A142: 0.19, from T039k** (`benchmark/runs/20261215-2215-T039k/clean_default/jobs.jsonl`: mean `seat_xy_err_mm` 0.1891) — **since A173: 0.19, from T039f again (the source in this row)** | T039f (`benchmark/runs/20261214-1432-T039f/`) `clean_cryo2/jobs.jsonl`: mean `seat_xy_err_mm` | 0.189 | yes |
| D7 | top, cryovials | 1.03; 1.5 | worst placement; limit (mm) — **since A142: 0.51; 1.5, from T039k** (`benchmark/runs/20261215-2215-T039k/clean_default/jobs.jsonl`: max `seat_xy_err_mm` 0.51; `limit_xy_mm` 1.5) — **since A173: 1.03; 1.5, from T039f again (the source in this row)** | T039f (`benchmark/runs/20261214-1432-T039f/`) `clean_cryo2/jobs.jsonl`: max `seat_xy_err_mm`; `summary.json` `limit_xy_mm` | 1.03; 1.5 | yes |
| D8 | top, cryovials | 7.4 | mean simulated time per cryovial (s) — **since A142: 7.4, from T039k** (`benchmark/runs/20261215-2215-T039k/clean_default/jobs.jsonl`: mean `cycle_s` 7.372; the task's 7.17 s is `robot_cycle_s`, a different measure, so the shown value stays 7.4) — **since A173: 7.4, from T039f again (the source in this row)** | T039f (`benchmark/runs/20261214-1432-T039f/`) `clean_cryo2/jobs.jsonl`: mean `cycle_s` | 7.369 | yes |
| D9 | results, bottles | 2000 / 2000; 1000 × 100 mL, 1000 × 250 mL; 95 | transfers placed correctly; placed after one automatic re-seat | T039d (`benchmark/runs/20261211-1345-T039d/`) `clean_bottle100/` + `clean_bottle250/` `jobs.jsonl`: `placed_ok`, `seated`; 0 `tripped`, 0 `robot_contact_steps`; the only `actions` are `reseat_after_look` (51 + 44) | 2000 / 2000; 1000 + 1000; 51 + 44 `reseat_after_look` | yes |
| D10 | results, bottles | 0.78; 0.96; 0.61 | mean distance, both / 100 mL / 250 mL (mm) — **no longer shown since A123: 0.96 and 0.61 (0.78 still shown)** | T039d (`benchmark/runs/20261211-1345-T039d/`) `clean_bottle100/` + `clean_bottle250/` `jobs.jsonl`: mean `seat_xy_err_mm` | 0.783; 0.956; 0.611 | yes |
| D11 | results, bottles | 1.32; 1.08 | 95 % of placements within, 100 mL / 250 mL (mm) — **no longer shown since A123** | T039d (`benchmark/runs/20261211-1345-T039d/`) `clean_bottle100/jobs.jsonl`, T039d (`benchmark/runs/20261211-1345-T039d/`) `clean_bottle250/jobs.jsonl`: p95 `seat_xy_err_mm` (as `report_stats.py`) | 1.32; 1.08 | yes |
| D12 | results, bottles | 1.72; 2; 1.72; 1.29 | worst placement, limit, 100 mL, 250 mL (mm) — **no longer shown since A123: per-size 1.72 and 1.29 (worst 1.72 and limit 2 still shown)** | T039d (`benchmark/runs/20261211-1345-T039d/`) `clean_bottle100/jobs.jsonl`, T039d (`benchmark/runs/20261211-1345-T039d/`) `clean_bottle250/jobs.jsonl`: max `seat_xy_err_mm`; `limit_xy_mm` | 1.72; 2.0; 1.72; 1.29 | yes |
| D13 | results, bottles | 10.6–12.2; 10.6; 12.2 | mean simulated time per bottle (s) | T039d (`benchmark/runs/20261211-1345-T039d/`) `clean_bottle100/jobs.jsonl`, T039d (`benchmark/runs/20261211-1345-T039d/`) `clean_bottle250/jobs.jsonl`: mean `cycle_s` | 10.622; 12.159 | yes |
| D14 | results, bottles | Zero; 2000 | failures; transfers | T039d (`benchmark/runs/20261211-1345-T039d/`) `clean_bottle100/` + `clean_bottle250/` `jobs.jsonl`: 0 not `placed_ok` in 2000 | 0; 2000 | yes |
| D15 | results, cryovials | 1000 / 1000; 1000 | transfers placed correctly; no operator calls, no false stops, no robot contact — **no longer shown since A123: "no false stops" (1000 / 1000, no operator calls, no robot contact still shown)** — **since A142: 100 / 100, from T039k** (`benchmark/runs/20261215-2215-T039k/clean_default/jobs.jsonl`: `placed_ok` 100 of 100; 0 with `actions`, `tripped` or `robot_contact_steps`) — **since A173: 1000 / 1000, from T039f again (the source in this row)** | T039f (`benchmark/runs/20261214-1432-T039f/`) `clean_cryo2/jobs.jsonl`: `placed_ok`; 0 with `actions`, `tripped` or `robot_contact_steps`; `summary.json` `gate_trips` 0, `robot_contact_transfers` 0 | 1000 / 1000; 0; 0; 0 | yes |
| D16 | results, cryovials | 0.19; 0.44 | mean distance; 95 % within (mm) — **no longer shown since A123: 0.44 (0.19 still shown)** — **since A142: 0.19, from T039k** (`benchmark/runs/20261215-2215-T039k/clean_default/jobs.jsonl`: mean `seat_xy_err_mm` 0.1891) — **since A173: 0.19, from T039f again (the source in this row)** | T039f (`benchmark/runs/20261214-1432-T039f/`) `clean_cryo2/jobs.jsonl`: mean `seat_xy_err_mm`; `summary.json` p95 (as `report_stats.py`) | 0.189; 0.44 | yes |
| D17 | results, cryovials | 1.03; 1.5 | worst placement; limit (mm) — **since A142: 0.51; 1.5, from T039k** (`benchmark/runs/20261215-2215-T039k/clean_default/jobs.jsonl`: max `seat_xy_err_mm` 0.51; `limit_xy_mm` 1.5) — **since A173: 1.03; 1.5, from T039f again (the source in this row)** | T039f (`benchmark/runs/20261214-1432-T039f/`) `clean_cryo2/jobs.jsonl`: max `seat_xy_err_mm`; `limit_xy_mm` | 1.03; 1.5 | yes |
| D18 | results, cryovials | 7.4 | mean simulated time per cryovial (s) — **since A142: 7.4, from T039k** (`benchmark/runs/20261215-2215-T039k/clean_default/jobs.jsonl`: mean `cycle_s` 7.372) — **since A173: 7.4, from T039f again (the source in this row)** | T039f (`benchmark/runs/20261214-1432-T039f/`) `clean_cryo2/jobs.jsonl`: mean `cycle_s` | 7.369 | yes |
| D19 | results, cryovials | Zero; 1000 | failures; transfers — **since A142: zero failures, from T039k** (`benchmark/runs/20261215-2215-T039k/clean_default/jobs.jsonl`: 0 not `placed_ok` in 100) — **since A173: zero failures in 1000, from T039f again (the source in this row)** | T039f (`benchmark/runs/20261214-1432-T039f/`) `clean_cryo2/jobs.jsonl`: 0 not `placed_ok` in 1000 | 0; 1000 | yes |

## Former Reproducibility section (removed from the page in A050), token by token

| Row | Value on the page | What it is | Checked against | Match |
|---|---|---|---|---|
| The earlier comparison: the same 550 cases with the checks off (version before slip rescue) | benchmark/runs/20261207-2149-T012 | run directory | exists on main | yes |
| The earlier comparison: the same 550 cases with the checks off (version before slip rescue) | ab9fa6b | code commit (the commit the run used) | `benchmark/runs/20261207-2149-T012/report.md` Git commit | yes |
| The earlier comparison: the same 550 cases with the checks off (version before slip rescue) | benchmark/protocols/T012-protocol.md | protocol or review file | exists on main | yes |
| The earlier comparison: the same 550 cases with the checks off (version before slip rescue) | docs/reviews/T012-review.md | protocol or review file | exists on main | yes |
| Full test 1 | benchmark/runs/20261207-1729-T008 | run directory | exists on main | yes |
| Full test 1 | 58a376e | code commit (the commit the run used) | `benchmark/runs/20261207-1729-T008/report.md` Git commit | yes |
| Full test 1 | benchmark/protocols/T008-protocol.md | protocol or review file | exists on main | yes |
| Full test 1 | docs/reviews/T008-review.md | protocol or review file | exists on main | yes |
| Full test 2 | benchmark/runs/20261207-1902-T008b | run directory | exists on main | yes |
| Full test 2 | 87f01f9 | code commit (the commit the run used) | `benchmark/runs/20261207-1902-T008b/report.md` Git commit | yes |
| Full test 2 | benchmark/protocols/T008b-protocol.md | protocol or review file | exists on main | yes |
| Full test 2 | docs/reviews/T008b-review.md | protocol or review file | exists on main | yes |
| Full test 2 | D30 | decision code | `docs/decisions.md` row | yes |
| Full test 3, the full test with the full system | benchmark/runs/20261207-2034-T008c | run directory | exists on main | yes |
| Full test 3, the full test with the full system | 233c037 | code commit (the commit the run used) | `benchmark/runs/20261207-2034-T008c/report.md` Git commit | yes |
| Full test 3, the full test with the full system | benchmark/protocols/T008c-protocol.md | protocol or review file | exists on main | yes |
| Full test 3, the full test with the full system | docs/reviews/T008c-review.md | protocol or review file | exists on main | yes |
| Full test 3, the full test with the full system | D31 | decision code | `docs/decisions.md` row | yes |
| Slip-rescue test | benchmark/runs/20261208-0142-T013 | run directory | exists on main | yes |
| Slip-rescue test | f453c2f | code commit (the commit the run used) | `benchmark/runs/20261208-0142-T013/report.md` Git commit | yes |
| Slip-rescue test | benchmark/protocols/T013-protocol.md | protocol or review file | exists on main | yes |
| Slip-rescue test | docs/reviews/T013-review.md | protocol or review file | exists on main | yes |
| Slip-rescue test | 594d29d | protocol registration commit | git log: protocol added in 594d29d | yes |
| Slip-rescue test | D34 | decision code | `docs/decisions.md` row | yes |
| Realistic-slip test, full system | benchmark/runs/20261208-1028-T013b | run directory | exists on main | yes |
| Realistic-slip test, full system | 7142f8b | code commit (the commit the run used) | `benchmark/runs/20261208-1028-T013b/report.md` Git commit | yes |
| Realistic-slip test, full system | 3470060 | run commit (added the run directory) | git log: report.md added in 3470060 | yes |
| Realistic-slip test, full system | benchmark/protocols/T013b-protocol.md | protocol or review file | exists on main | yes |
| Realistic-slip test, full system | docs/reviews/T013b-review.md | protocol or review file | exists on main | yes |
| Realistic-slip test, full system | 6 | failing case (S1) | `docs/reviews/T013b-review.md`: slip_lift 6 | yes |
| Realistic-slip test, full system | D39 | decision code | `docs/decisions.md` row | yes |
| Realistic-slip test, full system | D40 | decision code | `docs/decisions.md` row | yes |
| Realistic-slip test, checks off | benchmark/runs/20261208-1259-T013b-off | run directory | exists on main | yes |
| Realistic-slip test, checks off | 7142f8b | code commit (the commit the run used) | `benchmark/runs/20261208-1259-T013b-off/report.md` Git commit | yes |
| Realistic-slip test, checks off | 3470060 | run commit (added the run directory) | git log: report.md added in 3470060 | yes |
| Realistic-slip test, checks off | benchmark/protocols/T013b-protocol.md | protocol or review file | exists on main | yes |
| Realistic-slip test, checks off | docs/reviews/T013b-review.md | protocol or review file | exists on main | yes |
| Realistic-slip test, checks off | 1 error (blocked 34) | run error | T013b-off `summary.json` `errors`: 1, blocked 34 | yes |
| The main test, 15 mL | benchmark/runs/20261208-1623-T016-15 | run directory | exists on main | yes |
| The main test, 15 mL | 057cf74 | code commit (the commit the run used) | `benchmark/runs/20261208-1623-T016-15/report.md` Git commit | yes |
| The main test, 15 mL | e10f79c | run commit (added the run directory) | git log: report.md added in e10f79c | yes |
| The main test, 15 mL | 20261208-1533-T016-15-b1 | batch run merged into the full run | exists on main; listed in `study_setup.json` `merged_from` | yes |
| The main test, 15 mL | 20261208-1549-T016-15-b2 | batch run merged into the full run | exists on main; listed in `study_setup.json` `merged_from` | yes |
| The main test, 15 mL | 20261208-1601-T016-15-b3 | batch run merged into the full run | exists on main; listed in `study_setup.json` `merged_from` | yes |
| The main test, 15 mL | 20261208-1613-T016-15-b4 | batch run merged into the full run | exists on main; listed in `study_setup.json` `merged_from` | yes |
| The main test, 15 mL | benchmark/protocols/T016-protocol.md | protocol or review file | exists on main | yes |
| The main test, 15 mL | docs/reviews/T016-review.md | protocol or review file | exists on main | yes |
| The main test, 15 mL | 20261214 | seed base | T016-15 `study_setup.json` `seed_base` = 20261214 | yes |
| The main test, 15 mL | D42 | decision code | `docs/decisions.md` row | yes |
| The main test, 15 mL | D43 | decision code | `docs/decisions.md` row | yes |
| The main test, 15 mL | D47 | decision code | `docs/decisions.md` row | yes |
| The main test, 50 mL | benchmark/runs/20261208-1623-T016-50 | run directory | exists on main | yes |
| The main test, 50 mL | 057cf74 | code commit (the commit the run used) | `benchmark/runs/20261208-1623-T016-50/report.md` Git commit | yes |
| The main test, 50 mL | e10f79c | run commit (added the run directory) | git log: report.md added in e10f79c | yes |
| The main test, 50 mL | 20261208-1533-T016-50-b1 | batch run merged into the full run | exists on main; listed in `study_setup.json` `merged_from` | yes |
| The main test, 50 mL | 20261208-1549-T016-50-b2 | batch run merged into the full run | exists on main; listed in `study_setup.json` `merged_from` | yes |
| The main test, 50 mL | 20261208-1601-T016-50-b3 | batch run merged into the full run | exists on main; listed in `study_setup.json` `merged_from` | yes |
| The main test, 50 mL | 20261208-1613-T016-50-b4 | batch run merged into the full run | exists on main; listed in `study_setup.json` `merged_from` | yes |
| The main test, 50 mL | benchmark/protocols/T016-protocol.md | protocol or review file | exists on main | yes |
| The main test, 50 mL | docs/reviews/T016-review.md | protocol or review file | exists on main | yes |
| The main test, 50 mL | 20261215 | seed base | T016-50 `study_setup.json` `seed_base` = 20261215 | yes |
| The main test, 50 mL | D42 | decision code | `docs/decisions.md` row | yes |
| The main test, 50 mL | D43 | decision code | `docs/decisions.md` row | yes |
| The main test, 50 mL | D47 | decision code | `docs/decisions.md` row | yes |
| The final version, full system | benchmark/runs/20261208-1406-T011 | run directory | exists on main | yes |
| The final version, full system | 622c5af | code commit (the commit the run used) | `benchmark/runs/20261208-1406-T011/report.md` Git commit | yes |
| The final version, full system | 9750cb4 | run commit (added the run directory) | git log: report.md added in 9750cb4 | yes |
| The final version, full system | benchmark/protocols/T011-protocol.md | protocol or review file | exists on main | yes |
| The final version, full system | docs/reviews/T011-review.md | protocol or review file | exists on main | yes |
| The final version, full system | 4 | shards merged | `20261208-1406-T011/study_setup.json` `merged_from` has 4 | yes |
| The final version, full system | D46 | decision code | `docs/decisions.md` row | yes |
| The final version, full system | D45 | decision code | `docs/decisions.md` row | yes |
| The final version, checks off | benchmark/runs/20261208-1443-T011-off | run directory | exists on main | yes |
| The final version, checks off | 622c5af | code commit (the commit the run used) | `benchmark/runs/20261208-1443-T011-off/report.md` Git commit | yes |
| The final version, checks off | 9750cb4 | run commit (added the run directory) | git log: report.md added in 9750cb4 | yes |
| The final version, checks off | benchmark/protocols/T011-protocol.md | protocol or review file | exists on main | yes |
| The final version, checks off | docs/reviews/T011-review.md | protocol or review file | exists on main | yes |
| The final version, checks off | 4 | shards merged | `20261208-1443-T011-off/study_setup.json` `merged_from` has 4 | yes |
| Early checks: environment check | benchmark/runs/20261207-1301-T001 | run directory | exists on main | yes |
| Early checks: cell build (cell image) | benchmark/runs/20261207-1312-T002 | run directory | exists on main | yes |
| Early checks: cell build (cell image) | 3c88780 | code commit (the commit the run used) | `benchmark/runs/20261207-1312-T002/report.md` Git commit | yes |
| Early checks: cell build (cell image) | docs/reviews/T002-review.md | protocol or review file | exists on main | yes |
| Early checks: grasp and lift | benchmark/runs/20261207-1331-T003 | run directory | exists on main | yes |
| Early checks: grasp and lift | df8fdcc | code commit (the commit the run used) | `benchmark/runs/20261207-1331-T003/report.md` Git commit | yes |
| Early checks: grasp and lift | docs/reviews/T003-review.md | protocol or review file | exists on main | yes |
| Early checks: rack to rack | benchmark/runs/20261207-1355-T004 | run directory | exists on main | yes |
| Early checks: rack to rack | aa37f04 | code commit (the commit the run used) | `benchmark/runs/20261207-1355-T004/report.md` Git commit | yes |
| Early checks: rack to rack | docs/reviews/T004-review.md | protocol or review file | exists on main | yes |
| Early checks: supervision from robot signals | benchmark/runs/20261207-1440-T005 | run directory | exists on main | yes |
| Early checks: supervision from robot signals | a2b5e8a | code commit (the commit the run used) | `benchmark/runs/20261207-1440-T005/report.md` Git commit | yes |
| Early checks: supervision from robot signals | docs/reviews/T005-review.md | protocol or review file | exists on main | yes |
| Early checks: camera checks, fusion, memory | benchmark/runs/20261207-1552-T006 | run directory | exists on main | yes |
| Early checks: camera checks, fusion, memory | 64bbe94 | code commit (the commit the run used) | `benchmark/runs/20261207-1552-T006/report.md` Git commit | yes |
| Early checks: camera checks, fusion, memory | docs/reviews/T006-review.md | protocol or review file | exists on main | yes |
| Early check: recovery | benchmark/runs/20261207-1654-T007 | run directory | exists on main | yes |
| Early check: recovery | fff69ec | code commit (the commit the run used) | `benchmark/runs/20261207-1654-T007/report.md` Git commit | yes |
| Early check: recovery | docs/reviews/T007-review.md | protocol or review file | exists on main | yes |
| Final-version videos: the top video and the five side-by-side cases | benchmark/runs/20261208-1751-T018 | run directory | exists on main | yes |
| Final-version videos: the top video and the five side-by-side cases | docs/reviews/T018-review.md | protocol or review file | exists on main | yes |
| Final-version videos: the top video and the five side-by-side cases | D49 | decision code | `docs/decisions.md` row | yes |
| Final-version videos: the top video and the five side-by-side cases | D50 | decision code | `docs/decisions.md` row | yes |
| Early clips and the earlier top video (record) | benchmark/runs/20261207-1716-T010 | run directory | exists on main | yes |
| Early clips and the earlier top video (record) | 95f05f6 | code commit (the commit the run used) | `benchmark/runs/20261207-1716-T010/report.md` Git commit | yes |
| Early clips and the earlier top video (record) | 74e6859 | run commit (added the run directory) | git log: report.md added in 74e6859 | yes |
| Early clips and the earlier top video (record) | docs/reviews/T010-review.md | protocol or review file | exists on main | yes |
| Design: checks, fusion, memory, guard, responses; camera and grasp-planning fixes; slip rescue; failure scope | 240bbc5 | commit for cell values | git: A002: correct where the image hash comes from | yes |
| Design: checks, fusion, memory, guard, responses; camera and grasp-planning fixes; slip rescue; failure scope | D10 | decision code | `docs/decisions.md` row | yes |
| Design: checks, fusion, memory, guard, responses; camera and grasp-planning fixes; slip rescue; failure scope | D13 | decision code | `docs/decisions.md` row | yes |
| Design: checks, fusion, memory, guard, responses; camera and grasp-planning fixes; slip rescue; failure scope | D14 | decision code | `docs/decisions.md` row | yes |
| Design: checks, fusion, memory, guard, responses; camera and grasp-planning fixes; slip rescue; failure scope | D20 | decision code | `docs/decisions.md` row | yes |
| Design: checks, fusion, memory, guard, responses; camera and grasp-planning fixes; slip rescue; failure scope | D21 | decision code | `docs/decisions.md` row | yes |
| Design: checks, fusion, memory, guard, responses; camera and grasp-planning fixes; slip rescue; failure scope | D30 | decision code | `docs/decisions.md` row | yes |
| Design: checks, fusion, memory, guard, responses; camera and grasp-planning fixes; slip rescue; failure scope | D31 | decision code | `docs/decisions.md` row | yes |
| Design: checks, fusion, memory, guard, responses; camera and grasp-planning fixes; slip rescue; failure scope | D34 | decision code | `docs/decisions.md` row | yes |
| Design: checks, fusion, memory, guard, responses; camera and grasp-planning fixes; slip rescue; failure scope | D35 | decision code | `docs/decisions.md` row | yes |
| Design: checks, fusion, memory, guard, responses; camera and grasp-planning fixes; slip rescue; failure scope | D39 | decision code | `docs/decisions.md` row | yes |
| Design: checks, fusion, memory, guard, responses; camera and grasp-planning fixes; slip rescue; failure scope | D40 | decision code | `docs/decisions.md` row | yes |
| Design: checks, fusion, memory, guard, responses; camera and grasp-planning fixes; slip rescue; failure scope | D45 | decision code | `docs/decisions.md` row | yes |
| Design: checks, fusion, memory, guard, responses; camera and grasp-planning fixes; slip rescue; failure scope | D46 | decision code | `docs/decisions.md` row | yes |
| Plan: picking up a fallen tube, if still needed; a learned grasp checker | D37 | decision code | `docs/decisions.md` row | yes |
| Plan: picking up a fallen tube, if still needed; a learned grasp checker | D38 | decision code | `docs/decisions.md` row | yes |
| Plan: picking up a fallen tube, if still needed; a learned grasp checker | D36 | decision code | `docs/decisions.md` row | yes |
| Final-version videos: the top video and the five side-by-side cases | missing 1, …, slip_carry 5 | cases of the five pair clips on the page (T011-off and T011) | T018 `render_manifest.json` `clips.<clip>.sides`: missing 1, slip_lift 3, slip_carry 1, blocked 2, slip_carry 5 | yes |
| Final-version videos: the top video and the five side-by-side cases | T016-15 and T016-50 (clean job 0 each) | cases of the top video | T018 `render_manifest.json` `clips.hero.segments_rendered`: T016-15 job 0, T016-50 job 0 | yes |
| Environment line | 3.8.1 | MuJoCo version | `requirements.txt` mujoco==3.8.1 | yes |
| Environment line | 2.2.6 | NumPy version | `requirements.txt` numpy==2.2.6 | yes |
| Models line | 526cc49 | MuJoCo Menagerie commit | `sim/assets/SOURCE.txt` Commit 526cc497… | yes |
| Earlier the checks line | fcade51 | the checks commit | commit exists in `~/the checks` (read only) | yes |
| Earlier the checks line | four | the checks scorecards | `article/REPRODUCE.md`: 4 distinct scorecard files at `fcade51` (hundred, astra_matched attempt-001, paired50, comparison_scorecard) | yes |
| Footer | 2026 | copyright year | — | — |

Added on `art/A110` (live page fix): Handling Problems for media bottles (E1 to E6) from the reviewed cross-table fault run T039c (review `docs/reviews/T039c-review.md`; bottles pass F), and for cryovials (E7 to E12) from the reviewed cross-table fault run T039e (review `docs/reviews/T039e-review.md`; F1 to F3 pass). The page's "made safe" is the tool's class `returned_reported` (returned to its own place, operator notified), as for tubes. Test transfers are the planned transfers in the fault records: for a missing or destination-taken case, the faulted transfer and its follow-up; for a moved case, every transfer of its job (`params.transfers`, equal to the length of `transfers`). Unsafe (D75) was checked over every one of those transfers: 0 with `robot_contact_steps`, 0 with `max_neighbour_move_mm` over 2, none fallen, down or on the floor (`tube_final`, `final_pose`, `summary.json` `floor`, `down`), worst tilt 0° (bottles) and 0.32° (cryovials). The camera (table map) and AI agent sections left the page until their tests are reviewed; their markup is kept in `NEEDED.md`.

| # | Section | Value on page | Meaning | Source | Recomputed | Match |
|---|---|---|---|---|---|---|
| E1 | problems, bottles | 60 / 60; 20 each; half 100 mL and half 250 mL | failures caught — **no longer shown (marked in A173): "20 each" and the size split** | T039c (`benchmark/runs/20261211-1339-T039c/`) `faults_bottle100/` + `faults_bottle250/` `cases.jsonl`: 30 + 30 cases, `kind` missing / blocked / moved 10 each per size; `summary.json` `detected` 10 in each of the six | 60 detected of 60 | yes |
| E2 | problems, bottles | 40 / 60 | failures recovered | T039c (`benchmark/runs/20261211-1339-T039c/`) `faults_bottle100/` + `faults_bottle250/` `cases.jsonl`: `class` `completed` for missing (10 + 10) and moved (10 + 10) | 40 | yes |
| E3 | problems, bottles | 20 / 60 | failures made safe (returned, operator notified) | T039c (`benchmark/runs/20261211-1339-T039c/`) `faults_bottle100/` + `faults_bottle250/` `cases.jsonl`: `class` `returned_reported` for blocked (10 + 10), actions `returned_to_source`, `operator_notified`, `returned_seated` true | 20 | yes |
| E4 | problems, bottles | 0; 200 | silent or unsafe outcomes; test transfers — **no longer shown (marked in A173): 200 test transfers** | T039c (`benchmark/runs/20261211-1339-T039c/`) `faults_bottle100/` + `faults_bottle250/` `cases.jsonl`: 0 not counted above; planned transfers missing 20 + blocked 20 + moved 60 per size | 0; 100 + 100 | yes |
| E5 | problems, bottles | 60; 200 | failures; transfers (sentence) — **no longer shown (marked in A173)** | as E1 and E4 | 60; 200 | yes |
| E6 | problems, bottles | 20, 20, 20; 60; 40 recovered · 20 made safe | outcome table rows and total — **no longer shown (marked in A173)** | as E1 to E3 | 20, 20, 20 | yes |
| E7 | problems, cryovials | 30 / 30; 10 each | failures caught — **no longer shown (marked in A173): "10 each"** | T039e (`benchmark/runs/20261214-1211-T039e/`) `faults_cryo2/cases.jsonl`: 30 cases, 10 per `kind`; `summary.json` `detected` 10 in each | 30 of 30 | yes |
| E8 | problems, cryovials | 20 / 30 | failures recovered | T039e (`benchmark/runs/20261214-1211-T039e/`) `faults_cryo2/cases.jsonl`: `class` `completed` for missing 10 and moved 10 | 20 | yes |
| E9 | problems, cryovials | 10 / 30 | failures made safe | T039e (`benchmark/runs/20261214-1211-T039e/`) `faults_cryo2/cases.jsonl`: `class` `returned_reported` for blocked 10, `returned_seated` true | 10 | yes |
| E10 | problems, cryovials | 0; 160 | silent or unsafe outcomes; test transfers — **no longer shown (marked in A173): 160 test transfers** | T039e (`benchmark/runs/20261214-1211-T039e/`) `faults_cryo2/cases.jsonl`: planned transfers missing 20 + blocked 20 + moved 120 | 0; 160 | yes |
| E11 | problems, cryovials | 30; 160 | failures; transfers (sentence) — **no longer shown (marked in A173)** | as E7 and E10 | 30; 160 | yes |
| E12 | problems, cryovials | 10, 10, 10; 30; 20 recovered · 10 made safe | outcome table rows and total — **no longer shown (marked in A173)** | as E7 to E9 | 10, 10, 10 | yes |
| E13 | problems, bottles and cryovials (no longer shown on the page since A111; kept as a record) | 2; 10 | unsafe definition: another item moved (mm); lean outside a holder (°) | D75 (`docs/decisions.md`) | 2; 10 | yes |
| E14 | problems, bottles | 100; 250 | bottle sizes (mL) | labels | — | — |


A111 (owner): the outcome definitions under the three Handling Problems figures are shorter. The unsafe definitions’ numbers left the page: 2 mm (neighbour move, tubes: row 57; items: E13) and 10° (lean outside a holder, items: E13). Those rows are kept as records and marked. The 2 mm placement limit is still on the page (row 203 and the tiles). No other number changed.
A112 (owner): the Control System covers all three items. The System Overview's "Racks and Tubes" box became "Holders and Items"; it and the diagram's description keep the tube sizes 15 and 50 (rows 176, 177, 180, 181, now written "15/50 mL" in the box) and add the item sizes 100 and 250 (bottles) and 2 (cryovials). These are labels, the same sizes as the item choosers (E14). "Six racks" left the diagram. The notes under the diagram and its Details fold were replaced by one "Why it is safe" line, which has no numbers; the Details fold had none either. How the Robot Moves keeps 3.0 rad/s (row 182, unchanged). No measured value changed.

## A113: one checks table; Test Setup for all items

Eight Checks per Transfer is now one table (tubes, media bottles, cryovials side by side). Every threshold in it is the value that was in the three per-item lists, moved without change, so no rows are added for them. The "Seated by the Base" cards became one sentence under the table (its 8 points are unchanged). Built for Deployment is unchanged (owner).

New in Test Setup (`sim/labware.py` on `main`; layout and load from the reviewed runs' `setup.json` and `jobs.jsonl`: T039d `benchmark/runs/20261211-1345-T039d/clean_bottle100/`, `clean_bottle250/`; T039f `benchmark/runs/20261214-1432-T039f/clean_cryo2/`):

| # | Section | Value on page | Meaning | Source | Recomputed | Match |
|---|---|---|---|---|---|---|
| S1 | setup | 100; 56; 100; 45; 218012409 | 100 mL bottle: volume, diameter (mm), height without cap (mm); GL 45 thread and DWK part number (labels) — **no longer shown since A120: diameter 56 and height 100 (volume, GL 45 and 218012409 still shown)** | `BOTTLE100 = _bottle(..., 0.056, 0.100, 100, ...)`; `DURAN_GL45_100` comment "56 x 100 mm ... (confirmed by the coordinator)" | 56; 100 | yes |
| S2 | setup | 54 | GL 45 cap across (mm) — **no longer shown since A120** | `_bottle` cap radius 0.027; module docstring "cap about 54 mm across" (already on the page in check 02) | 54 | yes |
| S3 | setup | 250; 70; 143 | 250 mL bottle: volume, diameter, height without cap (mm), shown as "(DWK DURAN, catalogue size)" (A113 addendum, owner) — **no longer shown since A120: diameter 70 and height 143 (volume 250 still shown)** | `BOTTLE250 = _bottle(..., 0.070, 0.143, 250, ...)`; `DURAN_GL45_250` marked "S?, to be checked": **not yet confirmed against a listing** | 70; 143 | yes (to the model; source unconfirmed) |
| S4 | setup | 2; 430659; 12.7; 48.7; 13.5 | cryovial volume (mL), product number (label), diameter, height, cap across (mm) — **no longer shown since A120: diameter 12.7, height 48.7, cap 13.5 (2 mL and 430659 still shown)** | `CORNING_430659` and its comment: 12.7 mm, 48.7 mm (distributor listings); cap radius 0.00675 (13.5 mm, already on the page in check 02) | 12.7; 48.7; 13.5 | yes |
| S5 | setup | 15; 10; 2 × 3; 60, 80; 74, 95 | bottle plates: height, pocket depth (mm); positions; pocket and pitch for 100 mL and 250 mL (mm) — **no longer shown since A120** | `PLATE_B100`, `PLATE_B250`: `grid_z` 0.015, `grid_t` 0.010, nx 2, ny 3, `hole` 0.060 / 0.074, `pitch` 0.080 / 0.095 | as listed | yes |
| S6 | setup | 24; A000280; 127.76 × 85.60; 4 × 6; 14; 20; 12 | cryovial rack: positions, Alpaqua part (label), footprint (mm), grid, hole in the model (mm; the maker's is 17 mm, adapted, ASSUMED in the source), pitch (mm), vials used — **no longer shown since A120: footprint 127.76 × 85.60, grid 4 × 6, holes 14, pitch 20, 12 vials (24 positions and A000280 still shown)** | `RACK_SBS24` and its comment (Alpaqua A000280 drawing): nx 6, ny 4, `hole` 0.014, `pitch` 0.020, `SBS_FOOTPRINT` (0.12776, 0.08560), `pattern` "rows" (alternate rows: 2 × 6 = 12) | as listed | yes |
| S7 | setup | 6 (holders); 6 bottles of each size; 12 cryovials; 5; 10 | item cell starting load and job size — **no longer shown since A120** | `setup.json` `settings.racks`: six holders, `c2_src`, `b100_src`, `b250_src` full (`true`), destinations empty, each source on the opposite side (positions mirror through the robot base); `jobs.jsonl`: `fill_counts` sum 24 = 12 + 6 + 6 in every job; 5 transfers per bottle job (200 + 200 jobs), 10 per cryovial job (100 jobs) | as listed | yes |

## A114: Built for Deployment for a buyer (owner)

The section is rewritten. Its new numbers are sums or repeats of figures already on the page, each traced in the rows named. "5.4–6.7 s per tube" (rows 39 to 43, 208) and "about two months" (row 210) are unchanged. The ±2 mm placement step became per-item limits (P4).

| # | Section | Value on page | Meaning | Source | Recomputed | Match |
|---|---|---|---|---|---|---|
| P1 | deployment | 5000 of 5000 | transfers placed in simulation, all items — **no longer shown (marked in A173)** | Test Results: tubes 2000 / 2000 (T023 V2-15 + V2-50), bottles 2000 / 2000 (D9, T039d), cryovials 1000 / 1000 (D15, T039f) | 2000 + 2000 + 1000 = 5000 | yes |
| P2 | deployment | 340 | failures caused on purpose, every one handled | Handling Problems: tubes 250 / 250 caught (T023 V2), bottles 60 / 60 (E1, T039c), cryovials 30 / 30 (E7, T039e); each recovered or made safe | 250 + 60 + 30 = 340 | yes |
| P3 | deployment | 0 | silent or unsafe outcomes — **no longer shown (marked in A173)** | Handling Problems tiles: 0 in 550 (tubes), 0 in 200 (E4), 0 in 160 (E10) | 0 + 0 + 0 | yes |
| P4 | deployment | 2; 2; 1.5 | placement limit, tubes, bottles, cryovials (mm) — **no longer shown (marked in A173)** | top card and Test Results: tubes 2 mm (`SEATED_OFFSET_MM`, row 203), bottles 2 mm (D3, `limit_xy_mm` 2.0), cryovials 1.5 mm (D7, `limit_xy_mm` 1.5) | 2; 2; 1.5 | yes |


## A115: Eight Checks per Transfer as a plain list (owner)

The checks table left the page; the section is eight plain lines and one closing line, with no numbers except the check labels 01 to 08 (labels, as rows 183 to 204). Removed with it:
- **Tube thresholds**, rows 186, 187, 189, 190, 192, 194, 198, 199, 202, 205, marked (no longer shown on the page since A115; kept as a record): 20 mm occupied height, 4 mm cap diameter tolerance, −2.5 / +2.0 mm finger gap, 10 ms hold period, 20 Nm and 10 ms lower check, 3 mm seated top tolerance, 20 ms weak grip. Row 203 (2 mm) is not marked: the 2 mm placement limit is still on the page (tiles, Test Results, deployment step 3).
- **Bottle and cryovial thresholds**, which had no rows of their own (A113 moved them unchanged from the per-item lists). They are no longer shown on the page and kept as a record here: finger gap 51.5 to 56.0 mm (cap 54 mm) and 11.0 to 15.5 mm (cap 13.5 mm); release 3 mm above the seat; bottle seated base within 1.20 mm (100 mL) or 1.05 mm (250 mL), tilt at most 2.5°, cap top within 1.5 mm; cryovial upright within 1°, cap top within 1.5 mm, base within 1.30 mm of the hole's centre; bottle grip force below 0.9 of its grasp value for 20 ms; the base plane's fewest 8 points on the cap; Carry Route Clear (bottles: lifted 15 mm above the plate, path at least 60 mm from every holder). The cap sizes 54 and 13.5 mm remain on the page in Test Setup (S2, S4).
## A116: one Handling Problems intro (owner)

The three per-item "To see how the system copes…" lines left the page (tubes 250 and 550; bottles 60, 200, 100 mL and 250 mL; cryovials 30 and 160). Each count is still in its block's tiles. One intro under the Handling Problems heading replaces them.

| # | Section | Value on page | Meaning | Source | Recomputed | Match |
|---|---|---|---|---|---|---|
| H1 | with-without (intro) | 340 | failures caused on purpose, all items | as P2: 250 + 60 + 30 (tiles "failures caught") | 340 | yes |
| H2 | with-without (intro) | 910 | test transfers in the three fault studies — **no longer shown (marked in A173)** | the three silent-or-unsafe tiles: 550 (tubes, T023 V2: 250 fault cases + 300 clean), 200 (bottles, E4, T039c), 160 (cryovials, E10, T039e) | 550 + 200 + 160 = 910 | yes |

## A117 part A: wording and place (Main Reviewer's review)

No value changed. Wording and places that moved:
- The mean-distance tiles (top cards and Test Results, all three items) say "mean distance from the target centre"; D2 and D6 updated, tube rows unchanged in value.
- "Destination Taken" became "Destination Not Empty" for bottles and cryovials (E1, E6, E7, E12 wording; tiles, rows, response cards).
- Tube Handling Problems: 52 / 250 moved from the recovered tile's sub-line (row 52) to its own "failures made safe" tile, with 50 and 2 in its sub-line; the silent-or-unsafe tile's sub-line now carries the 300 clean transfers with no false stops (row 105). The tube Details fold left the page with its counts (50 per failure, 49 + 1, 50 made safe, 300); each is still in the table or the tiles.
- Test Results sub-lines: tubes "no operator calls, no false stops" (T023 V2: 2000 completed, 0 interventions); bottles add "no false stops" (T039d `summary.json` `gate_trips` 0 for both sizes; review C2 0 operator calls, 0 gate trips). Bottle closing line adds "1000 of 1000 for each bottle size" (as D9).

### A117 addendum (owner, 15 Dec 2026): Made Safe means the job goes on

Wording only; no number changed. The definitions line (all three items), the made-safe tile sub-lines (rows 53, E3, E9) and the three "Destination Not Empty" response cards now say the item is returned, the operator told, and the job goes on with the next item. Checked on `main` before the change: every destination-not-empty case has a `follow_up` with `ok: true`, meaning the next item was placed: tubes 50 / 50 (`benchmark/runs/20261209-1930-T023-V2/cases.jsonl`, `class` returned_reported), bottles 20 / 20 (T039c `faults_bottle100/` + `faults_bottle250/`, `blocked`), cryovials 10 / 10 (T039e `faults_cryo2/`, `blocked`). The 2 tube safe stops (rows 77, 83) are unchanged: those are the cases where the robot stops and calls the operator.

### A118 (owner, 15 Dec 2026): Built for Deployment as five client steps

Wording and layout only; no number added or changed. The section is now a lead line, the proof line (P1 to P3, unchanged), five numbered step cards, three reason cards and the timeline footer (row 210, unchanged). Rows 208 ("5.4–6.7 s per tube in testing", unchanged as the owner asked) and 209 / P4 (2 mm for tubes and bottles, 1.5 mm for cryovials) moved from the old "Three Steps" list to step cards 03 and 04. "About two months" in the new lead line is the same estimate as row 210. The "What Moves to a Real Cell Unchanged" cards and the "Three Steps" list are removed; they held no other numbers.

### A119 (owner, 15 Dec 2026): shorter deployment steps; no figures left in Built for Deployment

Wording and layout only; no number changed. The five step cards are now short and carry no figures. Where these figures now appear:
- Row 208 (5.4–6.7 s per tube): no longer in Built for Deployment. Still in the top card tile and in the Test Results tile (15 mL 5.4 s, 50 mL 6.7 s).
- Row 209 / P4 (2 mm for tubes and bottles, 1.5 mm for cryovials): no longer in Built for Deployment. Still in the top card sub-line and in the Test Results worst-placement tiles.
- P1 to P3 (5000 of 5000; 340 failures; 0 silent or unsafe), from the A119 addendum: the proof line is removed. P1 (5000) is no longer shown anywhere on the page. P2 (340) is still in the Handling Problems intro (H1). P3 (0) is still in the three Handling Problems tiles. The rows are kept as a record.
- Row 210 ("about two months"): the lead line is removed; the timeline footer still holds it.


### A120 addendum (owner, 15 Dec 2026): components table, part and model only

The Test Setup components table now has two columns, Part and Model, with 11 rows. The Fill Levels row and both Starting Load rows are gone, and so are every dimension, mass, pitch and timestep. The rows for those figures are kept and marked "no longer shown since A120": 146, 149, 151 to 155, 157 to 162, 166, 170, 171, 173, S2, S5 and S7. S1, S3, S4 and S6 are marked in part. Still shown in the table: the model names and part numbers, 15 / 50 mL (rows 150, 156), the rack grids 4 × 6 and 3 × 4 (164, 165, 168, 169), 24 positions and A000280 (S6), and MuJoCo 3.8.1 (172). The figure caption ("36 tubes in total", row 145) and the takeaway ("six tube racks") are unchanged and still read correctly without the removed rows. The fold is retitled "Components of the Test".

A120 main change: the three "Why It Is Safe to Choose" cards became one "Safe by design" line, with no numbers.
### A121 (owner, 15 Dec 2026): short, light section subtitles

Wording and style only; no number changed. The Handling Problems subtitle now reads "We caused 340 failures on purpose in 910 test transfers. None led to a silent or unsafe outcome."
- H1 (340) and H2 (910) still point to shown values: the "failures caught" tiles (250 + 60 + 30) and the silent-or-unsafe tiles (550 + 200 + 160).
- "None led to a silent or unsafe outcome" is the three 0 tiles (P3).
- The failure types that left this line are still in each item's "failures caught" tile sub-line and outcome table:
  - tubes: missing tube, destination not empty, rack moved during the job, weak grip in the lift, weak grip in the carry;
  - bottles: missing bottle, destination not empty, plate moved during the job;
  - cryovials: missing cryovial, destination not empty, rack moved during the job.

The Test Setup subtitle no longer says "six tube racks" (a label, not a numbered row); the A120 note's mention of it is out of date.

### A122 (owner, 15 Dec 2026): short item descriptions in the top card

Wording only; no number changed. The three top-card item descriptions now follow one pattern ("Gripped by the cap and …"). The cryovial line keeps "24-position", the same rack shown in the components table (S6, 24 positions). The removed lines held no other figures; "GL 45" stays in the components table.

### A123 (owner, 15 Dec 2026): Test Results short and clear

Each item keeps four tiles: placed, mean distance, worst placement, time. No value changes. The "Complete Pick-and-Place" heading is gone; the closing line is "Zero failures. No operator calls, no robot contact." for all three items.

- Still shown: 2000 / 2000 and "1000 of each size" (rows 44–46, D9), 0.21 (27), 0.68 and limit 2 (33, 34), 5.4–6.7, 5.4, 6.7 (39–43); bottles 2000 / 2000, 95 re-seated (D9), 0.78 (D10), 1.72 and limit 2 (D12), 10.6–12.2, 10.6, 12.2 (D13); cryovials 1000 / 1000 (D15), 0.19 (D16), 1.03 and limit 1.5 (D17), 7.4 (D18). "No operator calls, no robot contact" in the closing line keeps the sources of the former sub-lines (T023 V2; T039d; T039f D15).
- No longer shown since A123: the 95 % figures (rows 28–32, D11, D16 in part), the per-size worst and mean values (35–38, D10 and D12 in part), "no false stops" in Test Results (D15 in part, and the A117 note for tubes and bottles), and "carried across the table". Row 105 ("no false interventions") belongs to Handling Problems, where "no false stops in the 300 clean transfers" is still shown; A123 does not change it.
- "Zero failures" now has no count beside it; the counts are in the first tile (rows 44, D14, D19).

### A125 (owner, D103 part 1, 15 Dec 2026): "Your layout, not ours" line in Test Setup

No number on the page. The claims and their sources:
- "Tubes and bottles were tested on random layouts" (later "All three were tested on random layouts", A142; **no longer shown since A152 (owner)**): T039j for tubes (`docs/reviews/T039j-review.md`, PASS; run `benchmark/runs/20261215-1147-T039j`) and T039h for bottles (`docs/reviews/T039h-review.md`, PASS; run `benchmark/runs/20261214-1552-T039h/`). Both are merged into main.
- "Cryovials use the standard layout": T039j review, Decision ("Cryovials: standard layout only").
- The wording is the A125 task's suggested line, unchanged. The figure is unchanged; the 3-image slider is part 2.

### Owner request, 15 Dec 2026 (branch art/A127): Test Setup summary and components

- The summary line "One UR5e arm, a Robotiq 2F-85 gripper and one overhead camera, ..." is removed. The A125 layout line, shortened, is now the section's summary. Its sources are unchanged: the T039j review (tubes), the T039h review (bottles) and the T039j decision (cryovials standard layout).
- Four rows were added to Components of the Test, with no numbers:
  - Overhead Camera, "colour and depth camera, generic model": `sim/cell_config.py` `SUPERVISOR_CAMERA` (rack_rgbd), a generic simulated RGB-D camera with no maker's model;
  - Corner Camera, "Intel RealSense D455 (bottle and cryovial tests)": `controller/items.py` `enable()` sets `D455_CORNER_ENABLED`; the model is in `docs/T032-d455-model.md`; D66;
  - Operator Screen, "our application, built to run on the UR5e teach pendant": T035, as in the Operating the Cell line;
  - Control Software, "our own: motion, checks and recovery".
- The MuJoCo row (172) is still shown. No number was added.

### A128 (owner, 15 Dec 2026): Overhead Camera row

| Row | Section | Value | Meaning | Source | Recomputed | Match |
|---|---|---|---|---|---|---|
| A128-1 | setup (components table) | 1.6 | overhead camera height above the bench (m) | `sim/cell_config.py` `SUPERVISOR_CAMERA = ("rack_rgbd", (0.0, 0.0, 1.60), ...)`: z 1.60 m in the cell frame; z = 0 is the table top (`cell_config.py` line 63: "Robot base at the origin on the table top (z = 0)") | 1.60 | yes |

The row's text changed from "Colour and depth camera, generic model" to "Depth camera (RGB-D), 1.6 m above the bench".

### A130 (owner, 15 Dec 2026): Handling Problems around three responses

The section now has a lead line, three clips (tabs), one table for all items, and the responses in a closed fold.

- **Still shown, unchanged values**, now in one table:
  - tubes 250 / 198 / 52 / 0;
  - bottles 60 / 40 / 20 / 0;
  - cryovials 30 / 20 / 10 / 0.
  
  The figures, the 2 safe stops (now the table's footnote) and the three kept clips' figures (20°, 0.88 mm; 8 of 12, 37 cm, 4 tubes, 1.12 mm; 0.81 mm) are unchanged. So are the "Every Transfer" 0.3 mm in the fold and the 50 mL / 15 mL labels.
- **No longer shown since A130:**
  - 340 and 910 (H1, H2: the old lead);
  - 550 test transfers and the 300 clean transfers / no false stops (row 105);
  - the per-failure outcome bars for every item (50 / 49 / 1 per tube failure; 20 per bottle failure; 10 per cryovial failure);
  - the "N each" sub-lines;
  - the Missing Tube and Weak Grip in the Lift clips and their figures (including 0.09 mm).
  
  Their rows above stay as the record.
- **Clips kept,** with files, posters and captions unchanged: `clip_slip_carry` (Recovers), `clip_moved` (Finds It Again), `clip_dne` (Makes It Safe). A clip is swapped by changing its file name in the `<source>` and `poster`. The caption text is item-specific and would change with it.
- **Files no longer referenced by the page:** `clip_missing.mp4` and `clip_slip_lift.mp4` and their posters are still in `assets/`. They can be removed in a later clean-up.

### A131 (owner, 15 Dec 2026): Handling Problems table simplified; tubes tile sub-line

- The Handling Problems table now has three columns: Item | Failures caused | Outcome.
  - Falcon tubes 250, "198 recovered · 52 made safe";
  - Media bottles 60, "40 recovered · 20 made safe";
  - Cryovials 30, "20 recovered · 10 made safe".
  
  Values are unchanged from A130. The closing line "All caught. 0 silent or unsafe." is kept.
- No longer shown: the "Silent or unsafe" column (its 0s are stated by the closing line) and the footnote "Includes 2 safe stops in which the operator was called" (the 2 safe stops are still counted in the 52).
- The "Each Failure Has Its Own Response" fold is replaced by one line naming the responses (skip, regrasp, straighten, find the holder again, return the item, stop and call the operator). It carries no numbers. The fold's "0.3 mm" offset correction is no longer shown.
- Test Results, tubes tile: the sub-line is now "1000 of each size". "95 re-seated automatically" is no longer shown; its row above stays as the record.

### A132 (owner, 15 Dec 2026): Handling Problems as a counter and split bars

- **Headline:** "340 / 340 failures caught", with "0 silent or unsafe" under it.
  - 340 = 250 (Falcon tubes) + 60 (media bottles) + 30 (cryovials), the "failures caused" figures of A130 and A131.
  - The same total appeared before A130 as "340 failures caused on purpose" (row H1).
  - "Caught" = recovered + made safe: 198 + 52 + 40 + 20 + 20 + 10 = 340. With 0 silent or unsafe, every caused failure is caught.
- **Three split bars, one per item.** Each bar is 100 % of that item's caused failures; the per-item figures are unchanged:
  - Falcon tubes 250: 198 recovered (79.2 %) · 52 made safe (20.8 %);
  - Media bottles 60: 40 recovered (66.7 %) · 20 made safe (33.3 %);
  - Cryovials 30: 20 recovered (66.7 %) · 10 made safe (33.3 %).
  
  The percentages only set bar lengths; they are not printed.
- The three-column table is replaced by these. No value changed.

### A133 (owner, 15 Dec 2026): the caused failures explained

Text only; no number added or changed. 340 is the existing total (A132: 250 + 60 + 30).

- **Kinds of problem named in the lead line.** These are the fault kinds in the reviewed runs' `cases.jsonl`:
  - tubes, T023 V2: slip in the lift, slip in the carry, moved, missing, blocked;
  - bottles, T039c: missing, blocked, moved;
  - cryovials, T039e: missing, blocked, moved.
  
  "Items slipping in the gripper" covers the two slips, "holders moved" covers moved, and "occupied slots" covers blocked. There is no wrong-item fault in these runs, so "wrong items" (in the task text) is not on the page.
- **"Made safe" explained** as "did not force it; put the item back or stopped safely, and told the operator why". Of the 82 made-safe cases (52 + 20 + 10):
  - 80 are `returned_reported`: returned to its own slot, operator notified, and the job goes on (A117 addendum);
  - 2 are tube `safe_stop` cases (rows 75 to 83).
  
  So the task's "stopped safely and called the operator" describes only the 2.
- **"None caused harm"** rests on the 0 silent or unsafe outcomes (rows 91, E4, E10).

### A134 (owner, 15 Dec 2026): "caused on purpose" opening and why made safe matters

Text only; no number added or changed.

- **Takeaway:** now says the problems were caused on purpose, and puts the outcomes in the past tense. Its claims rest on the existing figures:
  - every one detected (340 of 340, A132);
  - nothing forced, nothing unnoticed (0 silent or unsafe, rows 91, E4, E10).
- **Panel lead line:** shortened. It names the same fault kinds as A133.
- **New "Why making it safe matters" note** under the bars. The cracked tube and the spilled sample are the reason to make it safe. They are general lab facts, not run results: the simulation does not model breakage.
- **"Putting the item back and telling the operator costs only a short trip back"** is checked on main against the 80 `returned_reported` cases (T023 V2 50, T039c 20, T039e 10):
  - all `returned_seated` true;
  - every outcome starts "operator notified: destination ... occupied, tube returned to its source slot";
  - `robot_contact_steps` 0 in all 82 made-safe cases, and `max_neighbour_move_mm` at most 0.01.
  
  The task's "a few seconds" was not used: the whole returned cycle is 4.3 s to 15.9 s (`cycle_s`; cryovials are the slowest), so no time figure is printed.

### A135 (owner, 15 Dec 2026): the made-safe note as one bold sentence

Text and style only; no number added or changed. The A134 note is now one bold sentence in plain panel text, with no tint or amber rule: "Making it safe protects the sample: forcing a tube, bottle or vial into an occupied slot can break it and spill a sample that may be irreplaceable or hazardous."

- The sentence now names all three items. The made-safe cases do cover all three: 52 tubes (T023 V2), 20 bottles (T039c) and 10 cryovials (T039e).
- Breaking and spilling remain the reason to make it safe. They are general lab facts, not a simulated result: the simulation does not model breakage.
- The A134 claim "costs only a short trip back" is no longer on the page. Its check stays in the A134 note as a record.

### A136 (owner, 15 Dec 2026): made-safe sentence shortened

Text only; no number added or changed. The bold sentence under the bars is now "Why it matters: forcing an item into an occupied slot can break it and spill an irreplaceable sample." "Item" covers all three items (the A135 note). As in A135, breaking and spilling are the reason to make it safe, not a simulated result.

### A137 (owner, 15 Dec 2026): "Why made safe matters"

Text only; no number. The bold sentence under the bars now starts "Why made safe matters:" (was "Why it matters:").

**A137 addition (owner):** the Made safe key line now reads "Made safe: nothing was forced. The item went back, the operator was told why, and the robot carried on with the job (2 of 82: a safe stop instead)."

| # | Section | Value on page | Meaning | Source | Recomputed | Match |
|---|---|---|---|---|---|---|
| MS1 | problems (key line) | 82 | made-safe cases, all items | 52 (T023 V2) + 20 (T039c) + 10 (T039e), `class` `returned_reported` or `safe_stop` | 82 | yes |
| MS2 | problems (key line) | 2 | safe stops among them (the operator was called; the job did not carry on) | T023 V2 `cases.jsonl` `class` `safe_stop` | 2 | yes |

- The rest of the line, "the item went back, the operator was told why, the robot carried on", holds for the other 80 (`returned_reported`):
  - `returned_seated` is true;
  - the outcome starts "operator notified";
  - `follow_up` ok (A117 addendum).
- "Nothing was forced": `robot_contact_steps` is 0 in all 82 (A134 check).

### A126 (D105, 15 Dec 2026): the AI agent section returns

Section `#agent` is back where it was before A110 (between Handling Problems and Test Results). It has four result tiles, all `TBD` until the T044 review gives the numbers: normal conditions (%), heavy camera noise (%), wrong confirmations (count), and against the earlier agent on the side cameras (×). Sources: D105, D104, `docs/reviews/T043-review.md`, and `docs/reviews/T044-review.md` once it is written. There is no "passed every test" claim. Not for merging until the numbers are in.

**A126 numbers filled in (15 Dec 2026)** from T044, run `benchmark/runs/20261215-1417-T044/` (merged), review `docs/reviews/T044-review.md`. Each value was recomputed from the run's `report.md` and `tables.txt`.

| # | Section | Value on page | Meaning | Source | Recomputed | Match |
|---|---|---|---|---|---|---|
| AG1 | agent | 99.35 % | out-of-place items flagged, normal conditions | T029 set, v5, pooled clean / pose / bright / colour / liquid: 639 + 638 + 639 + 639 + 639 | 3194 / 3215 = 99.347 % | yes |
| AG2 | agent | 3194 of 3215; earlier agent "missed none" | sub-line — **"missed none" no longer shown since A144 (owner); 3194 of 3215 still shown** | as AG1; v4 easy pooled 3215 / 3215 | 3215 / 3215 | yes |
| AG3 | agent | 96–97 % | flagged under heavy camera noise | T029 depth1 620, depth2 623, combined 619, each of 643 | 96.4 %, 96.9 %, 96.3 % | yes |
| AG4 | agent | 96.6–97.2 % | earlier agent, same conditions — **no longer shown since A144 (owner)** | T029 v4: depth1 624, depth2 625, combined 621, of 643 | 97.0 %, 97.2 %, 96.6 % | yes |
| AG5 | agent | 0 in 6706 | harmful errors: confirmed poses more than 10 mm off, plus marks read wrong | report B1, B3 (k = 0, n = 6706: T029 5334 + k1 739 + n10 358 + f15 275) | 0 + 0 of 6706 | yes |
| AG6 | agent | 10 mm | pose-error bound | report B1 | 10 | yes |
| AG7 | agent | 3 extra holders, all with the arm over the rack | extra holders confirmed | report B2: k1 scenes 127 and 220, f15 scene 127, all "arm over" | 3 / 6706 = 0.045 % | yes |
| AG8 | agent | 2 × | as much caught as the earlier agent — **no longer shown since A139 (owner)** | B6, out of place flagged, clear of the arm: k1 90.5 / 40.7, n10 89.6 / 44.8, f15 90.7 / 38.8 | 2.22, 2.00, 2.34 (all at least 2) | yes |
| AG9 | agent | 90–91 % against 39–45 % | sub-line — **no longer shown since A139 (owner)** | as AG8 | v5 89.6–90.7 % (shown as 90–91); v4 38.8–44.8 % (shown as 39–45) | yes |
| AG10 | agent | 6706 | holders tested (footer) | as AG5 | 6706 | yes |
| AG11 | agent | 133,721 | parameters (network figure title) | `supervisor/agent_id_v5_model.json` `params` 133721; recomputed from `supervisor/agent_id_v5.py` (main 7d8c863), `build_idnet` / `IdNet`: conv 3408 + 14016 + 34848 + 64896, sizes 224, combined 15456, outputs 679 + 194 | 133721 | yes |
| AG12 | agent | 64 × 64; 7 channels | camera crop (figure) | `CROP = 64`, `N_CH = 7` (height, valid, r, g, b, mask, corner-camera cells; `make_crop`) | 64, 7 | yes |
| AG13 | agent | 16, 32, 48, 64 filters; 32 × 32, 16 × 16, 8 × 8, 4 × 4 | pattern layers 1–4 (figure) | `supervisor/agent_id_v5.py` (main 7d8c863), `build_idnet` / `IdNet`: `block(N_CH, 16)`, `block(16, 32)`, `block(32, 48)`, `block(48, 64)`, each ending in `MaxPool2d(2)` (64 → 4) | as listed | yes |
| AG14 | agent | 128 | summary values (figure) | `forward`: mean and max of the 64 channels, 64 × 2 | 128 | yes |
| AG15 | agent | 6; 32; 96 | size measures, their layer, combined layer (figure) | `N_FEAT = 6` (`_features`: max height, 90th-percentile height, length, width, area, height above floor; shown as height, length, width, area), `Linear(N_FEAT, 32)`, `Linear(64 * 2 + 32, 96)` | 6, 32, 96 | yes |
| AG16 | agent | 7; 2 | answers: what is it, how does it lie (figure) | `Linear(96, len(lw.CLASSES))`, `sim/labware.py` `CLASSES` (tube15, tube50, bottle100, bottle250, cryovial, other, none = empty); `Linear(96, 2)` (standing, lying) | 7, 2 | yes |

**How the results are worded:**
- Three results that count against the agent stay visible:
  - the earlier agent missed none on the overhead camera (removed from the page in A144 at the owner's request);
  - under heavy noise, the earlier agent was 96.6–97.2 % (removed from the page in A144 at the owner's request);
  - 3 extra holders were confirmed.
- The run's own verdict is not printed: it is a fail on two of its rules, B4 and B5, and the owner rule is no pass/fail words.
- "Harmful" follows the review: confirmed poses more than 10 mm off and marks read wrong. The 3 extra holders are listed beside it, not hidden.
- "Using both depth cameras": the k1, n10 and f15 sets render both D455s (`docs/T037-ai-agent-v5.md` line 41), while v4 sees the overhead D455 only. The task said "side cameras"; the page says "both depth cameras".
- 90.5 % in the 90–91 range is shown rounded; 89.6 % is shown as 90.

### A138 (owner, 15 Dec 2026): Made safe key line in the owner's wording

Text only; no number changed. The line now reads "Made safe: the item went back, and the robot carried on with the job and notified the operator (2 of 82 stopped safely instead)." Its sources are unchanged:

- 82 and 2: rows MS1 and MS2;
- went back, carried on, notified: the 80 `returned_reported` cases (A137 addition).

"Nothing was forced" left this line; it remains in the takeaway, backed by the A134 check.

A139 (owner): the AI agent tile “2 × as much caught as our earlier agent” and its sub-line left the page (AG8, AG9: 2 ×; 90–91 %, 39–45 %); the other three tiles keep their values and now sit in one row. No other number changed.

A140 (owner): the AI agent network figure (inline SVG) under the AI agent results; its numbers are AG11–AG16, traced to `supervisor/agent_id_v5.py` and `supervisor/agent_id_v5_model.json` on main. The figure draws only a sample of nodes and lines. No other number changed.

A141 (owner, approved 15 Dec): the Operating the Cell frame loads `assets/demo/index.html`, the interactive demo with all items (Falcon tubes 15 and 50 mL, media bottles 100 and 250 mL, cryovials), copied unchanged from `benchmark/runs/20261215-2010-T045/demo/` (reviewed in `docs/reviews/T045-review.md`). Its 15 files match `demo-manifest.json` byte for byte (SHA-256 of each, and the manifest's own, in `REPRODUCE.md`); 2,878,069 bytes with the manifest. `assets/replay/` (the earlier tube-only replay, 7.3 MB) left the page, since nothing else used it. The page text has no number from the demo; no number changed.

A142 (owner, D106): all three items handle any layout (T039k, `benchmark/runs/20261215-2215-T039k`, review `docs/reviews/T039k-review.md`). The Test Setup line now says tube racks, bottle plates and cryovial racks go anywhere the robot can reach, all three tested on random layouts. The cryovial figures move from T039f (`benchmark/runs/20261214-1432-T039f/clean_cryo2/`, 1000 transfers) to T039k's default-layout clean part (`clean_default/`, 100 transfers), recomputed from `jobs.jsonl`: placed 1000 / 1000 → 100 / 100 (D5, D15); mean 0.19 → 0.19 mm (0.1889 → 0.1891; D6, D16); worst 1.03 → 0.51 mm, limit 1.5 (D7, D17); mean time per cryovial 7.4 → 7.4 s (`cycle_s` 7.369 → 7.372; D8, D18; the task's 7.17 s is `robot_cycle_s`, which the page has never shown); zero failures in 100 (D19). Not changed: the cryovial fault figures in Handling Problems (30; 20 recovered, 10 made safe), which the task does not cover.

A143 (owner report): the demo's `app.js` is the fixed `operator_ui/app/app.js` from main (fbcb95d), so presses of Start, Pause and Stop are no longer lost; `demo-manifest.json` updated to match. No text and no number on the page changed.

A144 (owner): no "earlier agent" text remains on the page. The heavy-noise tile loses "Our earlier agent: 96.6–97.2 %." (AG4), and "A stress test beyond a well-set-up camera." stays. The normal-conditions tile loses "Our earlier agent, built for this camera alone, missed none." (AG2), and "3194 of 3215, overhead camera." stays. Of the three results that count against the agent, only the 3 extra holders confirmed is still shown. No other number changed.

A145 (owner): the Timeline row at the end of Built for Deployment ("about two months from hardware order to a validated cell…", row 210) is removed. No other number changed.

### A146 (owner, 16 Dec 2026): the T047b videos

The top tube video, and Handling Problems clips 2 and 3, are the official T047b renders (`benchmark/runs/20261216-0446-T047b`, review in commit f38804c). Clip 1 (Weak Grip in the Carry) and its rows 112–117 are unchanged. Rows 118–137 (the tube Rack Moved and Destination Not Empty clips) are no longer shown. The top video's 10 tubes per job and 2× speed (rows 15, 16, 19, 20) still hold: T047b `hero/hero.json` replays T016-15 and T016-50 clean job 0 (10 transfers each), and the on-screen titles read "10 tubes · 2× speed". New occurrences, each in the caption and again in the video's `aria-label`, recomputed from the source records:

| # | Place | Value | What | Source | Recomputed | Match |
|---|---|---|---|---|---|---|
| V1 | clip-moved | 250 | bottle size, mL | T039c `faults_bottle250/cases.jsonl` moved 0 `item` bottle250 | 250 | yes |
| V2 | clip-moved | 4 of 6 | bottles placed before the plate was moved, of the job | T039c `faults_bottle250/cases.jsonl` moved 0 `params.move_after` 4, `params.transfers` 6 | 4, 6 | yes |
| V3 | clip-moved | 90 | plate move, cm | T039c `faults_bottle250/cases.jsonl` moved 0 `params.centre_m` (0.586, 0.1004) against the layout's `b250_dst` (0.0, −0.58) m: 0.898 m | 90 | yes |
| V4 | clip-moved | 4.7 | plate turn, degrees | T039c `faults_bottle250/cases.jsonl` moved 0 `params.yaw_deg` 4.666 (`yaw_nominal_deg` 0) | 4.7 | yes |
| V5 | clip-moved | 2 | bottles placed after the move | T039c `faults_bottle250/cases.jsonl` moved 0 `transfers[4:]`, 2 entries, both seated | 2 | yes |
| V6 | clip-moved | 0.70 | worst placement of the bottles placed after the move, mm | T039c `faults_bottle250/cases.jsonl` moved 0 `transfers[4:]` `seat_xy_err_mm` 0.70, 0.30 | 0.70 | yes |
| V7 | clip-moved | 6 | bottles placed in all | T039c `faults_bottle250/cases.jsonl` moved 0 `placed` 6, `placed_seated` 6; on screen "all 6 placed" | 6 | yes |
| V8 | clip-dne | 2 | cryovial size, mL | T039e `faults_cryo2/cases.jsonl` blocked 0 `item` cryo2 | 2 | yes |
| V9 | clip-dne | 0.62 | returned cryovial, distance from its own slot centre, mm | T039e `faults_cryo2/cases.jsonl` blocked 0 `returned_seat_xy_err_mm` 0.62 (`class` returned_reported, `returned_seated` true) | 0.62 | yes |
| V10 | clip-dne | 0.35 | the next cryovial's placement, mm | T039e `faults_cryo2/cases.jsonl` blocked 0 `follow_up.seat_xy_err_mm` 0.35 (`seated` true) | 0.35 | yes |

- Sources: T039c `faults_bottle250/cases.jsonl` moved 0 is in `benchmark/runs/20261211-1339-T039c/`; T039e `faults_cryo2/cases.jsonl` blocked 0 is in `benchmark/runs/20261214-1211-T039e/`. The T047b `replay_check.json` of each clip names the same case and says `matched`, with setup matched.
- The bottle case's overall worst placement is 0.86 mm (`seat_xy_err_mm_max`, before the move); the caption gives only the bottles placed after the move, as the old tube clip did.
- The record's `word` is "recovered" for the cryovial case, but its `class` is `returned_reported`, which the page calls Made Safe (the cryovial went back, the operator was notified). The task asks for Made Safe, and the clip's own end line says "Made Safe".

### A148 (owner, D103, 16 Dec 2026): layout slider in Test Setup

A 3-image slider sits under the "Your layout, not ours" line, with the task's captions in the task's order. Its only numbers are item sizes, which are labels: 50 (mL tubes), 250 (mL bottles) and 2 (mL cryovials). Each matches the job its still replays (T048 `report.md`): T039j `clean_tube50`, T039h `clean_bottle250` and T039k `clean_random` (cryo2). The alt texts describe only what each image shows. No other text and no other number changed.

### A149 (owner, 16 Dec 2026): "The Tube Cell at the Start" removed

The whole card in Test Setup (title, image, caption) left the page, and with it rows 141–145: 15 and 50 in the alt text, and 15, 50 and 36 tubes in the caption. No other text and no other number changed.

### A150 (owner, 16 Dec 2026): the layout line mentions the AI agent

The Test Setup takeaway adds one sentence: "If a bottle plate or cryovial rack is moved during a job, the camera finds it in its new place and the robot carries on; for bottle plates, the AI agent confirms which plate it is." It has no number. The claim is traced as follows (corrected task, main ca91c8c):

| # | Claim | Source | Checked |
|---|---|---|---|
| L1 | a moved bottle plate is found again and the job goes on | T039c `faults_bottle100` and `faults_bottle250` `cases.jsonl`, kind moved: 20 of 20 `class` completed, each relocation `result` relocated | yes |
| L2 | for bottle plates, the AI agent confirms it | `tools/t034_recover.py` `V5_RELOCATE = True`, `TAB_TYPES = ("plateB100", "plateB250")`, `relocate` (v5 find and agree check, side-tab read); the 20 T039c bottle moved cases have `search.v5_used` true | yes |
| L3 | a moved cryovial rack is found again by the camera and the job goes on | T039k `faults_default` and `faults_random` `cases.jsonl`, kind moved: 20 of 20 `class` completed, relocation by the grid fit only (no v5 fields) | yes |
| L4 | the line does not say the AI agent checks tube racks | `tools/t007*.py` `AGENT_ID = False` (the tube cell's job start does not use the agent) | yes |

The older T039c `faults_cryo2` moved cases (7 completed, 3 safe stops) predate T039k's cryovial layout work. The page's cryovial claim rests on T039k, the reviewed run for any layout (A142).

### A151 (owner, 16 Dec 2026): the layout line states the AI agent's role

This replaces A150's line (corrected task, main 9ccabbe). The A150 rows L1 and L3 still hold, and L2 is no longer shown: the line no longer says the AI agent confirms bottle plates. The line has no number. Each claim is traced as follows:

| # | Claim | Source | Checked |
|---|---|---|---|
| L5 | the AI agent uses a second depth camera; it identifies every holder and item on the bench and flags anything out of place | T044 `benchmark/runs/20261215-1417-T044/report.md`: B4 (overhead camera, 3194 of 3215 out-of-place items flagged) and B6 (both cameras, clear of the arm: 919/1015, 475/530, 353/389 flagged). **Since A173** the page states this as a test, not as something done in each job; in jobs v5 only helps find a moved bottle plate (L1, L2, L9) | yes |
| L6 | it only advises; fixed rules decide what the robot does | the AI section's "The AI Only Advises" card; `tools/t034_recover.py` `relocate` (v5 read only; its pose is used only where it agrees with the grid fit) | yes |
| L7 | a moved holder is found in its new place and the robot carries on, or stops safely if it cannot be sure | tube racks: T023 V2 `cases.jsonl` kind moved, 49 of 50 `completed`, 1 `safe_stop` (moved 19: rack relocated, "half turn ambiguous"; `report.md` lines 72–73, 93). Bottle plates: T039c `faults_bottle100` and `faults_bottle250` moved, 20 of 20 completed. Cryovial racks: T039k `faults_default` and `faults_random` moved, 20 of 20 completed. In all, 89 of 90 carried on, 1 stopped safely, 0 unsafe. | yes |
| L8 | the line does not say the AI agent ran in the random-layout tests | wording check: the random-layout sentence names only the three items | yes |

### A152 (owner, 16 Dec 2026): shorter layout line

The line now reads: "Your layout, not ours. Place racks and plates anywhere the robot can reach. The camera checks the layout before each job. The AI agent identifies every item and holder on the bench. If a holder is moved, the robot finds it and carries on, or stops safely." It has no number.
- The claims are those of A151. L5 (the AI agent identifies every item and holder) and L7 (a moved holder is found again; 89 of 90 carried on, 1 stopped safely) still hold. L6 ("it only advises; fixed rules decide") left this line; the AI section still says it.
- The camera check and the AI sentence are two separate sentences. The Main Reviewer agreed to this split from the task's text, so the line does not imply that the AI agent runs at each job start: the tube cell's job start does not use it (t007 `AGENT_ID = False`), and the item cell uses v5 only to find a moved bottle plate again (`tools/t034_recover.py` `TAB_TYPES`).
- "All three were tested on random layouts" left the page (A125/A142 row marked). The random-layout runs (T039j, T039h, T039k) stay recorded, and the slider's captions still say "in a layout drawn at random".

### A153 (owner, 16 Dec 2026): overview picture as the slider's first image

The first slide is now the T050 static overview (no job replayed). Its caption's numbers are product sizes, which are labels: 15 and 50 (mL tubes), 100 and 250 (mL bottles) and 2 (mL cryovials). Each matches a holder shown in the picture (`overview.json`: rack15, rack50, plateB100, plateB250, rackSBS24 with their items). The A148 caption "50 mL tubes, racks in a layout drawn at random" (its 50) is no longer shown. No other number changed.

### A154 (owner, 16 Dec 2026): the 12-holder overview (T050b)

The slider's first image is now the T050b static overview, under the caption "Everything the robot handles: full holders in front, empty ones behind". The caption has no number. The A153 caption's size labels (15, 50, 100, 250, 2) are no longer shown; the alt text names the same sizes as labels, matching the holder types in T050b `overview.json` (rack15, rack50, plateB100, plateB250, rackSBS24). No other number changed.

### A155 (owner, 16 Dec 2026): the one-row overview (T050c)

The slider's first image is now the T050c static overview. The caption is unchanged and has no number. The alt text names the sizes as labels (2, 15, 50, 100 and 250 mL), matching the holder types in T050c `overview.json`. No other number changed.

### A156 (Main Reviewer check, owner asked, 16 Dec 2026): System Overview AI Agent box

The box text "Reports only." is now "…helps find a moved bottle plate. Never decides alone.", and the diagram's long description says the same. There is no number in it.

| # | Claim | Source | Checked |
|---|---|---|---|
| L9 | the AI agent helps find a moved bottle plate | `tools/t034_recover.py` `relocate`, `V5_RELOCATE = True`, `TAB_TYPES = ("plateB100", "plateB250")`; T039c `faults_bottle100` and `faults_bottle250` moved, 20 of 20 with `search.v5_used` true | yes |
| L10 | it never decides alone | the robot uses the camera's grid fit, and only where it agrees with v5 within `V5_AGREE_M` 0.005 m and `agree_deg` (`relocate`, lines 449–452); "Combine Checks": camera and AI can stop a step, never approve one | yes |

To fit the longer text, the box's lines are 16 px apart instead of 18, in six lines in place of five. The box, the font size and every other box are unchanged. The widest line measures 126.8 px in the 150 px box.

### A157 (owner, 16 Dec 2026): new intro line

The intro under the title now reads "Hands-free labware transfer: every tube, bottle and cryovial placed, checked and logged, and made safe when something goes wrong." It has no number. Its claims are the earlier line's (task `docs/tasks/A157-intro-line.md`):
- placed and checked: the top card's tiles (2000 / 2000, 2000 / 2000, 100 / 100 placed correctly) and Eight Checks per Transfer;
- logged: every job writes a report (Operating the Cell; the System Overview's Log box);
- made safe when something goes wrong: Handling Problems (340 of 340 caught; recovered or made safe, 0 silent or unsafe).

### A158 (owner, 16 Dec 2026): "Try it in the demo" buttons removed

The three buttons under the top card's item panels left the page, with their CSS (`.app-cta`, `.app-try`) and their script. The demo comes right after the card. The demo's own `?item=` and postMessage hooks inside `assets/demo/` are unchanged. No number changed.

### A159 (owner, 16 Dec 2026): no check marks; outcome label colours

The two "✓" marks before "Recovered:" in the Handling Problems outcome cards are removed; the page has no ✓ left, and the demo's files have none. In the three outcome cards, the "Failure:" labels are dark red (#a12a2a light, #ef8a8a dark) and the "Recovered:" labels green (#44703b light, #8fcf9c dark). Only the labels are coloured. On the card background (#fbfaf6 light, #141d2a dark) the contrast is 6.98, 5.54, 7.00 and 9.34 : 1, all at least 4.5 : 1. "Made Safe:" keeps its amber border and its ■ mark. No number changed.

### A160 (owner, 16 Dec 2026): Made Safe label without the ■ mark

The ■ before "Made Safe:" in the Destination Not Empty card is removed, along with the `.oc-mark` CSS, which nothing else used. The "Made Safe:" label is now amber, as "Failure:" and "Recovered:" are coloured (A159). Light mode uses #8f5f00, a darker shade of the page's #c98b16, because #c98b16 gives only 2.8 : 1 on the card; #8f5f00 gives 5.28 : 1. Dark mode uses #e0a93e (8.0 : 1 on #141d2a). The colour key under the clips is unchanged. No number changed.

### A161 (owner, 16 Dec 2026): the Layout screen result

Source: run `benchmark/runs/20261216-1018-T049b` (`summary.json`, `report.md`) and its review `docs/reviews/T049-review.md` (PASS), both on main ee48f8a.

A result line goes under the layout takeaway: "On 15 layouts drawn at random, three for each tube, bottle and cryovial size, every item was placed in its slot. A layout the robot cannot work with is refused with a plain message, and a bottle plate or cryovial rack more than 1 cm from its place is reported before anything moves."

| # | Place | Value | What | Source | Recomputed | Match |
|---|---|---|---|---|---|---|
| LY1 | setup | 15 | random layouts, all accepted and done (in the takeaway since A170: "on 15 random layouts, every item reached its slot") | `summary.json` `b`: 3 accepted for each of tube15, tube50, bottle100, bottle250, cryo2; each `end` done, `clean` true, `unconfirmed` 0; `n_refused` 0 | 15 | yes |
| LY2 | setup | three | layouts per item size (written out) — **no longer shown (marked in A173)** | `b.<type>.n_accepted` 3 for each of the 5 types | 3 | yes |
| LY3 | setup | (every item placed in its slot) | items moved and seated | `b`: 180 of 180 moved, every `end` done; `safety_check.txt`: all items reported moved seated in their named slot | 180 / 180 | yes |
| LY4 | setup (no longer shown since A170, owner) | (refused with a plain message) | bad layouts | `c.static`: too close, out of reach, off the spots, each refused with its own plain text; `c.job_refused` refused before any move; `c.code_words` [] | 3 of 3 | yes |
| LY5 | setup | 1 | cm from its place: reported before anything moves — **no longer shown (marked in A173)** | `d`: every offset of +15, +20 and −20 mm (18 jobs: bottle100, bottle250, cryo2; standard and drawn) has `attempted` false, `reported_at_start` true and `moved` 0. The check's own text says "more than 10 mm from its place". At +10 mm, both outcomes occur (done on the standard layout, reported on the drawn one), so the line says "more than 1 cm". | 18 of 18 | yes |

- **Scope:** the offset test (part d) covers bottle plates and cryovial racks only, not tube racks, so the line names "a bottle plate or cryovial rack" and not "a holder".
- **"Unsafe":** the task's example said "Unsafe layouts are refused". The line says "A layout the robot cannot work with" instead, because one of the three refused cases (off the marked spots) is not itself unsafe.
- **Cell Plan box:** "Holder positions," becomes "The operator’s layout,", and the diagram's long description now says "the operator’s layout, slots, job list". There is no number in it.

### A162 (owner, 16 Dec 2026): layout wording, set up once

- **Takeaway:** the bold lead is now "Set up once, your way." and the first sentence is now "Place racks and plates where they suit your lab, within the robot’s reach." The rest is unchanged. There is no number in it.
- **Result line, LY4:** "A layout the robot cannot work with is refused with a plain message" becomes "Holders placed too close together, out of reach or off the marked spots are refused with a plain message". These are exactly the three static cases of T049b part c (`summary.json` `c.static`: too close, out of reach, off the spots), each refused with its own plain text.
- **Why:** a later development run found one accepted layout that the robot could not finish (it stopped safely), so the line no longer claims that every layout the robot cannot work with is refused.
- **Other rows:** LY1–LY3 and LY5 are unchanged, and so are their sources.

### A165 (owner, 17 Dec 2026): the demo with the Layout screen

- **Demo:** `article/assets/demo/` is replaced by `benchmark/runs/20261216-2323-T052d/demo/`, copied unchanged (reviewed in `docs/reviews/T052d-review.md`, pass). Its 22 files match `demo-manifest.json` byte for byte (SHA-256 of each, and the manifest's own, in `REPRODUCE.md`); 3,226,737 bytes with the manifest, against 2,878,069 before. Visitors can now open the Layout screen and run a job on one of two recorded random layouts (from T052c's recording).
- **Unchanged files:** data-15, data-50, data-cryo2, data-bottle100, data-bottle250, engine.js, style.css, report-css.js and the licence are byte-identical to the T045 copy. The new `app.js` contains the A143 Start-button fix, so the separately updated `app.js` and manifest of A143 are no longer needed.
- **Page text:** unchanged. The Operating the Cell takeaway does not name the item screens, and the Test Setup layout line and the A161/A162 result line already describe the Layout screen. No number changed.
- **Defect found in the A165 check (not fixed here: the demo is copied unchanged):** on the report screen the six summary tiles (Moved, Not moved, Notices, Stops, Working time, Waited for you) all sit at one spot over the first rows of the table, because the new Layout-screen rule `.tile { position: absolute; … }` (`app.css` line 130) also matches them. T045's demo showed them in a row. Recorded as N13 in `NEEDED.md`; this branch should not be merged until a fixed demo replaces it.
- **Fix (T052e, 17 Dec 2026):** `article/assets/demo/` is now `benchmark/runs/20261217-0546-T052e/demo/`, copied unchanged (review `docs/reviews/T052e-review.md`, pass). Against T052d's copy only `app.css` (the Layout-screen tile rule scoped) and `demo-manifest.json` changed; the other 20 files are byte-identical. All 22 files match the manifest; 3,226,902 bytes with it. The report screen's six summary tiles sit in a row again; N13 is closed. No page text or number changed.
- **Second defect found in the A165 check (T052e, not fixed here):** in the article's dark theme (and for visitors whose system is set to dark) the demo's new dark display shows the report's summary numbers near-white on white tiles, because `style.css` `.tile { background: #fff }` has no dark rule; the message dialogs (`.dialog`) look the same in the CSS. Recorded as N14; this branch should not be merged until a fixed demo replaces it.
- **Dark display fixed (T052g, 17 Dec 2026):** `article/assets/demo/` is now `benchmark/runs/20261217-0629-T052g/demo/`, copied unchanged (review `docs/reviews/T052g-review.md`, pass). Against T052e only `app.css` (dark colours for the report tiles, dialogs, plate and rack labels, table header, check result and Stops caption) and `demo-manifest.json` changed; the other 20 files are byte-identical to the T052d and T052e copies. All 22 files match the manifest; 3,227,756 bytes with it. The A165 contrast scan (every visible text against its background, 3:1 needed) finds nothing below 3:1 on the Job, Check, Run, Paused, Layout and Report screens in light or dark, apart from a white "!" on the striped "Other bottle" marker, which the scan cannot measure (its background is a gradient). N14 is closed. No page text or number changed.

### A166 (owner, 17 Dec 2026): page polish, wording only

No number is added or changed. Each new phrase restates a claim already on the page:

- **Built for Deployment, step 02:** "one camera" becomes "two depth cameras", as the AI Agent section ("two depth cameras: the overhead one, plus a second at the corner of the bench"), the System Overview's Vision box ("Overhead and corner depth cameras") and the Test Setup components (Overhead Camera, Corner Camera) already say.
- **Menu:** "AI Agent" links to `#agent`, between Problems and Results. It is a link, not a claim.
- **How the Robot Moves, row "Cameras":** "the overhead and corner depth cameras look at the whole bench" before each job (AI Agent section: "One look at the whole bench with two depth cameras"; Test Setup layout line: "The camera checks the layout before each job"); "looks at each slot before the pick and checks each item is seated after the place" (AI section: "the look before each pick … and the seated check"; Eight Checks: 01 Source, 07 Seated).
- **How the Robot Moves, row "AI Agent":** "Names every holder and item from both cameras and flags anything out of place before the robot moves; it helps find a moved bottle plate" (System Overview's AI Agent box: "Identifies every holder and item from both cameras; flags what is out of place; helps find a moved bottle plate"; AI section: "anything out of place is flagged before the robot moves"); "It only advises: fixed rules decide every move" (AI section: "The AI Only Advises. Fixed rules decide what the robot does").

### A164 (owner, 19 Dec 2026): the demo with the validated layouts, and two text fixes

- **Demo:** `article/assets/demo/` is now `benchmark/runs/20261219-1224-T052j/demo/`, copied unchanged (review `docs/reviews/T052j-review.md`, pass). Its 24 listed files match `demo-manifest.json` (size and SHA-256, each in `REPRODUCE.md`); 6,781,144 bytes with the manifest, against 3,227,756 before.
- **Layouts listed:** 15 and 50 mL tubes: Standard layout, Random layout 1. Cryovials, 100 and 250 mL bottles: Standard layout, Random layout 1, Random layout 2. The tubes' Random layout 1 on the screen is the recording `tubes-layout-2` of T052i; `tubes-layout-1` is left out (manifest `left_out`), because some of its transfers ended with the operator called (`docs/reviews/T052i-review.md`).
- **Test Setup, new sentence:** "In the demo above, each item type has the standard layout and one or two random layouts on which every recorded move was completed." Source: the T052i review's scan of the recorded transfers: tube layout 2, 3735, all placed; item layouts 1 and 2, 484 and 488, all placed. "Above", not the task example's "below": the demo comes before Test Setup on the page. "One or two", because tubes have one random layout and the other items two. Some recorded moves include a second placing (for example 250 mL bottle A1 on Random layout 2); each ends placed. The 15 layouts of LY1 are a separate test, not the demo's layouts.
- **AI sentence (replaces L5's wording in the takeaway):** "The AI agent identifies the items and holders on the bench, and every pick is checked again before it happens." The second half restates the look before each pick (AI section; Eight Checks, 01 Source). No result number changed.
- **Page check (1440 x 900, light and dark; offline check):** standard 100 mL job 6 of 6, 15 mL on Random layout 1 24 of 24, 250 mL on Random layout 2 6 of 6, all to the report; the lists are exactly those above for all five types; banned words 0; console errors 0; the demo reaches the job screen with `DecompressionStream` removed before load. No sideways overflow at 1440 or 390.
- **Contrast scan:** one flag, in light: the white "!" on the striped "Other bottle" / "Other tube" marker of the Run screen, which the scan reads as white on white because it cannot read a gradient (the same marker as in A165). Worked out from its two stripe colours in `style.css` (#3a4855, #6f7d89), it is 9.38 : 1 and 4.22 : 1, so nothing is below 3 : 1.

### A167 (owner, 19 Dec 2026): shorter Test Setup text

Text only: no number, demo file or media changed. The bold lead "Set up once, your way." stays.

- **Takeaway now:** "Place racks and plates where they suit your lab, within the robot’s reach. Before each job, the cameras check the layout and the AI agent identifies the items and holders. Every pick is checked again, and if a holder is moved, the robot finds it or stops safely." It replaces the A164 AI sentence; the claims and their sources are the same.
- **Result line now:** "On 15 layouts drawn at random, every item was placed in its slot. A layout with holders too close together, out of reach or off the marked spots is refused with a plain message. Try the standard and random layouts in the demo above."
- **Rows:** LY1, LY3 and LY4 still hold and stay on the page. LY2 (three layouts per size) and LY5 (a bottle plate or cryovial rack more than 1 cm from its place is reported) are no longer on the page; their evidence is unchanged.
- **Removed from A164:** the sentence saying that every recorded move in the demo's layouts was completed. The new last sentence only points to the demo.

### A168 (owner, 22 Dec 2026): the demo without the Layout screen

- **Demo:** `article/assets/demo/` is now `benchmark/runs/20261222-0334-T054/demo/`, copied unchanged (review `docs/reviews/T054-review.md`, pass). Its 15 listed files match `demo-manifest.json` (size and SHA-256, each in `REPRODUCE.md`); 2,913,724 bytes with the manifest, against 6,781,144 before (T052j, A164). `data-layouts.js` and the eight recorded-layout files (`data-*--*.js`) are removed; only `data-cell.js`, `index.html` and the manifest changed, and the other files are byte-identical to the T052j copy.
- **Layouts listed:** none. The demo runs every item type on the standard layout and has no Layout button. This replaces the A164 row "Layouts listed".
- **Result line (Test Setup) now:** "On 15 layouts drawn at random, every item was placed in its slot. A layout with holders too close together, out of reach or off the marked spots is refused with a plain message." The sentence pointing to the demo's layouts (A167) is deleted. LY1, LY3 and LY4 still hold; the slider is unchanged.
- **Page check (1440 x 900, light and dark; offline check):** the demo starts; 15 mL job 24 of 24 and 100 mL bottle job 6 of 6, both to the report; no Layout button or the word "layout" on the Job screen of all five types or on the Check, Run and Report screens of the two jobs; banned words 0; console errors 0. No sideways overflow at 1440 or 390.

### A169 (owner, 22 Dec 2026): shorter layout text in Test Setup

Text only: no number, demo file or media changed.

- **Takeaway now:** "Set up once, your way. Place racks and plates anywhere within the robot’s reach. Before each job, the cameras and the AI agent check the layout and every item. If a holder moves, the robot finds it or stops safely."
- **Result line now:** "Tested on 15 random layouts: every item reached its slot. A layout the robot can’t work with is refused, with a clear reason."
- **Rows:** LY1 (15), LY3 and LY4 still hold. The three refused cases of LY4 (too close, out of reach, off the marked spots) are no longer named on the page.

### A170 (owner, 22 Dec 2026): one layout paragraph in Test Setup

Text only: no number, demo file or media changed.

- **Takeaway now:** "Set up once, your way. Place racks and plates anywhere within the robot’s reach; on 15 random layouts, every item reached its slot. Before each job, the cameras and the AI agent check the layout and every item. If a holder moves, the robot finds it or stops safely."
- **Rows:** LY1 (15) and LY3 are now cited in the takeaway. The separate result paragraph is deleted, and with it the refused-layout sentence (LY4) left the page (owner); LY4's evidence is unchanged.

### A172 (owner, 22 Dec 2026): "on any marked spot" in Test Setup

Text only: no number changed. The takeaway now says "Place racks and plates on any marked spot within the robot’s reach; on 15 random layouts, every item reached its slot." (was "anywhere within the robot’s reach"). The wording now matches the evidence: the 15 layouts of LY1 used the marked spots, and LY4 records that a layout off the marked spots is refused.

### A173 (owner, 22 Dec 2026): fixes from the A171 audit

- **Cryovial results (M4):** back to T039f, the run the top-card video replays (job 0, worst 0.58 mm), from T039k (A142). Recomputed from `benchmark/runs/20261214-1432-T039f/clean_cryo2/jobs.jsonl`, 1000 transfers: `placed_ok` 1000 of 1000; mean `seat_xy_err_mm` 0.1889; max 1.03; `limit_xy_mm` 1.5; mean `cycle_s` 7.369. No `actions`, no `tripped`, 0 `robot_contact_steps`, so "Zero failures. No operator calls, no robot contact." still holds. Rows D5 to D8 and D15 to D19. T039f ran the step 12 code; T039k ran the later step 15 code. The cryovial failure counts (30; 20 and 10) come from T039e and are unchanged.
- **AI agent (M1 to M3):** the page no longer says that the AI agent runs before each job. `tools/t007_recovery_check.py` has `AGENT_ID = False`; in jobs, v5 is used in `tools/t034_recover.py` `relocate`, for the bottle plates. The identification and flagging claims are now worded as tests (T044, AG1 to AG7).
- **Camera check before each job:** `operator_ui/runner.py` `precheck` and `run_precheck` use the overhead camera to check that the job's two holders are in their places and that the chosen slots hold the right item and are free at the destination. `Job.start` (`tools/t007_recovery_check.py`) then measures every holder's offset.
- **Corner camera:** used for the search for a moved bottle plate and to see a slot that the arm hides after a bottle plate or cryovial rack was found again (`tools/t034_recover.py`, "corner look").
- **"Recovered" (S1):** 80 of the 258 recovered cases are missing items that were skipped (`outcome` "skipped: source empty": tubes 50, bottles 20, cryovials 10).
- **Rows (S3, S4):** rows whose text left the page are marked. 250 / 198 / 52 are still shown in the outcome bars (A132). L5 now cites T044.

### A174 (owner, 22 Dec 2026): the film at the top, the job videos in Test Results

No figure changed.

- **Film:** the main video is now `assets/cell_film_web.mp4` (`benchmark/runs/20261222-0849-T053b`, reviewed PASS): 44.73 s, 1920x1080, 9,601,210 bytes. It shows tubes, bottles and cryovials being moved. No figure on the page is taken from it.
- **Moved, files unchanged:** `hero.mp4` (tubes), `bottles_job.mp4` and `cryo2_job.mp4` went from the top card to their item's tab in Test Results, under that item's figures. "Top-card video" in earlier entries (for example A173) means these job videos.
- **Top card:** keeps "Choose Your Application" and each item's figures, without videos.

### A174b (22 Dec 2026): sharp poster for the film

No figure changed. The film's poster is now the closing shot (`cell_film_web_e_final.png`) of the same run, `benchmark/runs/20261222-0849-T053b`, instead of the out-of-focus opening frame.

### A176 (owner, 22 Dec 2026): fixes from the A175 audit

No figure changed.

- **Safe by design (M1):** "the arm stays locked while anyone reaches in" is gone; the system does not detect people. The lock after a stop with an item in the gripper, and the operator's "Area clear?" step, are in `docs/T035-design.md` §4. "A safety assessment is part of every installation" is the owner's commitment, not a test result.
- **Why it is safe (M2):** "so a misread image cannot cause a bad placement" is replaced by "never approve one on their own, and the grip and force checks still run if an image is misread".
- **Teach pendant (S5):** "designed for the UR5e teach pendant" in Operating the Cell and in Components. The application has not run on a pendant.
- **Contact (S1) and link preview (S2):** added; the page description uses no figure.

### A177 (owner, 22 Dec 2026): contact line removed

No figure changed. The line "Interested? Contact me on LinkedIn" (A176) and its style rules are removed. The author's name still links to LinkedIn at the top and in the footer.

### A178 (owner, 22 Dec 2026): the live address in the head tags

No figure and no visible text changed.
