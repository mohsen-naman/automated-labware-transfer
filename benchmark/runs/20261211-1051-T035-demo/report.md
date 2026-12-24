# T035 demo (Addendum 3 rerun): official check of the full interactive demo

- **Task:** `docs/tasks/T035-demo-official.md`
- **Date:** 11 December 2026, 10:52 to 12:57 CET (2 h 05 min)
- **Commit:** 76a6ac2 on main, branch `coord/T035-demo-b` (`coord/T035-demo` holds the failed first run). Every output records `dirty: false` and `official: true`.
- **Protocol:** `benchmark/protocols/T035-protocol.md`, Addendum 2 (D1–D7) and Addendum 3. Seed base 35310000, job seed 35310777, `--n 40 --items 30`, `--procs 6` (owner approved), one maths thread per process.
- **Commands:** `docs/T035-design.md` §12.10, steps 1, 1b, 2, 2b, 3, 4, 5 and 6, exactly as written there with `--procs 6`. Steps 2 to 6 ran from `steps2to6.sh`, which first applied §12.10's stop rule to both library summaries.
- **Environment:** MuJoCo 3.8.1, numpy 2.2.6, node v26.3.1, macOS 26.6.2 (25G83), 10 cores. The load average at the start was 15.70 / 13.99 / 15.90.
- **Verdict on D1–D7: pass.** 70 of 70 jobs pass, and the browser check passes in both sessions.

## Library (steps 1 and 1b)

| Library | states | edges | max_branches | log | wall (indicative) |
|---|---|---|---|---|---|
| Tubes | 15L1 53, 15L2 106, 50L1 21, 50L2 40 | 618, 1316, 106, 251 | 3, 3, 2, 2 | [] | 5697.8 s |
| Items | cryo2 13/24, bottle100 7/12, bottle250 7/12 | 78/155, 21/41, 21/41 | 1 for every lane | [] | 524.5 s |

Both are within §12.10's expected ranges. The 50 mL numbers are the larger ones (21 and 40 states).

## Cell drawings (steps 2 and 2b)

- `cell.json`: exported 21 robot bodies and 28 meshes, faces 185489 → 39910. The fk check gave 7.8e-16 m for both values. Size 1.53 MB.
- `cell-items.json`: the same counts; the fk check gave 7.8e-16 m for all three values. Size 1.55 MB.

## Build (step 3)

`demo built …: 15 files, 2.60 MB`, with `descend_turns_differ: []` for every type and load. Body angles before correction were 46.62° (15L1), 48.84° (15L2), 3.43° and 3.42° (50 mL), and 1.17° to 2.49° (items). All are under the 90° refusal limit.

The size is 2.60 MB, above §12.10's indicative "about 2.0 MB" but far under the 20 MB limit. The 15 mL data file is 1.27 MB.

## Real jobs and comparison (steps 4 and 5)

- **Step 4:** 70 lines `exit 0` (j00–j39 and i00–i29) in 16 min. `jobs/jobs.json` records seed base 35310000, job seed 35310777, 70 jobs and `official: true`.
- **Step 5:** `70 of 70 jobs pass; all pass: True`.

| Criterion | Tolerance | Worst of 70 |
|---|---|---|
| D1 exact fields | equal | equal in all 70 |
| D2 each tube boundary | 0.05 s | 0.001 s |
| D2 job end | 0.30 s | 0.001 s |
| D3 robot cycle | 0.05 s | 0.001 s |
| D4 joints | 2.0° | 0.583° |
| D4 tool point | 10 mm | 7.5 mm |
| D5 job and finish time | 0.30 s | 0.001 s |
| D6 report, CSV, printable | equal apart from times | pass in all 70 |

No job failed.

## Browser (step 6)

```
file: ran pass fit pass taps pass targets pass job_screen pass check pass live pass view pass pause pass stop pass swap pass report pass downloads pass local pass words pass items pass hook pass
web: ran pass fit pass taps pass targets pass job_screen pass check pass live pass view pass pause pass stop pass swap pass report pass downloads pass local pass words pass items pass hook pass
size 2.61 MB (limit 20.0), manifest ok; all pass: True
```

## The demo for the article: `demo/` (SHA-256 from `demo-manifest.json`)

The manifest total is 2,601,983 B for these 15 files. `demo-manifest.json` itself is committed alongside them.

| File | Bytes | SHA-256 |
|---|---|---|
| app.css | 7,772 | afd01b9b6adf830d28893596b990c3c8a04cad9b37c020259736e73e7492b2ff |
| app.js | 47,681 | 30894e4a588e917db723fe10d69e79370e3d01a02b49dae30ba880ac71eb5f8e |
| data-15.js | 1,267,038 | 7029d961d40f64458461e0d2c018188f19d22e3a625e9fa49f998d9a320959cc |
| data-50.js | 279,922 | 27315bb98352cb81e1b7d09286e14aad1cbe66e92bc57b5d53d68c908b871b4c |
| data-bottle100.js | 70,221 | a59205aec719d92ffcb9fab2cb678b506f73a5de1adceda98fefa890ab7423e8 |
| data-bottle250.js | 76,457 | 13707c06d745816bcd1f3bc9315f5159a3d2ed677ea7dd63487926ff30708b11 |
| data-cell.js | 563,001 | b8408c0839505bad96109f29560245d404a19ba192799bde8572473c75b17dee |
| data-cryo2.js | 205,569 | 8b9d33cbbd913a8957641a41635a7e95cf32587f7f173858c97610add80a2a7d |
| demo.js | 9,187 | 3c03ec1af18424a040e68bcb03bd9a8932a047dfce594a372453d5fdae52e326 |
| engine.js | 41,781 | 53106fa1bab9588fdebb9c4edc306276c1d6e136df5574e318619c06f98ee870 |
| index.html | 888 | 6f871fa8ddac520afa3a677ead4cf37733e94e9f6eb4ef03d88fdcec8cbce943 |
| report-css.js | 2,541 | 03cb65723581935a80393afbddad8c2fa7c2b60b6f2cb0456d8848e16fa9eb0e |
| robot-model-licence.txt | 2,994 | 09816f0b42f74fa4af48f2b4d26c6954f7951960792087cd7362b8eb7aa2a0ed |
| style.css | 13,141 | 31481a29e560610d5ed0107348f329a44c4b3ded18cd9afbf394cc2de7a5bcb3 |
| view3d.js | 13,790 | 96f47f5943a74bb6a334cde40192d8149eee690b091c7940a290e1750cf5ebd0 |

Other SHA-256:
- `library/manifest.json`: 7d38ecaae00a98967cec473fe3924f293181f8d0af8715fe9bf8a0aa4c52dba7
- `library-items/manifest.json`: 47e997ccdd4994c54e9b4536366a72207f434c23ead0377cdb06c5d39cbe67fd
- `cell.json`: 0448714e89a61793075c8dd7c1f6828c2395d6eb4ec992f5c087cc06e8bd858e
- `cell-items.json`: af1a19553f8f4cca0658a4a5c3199eaecf9d0c2af15589347182d7852488e8a4

## Committed

- **Records:** report, env, command, `steps2to6.sh` and `steps2to6.out`, and every top-level log.
- **Jobs:** the 70 per-job logs and `jobs/jobs.json`.
- **Comparison:** `compare/*.json` (73 files, 10.8 MB of JSON).
- **Browser:** `browser/summary.json` and the 7 downloaded CSVs.
- **Libraries and cells:** `library/manifest.json`, `library-items/manifest.json`, `cell.json` and `cell-items.json`.
- **Demo:** the whole `demo/` folder.

The task names `cell.json` and `library/manifest.json`. I also committed their item counterparts, since the build uses both.

## Not committed (left on disk; SHA-256 in the manifests)

| What | Files | Bytes |
|---|---|---|
| library/ `.json.gz` | 220 | 19,713,141 |
| library/ other (tasks, indexes) | 444 | about 1.1 MB |
| library-items/ `.json.gz` | 75 | 4,547,893 |
| library-items/ other | 156 | about 0.28 MB |
| jobs/ `.json.gz` traces | 70 | 79,577,383 |
| browser/ screenshots (`.png`) | 35 | 3,471,433 |
| compare/compose.cjs (generated by the check) | 1 | 1,196 |

## Notes

- **Warnings:** only the usual MuJoCo `ARB_clip_control` line, once per job process.
- **The earlier failed run** (20261211-0221, branch `coord/T035-demo`) is untouched.
- **This folder:** the untracked T018 and T019 intermediate files are still here, kept as the owner asked.
