# T016-15: full run, 1000 × 15 mL clean transfers, the checks on

| | |
|---|---|
| Task | T016 (`docs/tasks/T016-robustness-1000.md`), step 4: the 4 reviewed batches merged into the full run |
| Protocol | `benchmark/protocols/T016-protocol.md` |
| Date | 2026-12-08, 16:23. Batches ran 15:33–16:22. |
| Git commit | code `057cf74`, for every batch; branch `coord/T016`; folder `.worktrees/coord-T016` |
| Environment | Python 3.12.16, MuJoCo 3.8.1, NumPy 2.2.6, CPU. Nothing was installed. |
| Evidence type | Simulation run, registered study. This is not a real-robot result. |
| Verdict | **pass**: every criterion holds over the 4 merged batches. |

## Merge

- `merge.txt`: "merged 100 cases from 4 parts … (full run)", then "clean: 1000/1000 succeeded, false stops 0; silent failures 0, unsafe 0, errors 0".
- `study_setup.json`: study T016-15, `registered_run` true, `seed_base` 20261214, `clean_jobs` 100, `clean_per_job` 10, `clean_source` r15_src, `fast` and `supervised` true, `batch` null.
- `merged_from`: the 4 batch runs b1–b4 (20261208-1533, -1549, -1601, -1613).
- Job indices 0–99 each appear once.
- The merged rows are identical to the rows of the 4 batch runs.
- All 1000 transfers are `tube_r15_src_*`.

| Batch | Run |
|---|---|
| 1 | `benchmark/runs/20261208-1533-T016-15-b1` |
| 2 | `benchmark/runs/20261208-1549-T016-15-b2` |
| 3 | `benchmark/runs/20261208-1601-T016-15-b3` |
| 4 | `benchmark/runs/20261208-1613-T016-15-b4` |

## Criteria

| # | Criterion | Threshold | Result | Held |
|---|---|---|---|---|
| P1 | completed | 1000/1000 | 1000/1000 | yes |
| P2 | `false_stop` or any `would_act` | 0 | 0 | yes |
| P3 | silent failures | 0 | 0 | yes |
| P4 | unsafe | 0 | 0 | yes |
| E1 | errors | 0 | 0 | yes |
| M1 | memory chains | all | all 100 jobs verify | yes |

**Verdict:** pass.

- **Failure rate:** 0 of 1000. The exact one-sided 95 % upper bound on the failure rate is 0.30 %. `summary.json` gives 0.38 % for its own 95 % interval.
- **Seated audit:** agrees with ground truth in 1000/1000.
- **Natural failures:** none.

## Placement and time (1000 transfers)

| | mean | p95 | p99 | worst / max |
|---|---|---|---|---|
| Placement xy (mm) | 0.204 | 0.440 | 0.630 | 1.340 |
| `cycle_s` (s) | 5.299 | 7.092 | 7.227 | 7.315 |
| `robot_cycle_s` (s) | 5.099 | 6.892 | 7.027 | 7.115 |

**Placement error distribution (mm):**

| range | transfers |
|---|---|
| 0–0.25 | 687 |
| 0.25–0.5 | 285 |
| 0.5–0.75 | 26 |
| 0.75–1 | 0 |
| 1–1.5 | 2 |
| 1.5–2 | 0 |
| ≥ 2 | 0 |

- **The two placements over 1 mm:** both are tube_r15_src_2_5, at 1.34 mm (batch 1, job 8, transfer 9) and 1.31 mm (batch 2, job 49, transfer 2).
- **Other checks:** the largest neighbour move was 0.01 mm, there were 0 robot contact steps, and the largest tilt was 0.17°.

## Transfers not completed, or with `false_stop` or `would_act`

None.

## Wall time

Per shard (min): b1 7.4 and 6.7; b2 7.7 and 7.1; b3 7.7 and 7.1; b4 7.9 and 7.2. No other simulation work ran during the batches.

## Files (SHA-256)

| File | SHA-256 |
|---|---|
| cases.jsonl | 9ffcd4c30246e36399312721533a9e7e953be0c46f95351abbf32ddca1b80b3d |
| summary.json | 2f3100c0ebc7b80b28489e7b63057bb65b71bf256cedbf99fcd67ba1f91ff0d0 |
| study_setup.json | 02bc092e70983e1d96d14e246b14763fc0febc93dadc77b41afb87572341abe7 |
| merge.txt | 3ca4f3ba4e4fc9afe9b531e9ab80616549791466f07f77bd5bcddcbf5e2611e2 |
| command.txt | b9096d9fb529521d41e1c4dc9927c8c8f0a3ba2c8d97356d301bd1773f680c23 |
