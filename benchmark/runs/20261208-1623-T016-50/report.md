# T016-50: full run, 1000 × 50 mL clean transfers, the checks on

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
- `study_setup.json`: study T016-50, `registered_run` true, `seed_base` 20261215, `clean_jobs` 100, `clean_per_job` 10, `clean_source` r50_src, `fast` and `supervised` true, `batch` null.
- `merged_from`: the 4 batch runs b1–b4 (20261208-1533, -1549, -1601, -1613).
- Job indices 0–99 each appear once.
- The merged rows are identical to the rows of the 4 batch runs.
- All 1000 transfers are `tube_r50_src_*`.

| Batch | Run |
|---|---|
| 1 | `benchmark/runs/20261208-1533-T016-50-b1` |
| 2 | `benchmark/runs/20261208-1549-T016-50-b2` |
| 3 | `benchmark/runs/20261208-1601-T016-50-b3` |
| 4 | `benchmark/runs/20261208-1613-T016-50-b4` |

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
| Placement xy (mm) | 0.204 | 0.330 | 0.450 | 0.620 |
| `cycle_s` (s) | 6.691 | 6.922 | 6.943 | 6.949 |
| `robot_cycle_s` (s) | 6.491 | 6.722 | 6.743 | 6.749 |

**Placement error distribution (mm):**

| range | transfers |
|---|---|
| 0–0.25 | 752 |
| 0.25–0.5 | 242 |
| 0.5–0.75 | 6 |
| ≥ 0.75 | 0 |

- **Worst placement:** 0.62 mm, in batch 1.
- **Other checks:** the largest neighbour move was 0.00 mm, there were 0 robot contact steps, and the largest tilt was 0.09°.

## Transfers not completed, or with `false_stop` or `would_act`

None.

## Wall time

Per shard (min): b1 8.7 and 8.2; b2 9.1 and 8.5; b3 9.0 and 8.5; b4 9.3 and 8.8. No other simulation work ran during the batches.

## Files (SHA-256)

| File | SHA-256 |
|---|---|
| cases.jsonl | 75891a25f02723dd9cb356a60e0a97a8741210727bbfa2bc658e680bd477ab46 |
| summary.json | e0f9e3167ea6723e138a4ce83bda21708668904b9642df18f20d9160443562d5 |
| study_setup.json | 6845025b7b55be0490a76cb57f7c6a0e32824cc5132812d5242c342087946993 |
| merge.txt | 9a094434dae48c26b695d26e31f6793a812f34a6917864765f3c24a9bb8e7011 |
| command.txt | b9096d9fb529521d41e1c4dc9927c8c8f0a3ba2c8d97356d301bd1773f680c23 |
