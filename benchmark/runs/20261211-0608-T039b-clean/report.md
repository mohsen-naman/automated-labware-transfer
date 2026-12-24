# T039b-C: official item study rerun, part C (1000 clean transfers per item type)

- **Task:** `docs/tasks/T039b-items-clean.md`
- **Date:** 11 December 2026, 06:08 to 09:45 CET (3 h 37 min, 3 processes)
- **Commit:** 5dc8528 on main, branch `coord/T039b-clean`
- **Protocol:** `benchmark/protocols/T039-protocol.md`, Addendum T039b. The rules are unchanged; seed base 39300000. One maths thread per process.
- **Environment:** MuJoCo 3.8.1, numpy 2.2.6, torch 2.13.0, macOS 26.6.2 (25G83). The load average at the start was 16.81 / 19.76 / 29.14; Coordinator B was running in parallel.
- **Verdict on C1–C4: pass**, for all three item types.

## Criteria

| Rule | cryo2 | bottle100 | bottle250 |
|---|---|---|---|
| C1: placed correctly (xy limit; seat height ±2 mm; tilt ≤ 3°), seen seated | PASS: 1000/1000 within 1.5 mm, 1000 seen seated | PASS: 1000/1000 within 2.0 mm, 1000 seen seated | PASS: 1000/1000 within 2.0 mm, 1000 seen seated |
| C2: 0 operator calls, 0 gate trips | PASS: 0 and 0 | PASS: 0 and 0 | PASS: 0 and 0 |
| C3: 0 robot contact, 0 non-pad contact, 0 neighbours > 2 mm | PASS: 0, 0, 0 (largest neighbour move 0.04 mm) | PASS: 0, 0, 0 (0.0 mm) | PASS: 0, 0, 0 (0.0 mm) |
| C4: in-hand creep, worst ≤ 1.5 mm | PASS: 0.661 mm | PASS: 0.774 mm | PASS: 0.924 mm |

C2 was checked per transfer in `jobs.jsonl` as well as in `summary.json`. All 3000 transfers have empty `actions`, `recovery` null, empty `tripped` and `gate_failures`, an after-place look of `seated` with one look, and none parked.

## Per item type (from each `summary.json`)

| | cryo2 | bottle100 | bottle250 |
|---|---|---|---|
| Jobs × transfers | 100 × 10 | 200 × 5 | 200 × 5 |
| Placed correctly / seen seated | 1000 / 1000 | 1000 / 1000 | 1000 / 1000 |
| Outcomes | 980 placed with correction, 20 placed | 995 placed with correction, 5 placed | 1000 placed with correction |
| Operator calls (non-re-look actions) / gate trips | 0 / 0 | 0 / 0 | 0 / 0 |
| Robot-contact transfers / non-pad contact / neighbours > 2 mm | 0 / 0 / 0 | 0 / 0 / 0 | 0 / 0 / 0 |
| In-hand creep mean / p95 / worst | 0.515 / 0.613 / 0.661 mm | 0.457 / 0.741 / 0.774 mm | 0.526 / 0.914 / 0.924 mm |
| Placement error (xy) mean / p95 / worst | 0.21 / 0.41 / 0.73 mm | 0.358 / 0.67 / 0.90 mm | 0.526 / 0.84 / 1.01 mm |
| Seat height error mean / range | −0.59 / −0.63 to −0.56 mm | −0.592 / −0.64 to −0.55 mm | −0.594 / −0.66 to −0.55 mm |
| Tilt worst | 0.06° | 0.0° | 0.0° |
| Time per transfer, robot cycle mean / p95 (worst) | 5.044 / 5.517 (5.64) s | 4.860 / 5.586 (5.597) s | 5.917 / 7.095 (7.279) s |
| Time per transfer incl. look move (`cycle_s`) mean / p95 | 5.244 / 5.717 s | 5.06 / 5.786 s | 6.117 / 7.295 s |
| Re-looks | 0 | 0 | 0 |
| Wall time | 2 h 58 min | 3 h 16 min | 3 h 37 min |

The `cycle_s` mean and p95 are computed from `jobs.jsonl` by `report_stats.py`; all other values come from `summary.json`. The full per-item output is in `report_stats.txt`.

## Transfers that are not clean

None. No transfer has a placement failure, call, trip, contact, neighbour move over 2 mm, re-look, or creep over 1.5 mm. The highest cryovial creep is 0.661 mm (job 91, index 3, tube_c2_src_5_0, empty).

Compared with T039-C on the old code (seed base 39100000), the cryovial creep is down from 1.312 / 1.439 / 1.508 to 0.515 / 0.613 / 0.661 mm (mean / p95 / worst). The bottles are unchanged within a few hundredths of a millimetre.

## Files

Committed: `command.txt`, `env.txt`, the three logs, each `summary.json`, `setup.json` and `jobs.jsonl`, `report_stats.py` and `report_stats.txt`, and this report. There is no media.

| File | Bytes | SHA-256 |
|---|---|---|
| clean_cryo2/jobs.jsonl | 1,464,390 | b0e3728957606e460c9ff9b3233490782704be61caafd49a63bd2906fda4cf39 |
| clean_bottle100/jobs.jsonl | 1,793,622 | 23b449b8e9fa183fc79d8342552ff2019233604f8eb3041d49cf45a3a5ef4c46 |
| clean_bottle250/jobs.jsonl | 1,769,789 | 8cfc4751f362405cb36b5efb2f2e2113e3a934c9d77e88e772d3fa3b61226d7c |

Not committed: the three `cell.xml` files (49,592 B each, identical), SHA-256 efbd767ae4dc4524e16ed35e5dc044d77d3cd98264eebbf384ee4431432b9667. This is the same file as in T039-C.

## Notes

- **Warnings:** each log has only the usual MuJoCo `ARB_clip_control` line.
- **Disk cleanup (outside this run):** with the owner's approval, the untracked `_bl_*` and `_poses_*` render intermediates of T021-hero, T026, T027 and T031 were deleted from this folder, freeing about 1.33 GiB. The T018 and T019 intermediates are kept, as the owner asked.
