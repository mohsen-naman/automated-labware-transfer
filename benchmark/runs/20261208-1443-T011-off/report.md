# T011-off: the final version without the checks (the matched arm of T011)

| | |
|---|---|
| Task | T011 (`docs/tasks/T011-final-fault-study.md`) |
| Protocol | `benchmark/protocols/T011-protocol.md` |
| Date | 2026-12-08, 14:43–15:01 |
| Git commit | `622c5af1254a78b7c71a82fabdbb798cead264f8`. Branch `coord/T011`, folder `.worktrees/coord-T011` (D48). |
| Environment | Python 3.12.16, MuJoCo 3.8.1, NumPy 2.2.6, CPU. Nothing was installed ("Checked 19 packages"). |
| Evidence type | Simulation run, registered study, 4 shards merged. The protocol sets no criteria for this arm. |
| Merge | "merged 275 cases from 4 parts … (full run)". |
| Setup | `study_setup.json`: study T011-off, `supervised` false, `seed_base` 20261213, `registered_run` true, the same flags as T011. |
| Outcome | Complete: 0 errors. |

## Overlap (D48)

This arm ran while T013b-off was running on 1 core in `.worktrees/coord`. No development agents were running. Only the wall time is affected:

| Shard | Wall time (min) |
|---|---|
| shard0 | 18.1 |
| shard1 | 17.7 |
| shard2 | 17.5 |
| shard3 | 17.4 |

## Results

| Arm | Completed | Silent | Unsafe | Errors |
|---|---|---|---|---|
| clean (transfers) | 300 | 0 | 0 | 0 |
| missing | 0 | 50 | 0 | 0 |
| slip_lift | 29 | 21 | 0 | 0 |
| slip_carry | 9 | 41 | 0 | 0 |
| blocked | 0 | 2 | 48 | 0 |
| shifted | 22 | 26 | 2 | 0 |

- **Totals:** 140 silent failures, 50 unsafe cases, 0 errors.
- **Clean transfers:**
  - placement xy: 15 mL mean 0.900 mm, p95 1.600 mm, worst 1.940 mm; 50 mL mean 0.885 mm, p95 1.600 mm, worst 1.990 mm;
  - 0 grip alarms; no rack-offset corrections applied.
- **Same cases as T011:** yes, with 0 mismatches.

The full comparison is in the T011 report: `benchmark/runs/20261208-1406-T011/report.md`.

## Files (SHA-256)

| File | SHA-256 |
|---|---|
| cases.jsonl (693,615 B) | c81091088debe3ed2fbdf3dcc414e02a59267ea279318eda0b31d224a76a9231 |
| summary.json | d2932ccadb624250d56a013647ae7f721276e4bf72760c44784fe8e87a5fb44e |
| study_setup.json | cc09b6d653417c994446bd797c9b22c157c18be3a786e1e6f9ed7e0798c79972 |
| merge.txt | 1a5668182aaf1e87bfc560cd932659ecb462eb2a93af5fede923032e8bb988bd |
| command.txt | aaf4731827fec44ea67956980e1c6f5a5aec7b630e14b4ef4a91763322e9cfe1 |
| env_sync.txt | d6f0a47354370bd232734d7258085bdb90f4923b4f0b89a68dc10ecfc67493dd |
| shard0/cases.jsonl | 7190d47f9f1aedc153c2cf9c25757b104c5bb9952b0b91f5bc8c32166bd4dd5f |
| shard1/cases.jsonl | 6b5680e6e6d8f1f8f401ae5664b5d0a10c8c0935278ec92bb434b2d13a70c180 |
| shard2/cases.jsonl | a9d6cddacfc4329da4c7f369b377731007bd9776be4ab46af6d738521937fe27 |
| shard3/cases.jsonl | 108eeca88ba801638e4f5d95222699e96a0d7233127f960ad0d01292e4d24ba8 |
| shard0/log.txt | 8435410e78a478cffe3208b5d25c81f86214672aa8ce61ba67526aab7d918c98 |
| shard1/log.txt | 1933f943180015a0c6d06aee21a0e50ba94f3743900a7da423daa42844bf232a |
| shard2/log.txt | 94402c53d54e7bc90deb64e14b3cd81704539416d16d8ad8e8ab36665e5c22fd |
| shard3/log.txt | 23861458c5c8177ee028baeac57c6d886e2f336c889192843bc6209160584aec |
