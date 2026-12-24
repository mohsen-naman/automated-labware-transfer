# Where the results come from

Every result is a recorded run in `benchmark/runs/<date>-<time>-<test>/`. Each run folder holds:
- `command.txt`: the exact commands;
- `env.txt`: the code version and library versions;
- the logs and the per-transfer records (`jobs.jsonl` or `cases.jsonl`);
- `report.md`: the summary.

| Result | Run folder | Records |
|---|---|---|
| Tubes, 2000 transfers | `20261209-2040-T023-V2-15`, `20261209-2040-T023-V2-50` | `cases.jsonl` |
| Bottles, 2000 transfers | `20261211-1345-T039d` | `clean_bottle100/`, `clean_bottle250/` |
| Cryovials, 1000 transfers | `20261214-1432-T039f` | `clean_cryo2/jobs.jsonl` |
| Problems caused on purpose, tubes (250) | `20261209-1930-T023-V2` | `cases.jsonl` |
| Problems caused on purpose, bottles (60) | `20261211-1339-T039c` | `faults_bottle100/`, `faults_bottle250/` |
| Problems caused on purpose, cryovials (30) | `20261214-1211-T039e` | `faults_cryo2/` |
| 15 random layouts | `20261216-1018-T049b` | `report.md` |
| AI agent test | `20261215-1417-T044` | `report.md` |

`docs/numbers.md` traces every number on the [project page](https://mohsen-naman.github.io/automated-labware-transfer/) to its exact file and field.

## Code versions
Each run's `env.txt` and `command.txt` name the commit it ran on, by its ID in the development history. This repository publishes the final project as one commit; the development history is kept by the author and is available on request. The code here is the final version of the code those runs used.

Large media (videos, image sequences) are not in the repository. Their sizes and SHA-256 are listed in each run's `report.md`.
