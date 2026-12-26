# Automated Labware Transfer

[![License: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)
![Python 3.12](https://img.shields.io/badge/python-3.12-blue.svg)
![Simulation: MuJoCo](https://img.shields.io/badge/simulation-MuJoCo-informational.svg)

**Project page and interactive demo: [mohsen-naman.github.io/automated-labware-transfer](https://mohsen-naman.github.io/automated-labware-transfer/)**

A UR5e arm with a Robotiq 2F-85 gripper moves Falcon tubes, media bottles and cryovials between holders. Every transfer is checked and logged, and the robot recovers or stops safely when something goes wrong. Validated in MuJoCo simulation.

<p align="center">
  <img src="docs/media/tubes_job.webp" width="100%" alt="Simulated job: the UR5e moves Falcon tubes from one rack to another">
</p>
<p align="center"><sub>Falcon tubes, 15 and 50 mL, at the robot's real speed. Gripped by the cap and placed in the matching slot of the destination rack.</sub></p>

<table>
  <tr>
    <td width="50%"><img src="docs/media/bottles_job.webp" alt="Simulated job: media bottles moved to a plate"><br><sub>Media bottles, 100 and 250 mL, at real speed. Carried low across the table, at a pace matched to their weight.</sub></td>
    <td width="50%"><img src="docs/media/cryovials_job.webp" alt="Simulated job: cryovials moved to a 24-position rack"><br><sub>Cryovials, 2 mL, at real speed. Carried to a standard 24-position rack.</sub></td>
  </tr>
</table>

### When something goes wrong

<table>
  <tr>
    <td width="33%"><img src="docs/media/recovery_weak_grip.webp" alt="Simulated recovery: a tilted tube is straightened and placed"><br><sub><b>Weak grip in the carry (50 mL tube).</b> The tube tilted 20° in the fingers. The robot showed it to the camera, straightened it with the wrist and placed it, 0.88 mm from the centre.</sub></td>
    <td width="33%"><img src="docs/media/recovery_plate_moved.webp" alt="Simulated recovery: the camera finds a moved plate"><br><sub><b>Plate moved during the job (250 mL bottles).</b> After 4 of 6 bottles the plate was moved 90 cm and turned 4.7°. The camera found it and the last 2 bottles were placed, at most 0.70 mm from the centre.</sub></td>
    <td width="33%"><img src="docs/media/recovery_slot_occupied.webp" alt="Simulated safe stop: the destination slot is already occupied"><br><sub><b>Destination not empty (2 mL cryovials).</b> The robot did not force the cryovial in. It returned it to its own slot, notified the operator and placed the next one.</sub></td>
  </tr>
</table>

<sub>All clips are renders of recorded simulation runs, cut from the videos on the <a href="https://mohsen-naman.github.io/automated-labware-transfer/">project page</a>.</sub>

## Results

| Item | Placed correctly | Mean error | Worst (limit) | Time per item |
|---|---|---|---|---|
| Falcon tubes, 15 and 50 mL | 2000 / 2000 | 0.21 mm | 0.68 mm (2 mm) | 5.4–6.7 s |
| Media bottles, 100 and 250 mL | 2000 / 2000 | 0.78 mm | 1.72 mm (2 mm) | 10.6–12.2 s |
| Cryovials, 2 mL | 1000 / 1000 | 0.19 mm | 1.03 mm (1.5 mm) | 7.4 s |

Error is the distance from the slot's centre; times are simulated.

- **Problems caused on purpose:** 340 of 340 caught (items slipping, holders moved, missing items, occupied slots). Each was recovered or made safe; none was silent or unsafe.
- **Random layouts:** on 15 layouts with the holders placed at random, every item reached its slot.
- **AI agent (test):** flagged 99.35 % of out-of-place items (3194 of 3215, overhead camera), with 0 harmful errors in 6706 holders.

## Sources

Each number comes from a recorded run in `benchmark/runs/`:

| Result | Run |
|---|---|
| Tubes | `20261209-2040-T023-V2-15`, `20261209-2040-T023-V2-50` |
| Bottles | `20261211-1345-T039d` |
| Cryovials | `20261214-1432-T039f` |
| Problems caused on purpose | `20261209-1930-T023-V2` (tubes, 250), `20261211-1339-T039c` (bottles, 60), `20261214-1211-T039e` (cryovials, 30) |
| Random layouts | `20261216-1018-T049b` |
| AI agent | `20261215-1417-T044` |

`docs/numbers.md` traces every number on the [project page](https://mohsen-naman.github.io/automated-labware-transfer/) to its run file.

## How it works

- **Motion:** a task controller plans collision-free paths and moves the arm.
- **Eight checks per transfer:** source, grasp, hold, destination, lower, release, seated, grip force. The robot moves on only when they pass.
- **Recovery:** skip, regrasp, straighten, find a moved holder, return the item, or stop and call the operator.
- **AI agent:** a small neural network (133,721 parameters) that identifies items and holders from depth cameras. It only advises: in a job it helps find a moved bottle plate, and fixed rules decide every move.
- **Operator screen:** choose a job, start, watch, get a report. Try the interactive demo on the [project page](https://mohsen-naman.github.io/automated-labware-transfer/).

## Folders

- `sim/`: the cell (robot, gripper, holders, items, cameras)
- `controller/`: task sequence and motion
- `supervisor/`: checks, recovery, the AI agent
- `operator_ui/`: the operator screen and its demo
- `tools/`: test and render scripts
- `benchmark/`: the recorded runs behind the results

## Setup

Python 3.12:

```bash
python -m venv .venv && .venv/bin/pip install -r requirements.txt
```

## Licence

MIT, see `LICENSE`. Copyright (c) 2026 Mohsen Naman.

The robot models in `sim/assets/` (Universal Robots UR5e, Robotiq 2F-85) are from MuJoCo Menagerie, commit 526cc49, under their own BSD licences, included unchanged.

## Status

Validated in simulation. Moving to real hardware needs tuning on site and a short retraining of the AI agent on real camera images.
