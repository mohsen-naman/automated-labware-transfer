# System design

## The cell
A UR5e arm with a Robotiq 2F-85 gripper on a lab bench. Holders: tube racks (4 × 6 for 15 mL, 3 × 4 for 50 mL), bottle plates for 100 and 250 mL media bottles, and 24-position cryovial racks. Two depth cameras: one overhead, 1.6 m above the bench, and one at the corner of the bench, which sees under the arm. Simulated in MuJoCo 3.8.1 (`sim/`).

## One transfer
Approach, grasp the cap, lift, carry, lower, release. Each step waits for its checks (`controller/transfer.py`).

- **Planning:** collision-checked paths around every holder, item and the table; straight-line moves near the slots (`controller/planner.py`, `controller/ik.py`).
- **Motion:** smooth and speed-limited (at most 3.0 rad/s per joint), gentler for the heavier bottles; slow, force-watched lowering (`controller/arm_control.py`).

## Eight checks per transfer
1. Source: the right item is in the slot.
2. Grasp: the fingers closed on the cap.
3. Hold: the item stays in the hand all the way.
4. Destination: the target slot is free.
5. Lower: nothing pushes back on the way down.
6. Release: it is safe to open the fingers.
7. Seated: the item is upright and fully seated.
8. Grip force: the grip has not weakened.

The checks are combined with the gripper and joint signals first. The camera and the AI can stop a step, but never approve one. Every check is logged, and each record is linked to the one before (`supervisor/`).

## Recovery
When a check fails, the robot does one of these: skip a missing item, regrasp, straighten a tilted item with the wrist, re-seat, find a moved holder, return the item to its own slot, or stop and call the operator.

## AI agent
A small neural network (133,721 parameters, `supervisor/agent_id_v5.py`), trained on simulated depth-camera views. It names each item and holder (15 mL tube, 50 mL tube, 100 mL bottle, 250 mL bottle, cryovial, other, empty) and says how each item lies (standing or lying). It only advises: in a job it helps find a moved bottle plate, and fixed rules decide every move.

## Operator screen
Choose a job, check, start, watch, and get a report (`operator_ui/`). It is designed for the UR5e teach pendant; an interactive demo runs on the [project page](https://mohsen-naman.github.io/automated-labware-transfer/).

## Not yet included
There is no connection to real hardware. The code drives the simulator directly. A real robot needs a hardware layer (UR5e via RTDE, the Robotiq gripper, the RealSense cameras), check limits re-measured on real signals, and the AI agent retrained on real images.
