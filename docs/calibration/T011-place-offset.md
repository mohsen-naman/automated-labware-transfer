# T011 place-offset calibration (development, camera only)

Used by `controller/transfer.py` `FAST_PLACE_OFFSET_M`, applied as `PLACE_OFFSET_M` only with the fast execution
(STUDY_FAST or `--fast`). With the switch off nothing changes.

## What is compensated

With the fast execution, a placed tube's centre ends a fixed distance from the point where the pinch aimed, in the
same direction every time for a given tube size. The place now aims the pinch that much the other way.

The offset is held in the table frame, not the gripper's. The fast execution grasps along either half-turn of the
rack diagonal, whichever needs less wrist turning. The offset measured with the two half-turns is the same in the
table frame, where a gripper-frame offset would have reversed:

| Rack, hand angle | n | Camera estimate (mm) |
|---|---|---|
| r15_dst, 0.79 rad | 31 | (-0.20, -0.16) |
| r15_dst, 3.93 rad | 47 | (-0.09, -0.21) |
| r50_dst, 0.79 rad | 32 | (+0.32, -0.75) |
| r50_dst, 3.93 rad | 10 | (+0.39, -0.77) |

(These rows come from the first two calibration runs, seed bases 7011020 and 7011021.)

## Method

- **Motion:** the fast execution (FAST on, `--low-route --carry-low --graded-slip`), without compensation, with
  the 0.3 mm rack-offset deadband (`recovery.FAST_DEADBAND_MM`).
- **Data:** 22 clean development jobs, 264 placements, on seed bases 7011020 and 7011021 (5 jobs each) and
  7011022 to 7011024 (4 jobs each).
- **Measurement:** after each placement the overhead camera measures the placed cap. This is the same
  `job.measure` as the audit, taken at the next capture.
- **Estimate per placement:** the measured cap offset from the planned aim. For a rack whose measured offset fell
  inside the deadband and was not corrected, the camera's measured rack offset is subtracted.
- **Constant:** the mean of these estimates per tube size, in metres.
- **Scripts:** development scripts outside the repository (`scripts/calib.py`, `scripts/calfit.py` in the T011
  development scratch folder).

## Result (camera)

| Size | n | Mean (x, y) mm | Standard error mm | Largest single estimate mm |
|---|---|---|---|---|
| 15 mL | 171 | (-0.137, -0.182) | 0.014 | 0.66 |
| 50 mL | 93 | (+0.344, -0.781) | 0.016 to 0.019 | 1.47 |

`FAST_PLACE_OFFSET_M = {"15ml": (-0.00014, -0.00018), "50ml": (0.00034, -0.00078)}`.

## Diagnosis only (simulator truth, not used for the constant)

The last three runs, 144 placements, also recorded the true tube position against the true slot centre:

| Size | Camera mean (mm) | True mean (mm) | Camera minus truth, mean (mm) | Camera minus truth, sd (mm) |
|---|---|---|---|---|
| 15 mL | (-0.14, -0.18) | (-0.13, -0.17) | (0.00, 0.00) | about 0.14 |
| 50 mL | (+0.34, -0.80) | (+0.44, -0.71) | (-0.10, -0.08) | about 0.11 |

So the camera sees a real offset. About 0.1 mm of the 50 mL offset stays uncompensated because of the camera's
own bias.

## Rack-offset deadband

Over 228 rack measurements (38 development jobs, seed base 7011002, phase 2), the error of the job-start rack
offset measurement against truth was:

- mean 0.23 mm, p95 0.42 mm, max 0.54 mm;
- bias (-0.07, +0.03) mm.

With the fast execution the deadband is therefore 0.3 mm (`recovery.FAST_DEADBAND_MM`); it was 0.75 mm.
