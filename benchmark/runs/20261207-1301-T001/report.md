# T001 · Environment check: run report

- Task: T001 (`docs/tasks/T001-environment-check.md`)
- Date: 2026-12-07, 13:01 CET
- Git commit at run time: `317036e` (branch `coord/T001`)
- Evidence type: offline check
- Outcome: **pass**. `check_env.py` printed `8/8 checks passed` and exited with code 0.

## Environment (step 2)

`uv` was found at `/opt/homebrew/bin/uv`. It created `.venv` with CPython 3.12.16 (the system `python3` is 3.14.6 and was not used). The pinned versions were installed exactly: mujoco 3.8.1, numpy 2.2.6, scipy 1.18.1 and pillow 12.3.0. uv also installed 7 transitive dependencies that `requirements.txt` does not pin: absl-py 2.5.1, etils 1.15.0, fsspec 2026.9.0, glfw 2.11.0, pyopengl 3.1.10, typing-extensions 4.16.0 and zipp 4.1.2.

## Key numbers (from `env.json`)

| Item | Value |
|---|---|
| Chip / memory / cores | Apple M4 / 16 GB / 10 |
| macOS | 26.6.2 (arm64) |
| Python | 3.12.16 |
| Packages | mujoco 3.8.1, numpy 2.2.6, scipy 1.18.1, pillow 12.3.0 |
| Blender | `/Applications/Blender.app/Contents/MacOS/Blender`, Blender 5.3.0 |
| UR5e scene | nq 6, nu 6, nbody 8, dt 0.002 s, 169,643 steps/s, realtime factor 339.3 |
| 2F-85 scene | nq 15, nu 1, nbody 16, dt 0.002 s, 136,646 steps/s, realtime factor 273.3 |
| Gripper mount | method `MjSpec.attach(site=...)`, nq 14, nu 7, no failed attempts |
| Mounted actuators | shoulder_pan, shoulder_lift, elbow, wrist_1, wrist_2, wrist_3, gripper/fingers_actuator |

## Images

- `ur5e.png`: the UR5e at its all-zero joint pose, arm stretched out horizontally just above the checkered floor. It is small in the frame and the gripper is not mounted.
- `2f85.png`: the 2F-85 gripper alone, standing upright in the middle of the floor. It is very small in the frame, so the finger details cannot be seen.

## Unexpected

- The repository has no `main` branch. The default branch is `master`, and `coord/T001` was created from it, at `317036e`.
- Seven transitive dependencies are not pinned (listed above).
- Both renders use a distant default camera, so they confirm that rendering works but show little detail.
- The combined model has nq 14 = 6 arm joints + 8 gripper joints. The standalone gripper scene's nq of 15 probably includes extra joint DOFs, but `check_env.py` does not record why.

## Files

| File | Bytes | SHA-256 |
|---|---|---|
| `env.json` | 1765 | (small text, committed) |
| `ur5e.png` | 175994 | `47721232fd8439bdacbfa8bb267aa45841011942d103993f0b147209c158934d` |
| `2f85.png` | 163400 | `698b96c772fafaf2c8dfbb30bbd9ca492dc63f2374d33827704bf45bc7a7a8ca` |
| `ur5e_2f85_combined.xml` | 18040 | `2b9bd6b8cac0bf6e2aae982c5ac8915fa0edadba9fbaad948148f0779c2a5712` |

The two PNGs are single diagnostic frames of about 170 KB each, not image sequences, so they are committed with the run.
