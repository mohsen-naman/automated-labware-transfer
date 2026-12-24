"""T033 regression check (offline, not evidence): the static D455 replay through the table map with agent "v4".

Usage: .venv/bin/python tools/t033_static_replay.py <out dir> [--root <checkout>] [--frames N]

The cell is version 2 (t008_study.apply_study("V2")) with marked racks (D61) and both D455 cameras (overhead and
corner, 30 fps, noise model on, stream seed 33 000 001). The arm stands at HOME, nothing moves, and N overhead
frames (default 120) with their corner frames go through TableMap(agent="v4"). Written to <out dir>, which must lie
outside the repository:
- events.jsonl: one event per line (keys sorted);
- snapshot.json: the final snapshot (keys sorted), without "timing_s" (wall and CPU times vary from run to run);
- sha256.txt: the SHA-256 of both files.
Equal SHA-256 means the map gives byte-identical events and snapshot.

--root <checkout> imports sim/, controller/, supervisor/ and tools/ from another checkout instead of this one, so an
older commit that lacks this tool can be checked against the current one. For example, against c53ecf6 (the last
dev/T033 commit before step 5):
    git worktree add --detach /tmp/t033_c53ecf6 c53ecf6
    .venv/bin/python tools/t033_static_replay.py /tmp/t033_replay_old --root /tmp/t033_c53ecf6
    .venv/bin/python tools/t033_static_replay.py /tmp/t033_replay_new
    diff /tmp/t033_replay_old/sha256.txt /tmp/t033_replay_new/sha256.txt
    git worktree remove /tmp/t033_c53ecf6
(`git archive c53ecf6 sim controller supervisor tools | tar -x -C <dir>` gives the same files without a worktree.)
Both runs use this tool's code and the checked-out map's code; only the map, the agent and the cell come from --root.
"""
import hashlib
import json
import os
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parents[1]
STREAM_SEED = 33_000_001        # T033 development; not a registered seed base
FPS = 30.0
STEP_S = 1.0 / 300              # simulated time step of the polling loop (the stream renders at its own rate)


def main():
    args = sys.argv[1:]

    def opt(name, default, cast=str):
        if name in args:
            k = args.index(name)
            v = cast(args[k + 1])
            del args[k:k + 2]
            return v
        return default
    root = Path(opt("--root", str(HERE))).resolve()
    frames = opt("--frames", 120, int)
    if len(args) != 1:
        sys.exit(__doc__)
    out = Path(args[0]).resolve()
    if HERE in out.parents or out == HERE or root in out.parents or out == root:
        sys.exit("the output goes outside the repository (for example /tmp/t033_replay/)")
    sys.path[:0] = [str(root / "sim"), str(root / "controller"), str(root / "supervisor"), str(root / "tools")]
    if os.environ.get("OMP_NUM_THREADS"):
        import torch
        torch.set_num_threads(int(os.environ["OMP_NUM_THREADS"]))
    import mujoco
    import cell_config as cfg
    import cell
    import vision
    import agent_id
    import camera_stream as cs
    import table_map as tm
    import t008_study as t8
    if Path(tm.__file__).resolve().parents[1] != root:
        sys.exit(f"table_map imported from {tm.__file__}, not from {root}")

    t8.apply_study("V2")
    cfg.RACK_MARK = vision.MARK_CORNERS_EXCLUDED = True
    cfg.D455_OVERHEAD_ENABLED = cfg.D455_CORNER_ENABLED = True
    model, _ = cell.build_cell()
    d = mujoco.MjData(model)
    for j, q in zip(cfg.ARM_JOINTS, cfg.HOME):
        d.qpos[model.jnt_qposadr[model.joint(j).id]] = q
    mujoco.mj_forward(model, d)
    specs = [cs.d455_overhead_spec(fps=FPS), cs.d455_second_spec(fps=FPS)]
    stream = cs.CameraStream(model, specs, seed=STREAM_SEED)
    m = tm.TableMap(specs, net=agent_id.shared_net(), now=0.0, agent="v4")
    events, k = [], 0
    while k < frames:
        for f in stream.poll(d):
            events += m.update(f)
            k += f.camera == specs[0].name
        d.time += STEP_S
    stream.close()
    snap = m.snapshot()
    snap.pop("timing_s", None)

    out.mkdir(parents=True, exist_ok=True)
    texts = {"events.jsonl": "".join(json.dumps(e, default=float, sort_keys=True) + "\n" for e in events),
             "snapshot.json": json.dumps(snap, default=float, sort_keys=True) + "\n"}
    lines = []
    for name, text in texts.items():
        (out / name).write_text(text)
        lines.append(f"{hashlib.sha256(text.encode()).hexdigest()}  {name}")
    (out / "sha256.txt").write_text("\n".join(lines) + "\n")
    print(f"root {root}, {frames} overhead frames, {len(events)} events")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
