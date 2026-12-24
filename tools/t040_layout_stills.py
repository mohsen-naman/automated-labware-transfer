"""T040 (D103): still images of jobs on drawn (random) layouts, for the slider in the page's Test Setup section.

Usage:
  .venv/bin/python tools/t040_layout_stills.py <output directory> <still> [--run DIR] [--job J] [--check-only]
        [--quick] [--samples N]
  <still>       one of STILLS (tube_layout, bottle_layout, cryo_layout); one still per process (a tube run and an item
                run set up different cells, and a run may need its own commit's code, as T039d)
  --run         the clean run directory (default: the still's run in STILLS, under this checkout); absolute when the
                tool runs in an archived copy of the code
  --job         the job (default: the still's job in STILLS)
  --check-only  replay the job and check it (record, setup, upright, view); no Blender
  --quick       development: 640 x 360, 8 samples
  --samples     EEVEE samples (default SAMPLES)

What a still shows: the whole table in the full view (the tube clips' hero camera, T027), with every holder at the
job's drawn position, in the middle of the job: the middle transfer's carry (the carried item halfway along its
place_transit phase), the transfers before it already placed. No overlay and no text: the image is the frame as
Blender renders it.

Evidence type: rendered media from a replayed simulation run (D24, D49). A development still is not evidence.

Steps:
  1. Replay (tools/t040_record.py): the job's cell is rebuilt from the job row's own layout record
     (t034_layout.build_cell) and the job re-simulated with the run tool's own code; the replayed record (with its
     layout record) and the setup must equal the run's, or nothing is rendered.
  2. The moment: the recorded state nearest before the middle of the middle transfer's place_transit phase.
  3. Checks on the shown state: every holder and the robot inside the image (t014's view_check, every holder of
     the layout), no item leaning more than UPRIGHT_DEG.
  4. Blender, one process: the tube cell with t014's scene (t014_blender_scene.py, as the tube videos), the item
     cell with t040_item_scene.py (as the item clips).
  5. <still>.png (1920 x 1080) and <still>_1600.jpg (1600 px wide, for the web); <still>.json with the run, job,
     layout, moment, checks, sizes and SHA-256.
"""
import json
import shutil
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "sim"), str(ROOT / "controller"), str(ROOT / "supervisor"), str(ROOT / "tools")]

import numpy as np  # noqa: E402
from PIL import Image  # noqa: E402

import cell_config as cfg  # noqa: E402
import t014_render_compare as R14  # noqa: E402
import t040_record as REC  # noqa: E402
import t040_render as RND  # noqa: E402

# One clean job per item family, each on a drawn layout clearly unlike the default one (D89; for the tubes, the
# configured tube cell). Runs reviewed and merged on main.
STILLS = {
    "tube_layout": {"run": "benchmark/runs/20261215-1147-T039j/clean_tube50", "item": "tube50", "job": 3,
                    "what": "a 50 mL tube job on a drawn layout"},
    "bottle_layout": {"run": "benchmark/runs/20261214-1552-T039h/clean_bottle250", "item": "bottle250", "job": 0,
                      "what": "a 250 mL media bottle job on a drawn layout"},
    "cryo_layout": {"run": "benchmark/runs/20261215-2215-T039k/clean_random", "item": "cryo2", "job": 2,
                    "what": "a 2 mL cryovial job on a drawn layout"},
}
SIZE = R14.SIZE
QUICK_SIZE = R14.QUICK_SIZE
SAMPLES = 32
WEB_W = 1600
WEB_QUALITY = 90
UPRIGHT_DEG = RND.UPRIGHT_DEG


def moment(rep):
    """(transfer k, simulated time): the middle of the middle transfer's place_transit phase."""
    tr = RND.transfers(rep)
    k = len(tr) // 2
    _, start, rel, end = tr[k]
    ph = RND.phase_times(rep, start, rel if rel is not None else end)
    if "place_transit" in ph:
        a, b = ph["place_transit"]
    else:                                     # no carry phase recorded: halfway from the start to the release
        a, b = start, rel if rel is not None else end
    return k, (a + b) / 2, {"transfer_window": [round(start, 3), round(end, 3)],
                            "place_transit": [round(a, 3), round(b, 3)]}


def write_image(src, png, jpg):
    img = Image.open(src).convert("RGB")
    img.save(png, optimize=True)
    w, h = img.size
    img.resize((WEB_W, round(h * WEB_W / w)), Image.LANCZOS).save(jpg, quality=WEB_QUALITY, optimize=True)
    return [{"file": p.name, "bytes": p.stat().st_size, "sha256": R14.sha(p),
             "size": list(Image.open(p).size)} for p in (png, jpg)]


def main():
    args = sys.argv[1:]

    def opt(flag, default, cast=str):
        if flag in args:
            k = args.index(flag)
            v = cast(args[k + 1])
            del args[k:k + 2]
            return v
        return default
    run = opt("--run", None)
    job = opt("--job", None, int)
    samples = opt("--samples", None, int)
    flags = {f: f in args for f in ("--check-only", "--quick")}
    args = [a for a in args if a not in flags]
    if len(args) != 2 or args[1] not in STILLS:
        sys.exit(__doc__)
    out, name = Path(args[0]).resolve(), args[1]
    spec = STILLS[name]
    run = Path(run) if run else ROOT / spec["run"]
    job = spec["job"] if job is None else job
    item = spec["item"]
    out.mkdir(parents=True, exist_ok=True)
    started = time.perf_counter()

    rep = REC.replay(run, item, "clean", job, scratch=str(out / "_cell"))
    print(REC.summary(rep), flush=True)
    info = {"still": name, "what": spec["what"], "run": str(run), "item": item, "job": job,
            "seed_base": rep["seed_base"], "replay_check": rep["check"]["status"],
            "setup_check": rep["setup_check"]["status"], "matched": rep["matched"],
            "layout": rep["record"].get("layout"),
            "evidence": "rendered media from a replayed simulation run (D49); development render, not evidence"}
    if rep["check"].get("diffs") or rep["setup_check"].get("diffs"):
        info["diffs"] = {"record": rep["check"].get("diffs"), "setup": rep["setup_check"].get("diffs")}
    if not rep["matched"]:
        info.update(ok=False, error="replay not matched to its record: not rendered")
        (out / f"{name}.json").write_text(json.dumps(info, indent=1, default=str))
        print(f"{name}: replay mismatch, not rendered", flush=True)
        sys.exit(1)
    cell, tape = REC.STATE["cell"], rep["tape"]
    k, t, win = moment(rep)
    idx = RND.state_index(tape, t)
    states = [(tape.body_pos, tape.qpos[idx], None, None)]
    size = QUICK_SIZE if flags["--quick"] else SIZE
    cam = dict(R14.HERO_CAM)
    info.update({"transfer": k, "carried": rep["row"]["transfers"][k]["tube"], "sim_t": round(float(tape.t[idx]), 4),
                 "moment": "the middle of transfer %d's carry (place_transit), %d of %d placed before it"
                           % (k, k, len(rep["row"]["transfers"])), **win,
                 "camera": cam, "size": list(size),
                 "upright_check": RND.upright_check(cell, states),
                 "view_check": R14.view_check(cell, states, cam, size, list(cfg.RACKS), every=1)})
    print(f"{name}: transfer {k} at t = {info['sim_t']} s; upright {info['upright_check']['worst_tilt_deg']} deg; "
          f"view {info['view_check']}", flush=True)
    ok = info["upright_check"]["ok"] and info["view_check"]["states_with_a_rack_cut"] == 0 \
        and info["view_check"]["robot_closest_to_image_edge_px"] >= 0
    if not ok:
        info.update(ok=False, error="a holder or the robot outside the image, or an item leaning: not rendered")
    if not ok or flags["--check-only"]:
        info.setdefault("ok", True)
        info["wall_s"] = round(time.perf_counter() - started, 1)
        (out / f"{name}.json").write_text(json.dumps(info, indent=1, default=str))
        sys.exit(0 if ok else 1)

    scene_dir = out / "_scene"
    shutil.rmtree(scene_dir, ignore_errors=True)
    if cfg.ITEM_CELL:
        RND.export_item_scene(cell, rep, scene_dir, cam)
        R14.BLENDER_SCRIPT = RND.BLENDER_SCRIPT
    else:                                     # the tube cell: the tube videos' scene, unchanged
        R14.export_scene(cell, scene_dir)
        R14.BLENDER_SCRIPT = "t014_blender_scene.py"
    info["blender_script"] = R14.BLENDER_SCRIPT
    stream = {"name": name, "states": states, "view": "hero", "size": size}
    views, timing = R14.blender_views(cell, out, [stream], {"hero": samples or (8 if flags["--quick"] else SAMPLES)},
                                      1)
    info["blender_timing"] = timing
    info["samples"] = samples or (8 if flags["--quick"] else SAMPLES)
    info["files"] = write_image(views[name][0], out / f"{name}.png", out / f"{name}_{WEB_W}.jpg")
    for p in (out / f"_bl_{name}", scene_dir, out / "_cell"):
        shutil.rmtree(p, ignore_errors=True)
    (out / f"_poses_{name}.npz").unlink(missing_ok=True)
    info.update(ok=True, on_screen=[], wall_s=round(time.perf_counter() - started, 1))
    (out / f"{name}.json").write_text(json.dumps(info, indent=1, default=str))
    for f in info["files"]:
        print(f"  {f['file']}: {f['bytes']} bytes, {f['size'][0]} x {f['size'][1]}, sha256 {f['sha256']}")


if __name__ == "__main__":
    main()
