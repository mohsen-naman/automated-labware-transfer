"""T040 (owner, via the Main Reviewer): one static overview still of the whole cell, every item type on one table.

Usage:
  .venv/bin/python tools/t040_overview.py <output directory> [--check-only] [--quick] [--samples N]

STATIC OVERVIEW, NO JOB REPLAYED; HOLDER PLACES CHOSEN FOR THE PICTURE (not t034_layout's 16 spots). No test ran
with these holders on one table: the picture is built from the cell models as they are, not from a run. Every full
holder is filled as the model builds it (the build-time fill pattern, cell.FILLS), every empty one is empty, every
item upright at its slot as the model places it, the robot at rest (cell_config.HOME, gripper open).

The holders (owner): 12, two of each of 6 types (15 mL rack, 50 mL rack, two cryovial racks, 100 mL plate, 250 mL
plate). One straight row per side, centred, in the order ORDER: the 6 full ones on the side toward the camera, the
same order empty on the far side, mirrored across the robot's x axis (ROW_Y, GAP). Checked: every two footprints at least t034_layout.MIN_GAP_M
apart and every footprint EDGE_MARGIN_M inside the table (asserted); each holder's slot distances from the arm's axis
against the arm's reach (REACH_M, reported); no holder more than HIDDEN_MAX hidden by the robot in the image
(hidden_shares, a projection check; the still is not rendered otherwise).

How it is built: the tube cell and the item cell are separate models (items.enable changes module state), so each
part is built in its own process with tools/t034_check.py's setup and build, its holders placed by
t034_layout.apply: the tube cell (both tube racks of each size), the item cell (the plates and one cryovial pair) and
a second item cell (the second cryovial pair). Holders a cell needs but the picture does not use are built off the
table and not exported. The parts' exports (t014's export_scene, t040_render.export_item_scene) are joined into one
scene, the robot from the item cell, each part's body ids offset (PARTS), and drawn by tools/t040_overview_scene.py:
t014's builders for the tube racks and tubes, t040_item_scene's for the items and holders, in t014's room, lights and
hero camera (the stills' camera). No overlay, no text.

Writes overview.png (1920 x 1080), overview_1600.jpg (1600 px wide) and overview.json (the holder places, the
checks, sizes and SHA-256).
"""
import json
import shutil
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "sim"), str(ROOT / "controller"), str(ROOT / "supervisor"), str(ROOT / "tools")]

import numpy as np  # noqa: E402

SAMPLES = 32
WHAT = "static overview, no job replayed; holder places chosen for the picture"
OFF_TABLE = [(3.0, 0.0), (3.0, 0.5), (3.0, 1.0), (3.0, 1.5), (3.0, 2.0), (3.0, 2.5)]   # built, not shown
# The owner's overview layout (v3, 12 holders): one straight row per side, centred on the robot's axis, in the order
# ORDER by x (left to right in the hero camera's image). The front row (y = -ROW_Y, toward the camera; it stands at
# x = 1.9, y = -1.55) holds the 6 full holders, the back row (y = +ROW_Y) the same order empty, mirrored across the
# robot's x axis, so each holder faces its partner. Footprints GAP apart along the row.
# Why ROW_Y = 0.52 (development, hidden_shares and the reach): the robot at rest hides a band of the back half from
# its base towards the back-left corner; a closer back row puts its left cryovial and 15 mL racks into it (at 0.48 m
# 10 % and 2 % hidden, at 0.50 m 3 % and 1 %), while from 0.54 m the 250 mL plate's farthest slot passes the arm's
# reach (0.791 m). At 0.52 m nothing is hidden and every slot is within 0.441 to 0.776 m. A straight row fits: no arc.
ORDER = [("cryo_a", "rackSBS24"), ("rack15", "rack15"), ("rack50", "rack50"), ("plate100", "plateB100"),
         ("plate250", "plateB250"), ("cryo_b", "rackSBS24")]
ROW_Y = 0.52
GAP = 0.03
# Which model holder draws each picture holder: (part, the cell's holder name). Each part is one cell model built in
# its own process; the item cell has one cryovial pair, so a second item cell ("item2") draws the second pair.
MODEL = {("rack15", True): ("tube", "r15_src"), ("rack15", False): ("tube", "r15_dst"),
         ("rack50", True): ("tube", "r50_src"), ("rack50", False): ("tube", "r50_dst"),
         ("plate250", True): ("item", "b250_src"), ("plate250", False): ("item", "b250_dst"),
         ("plate100", True): ("item", "b100_src"), ("plate100", False): ("item", "b100_dst"),
         ("cryo_a", True): ("item", "c2_src"), ("cryo_a", False): ("item", "c2_dst"),
         ("cryo_b", True): ("item2", "c2_src"), ("cryo_b", False): ("item2", "c2_dst")}
PARTS = {"tube": {"cell": "tube", "setup": ["tube50"], "offset": 1000, "rename": {}},
         "item": {"cell": "item", "setup": ["cryo2"], "offset": 0, "rename": {}},
         "item2": {"cell": "item", "setup": ["cryo2"], "offset": 2000, "rename": {"c2_src": "c2b_src",
                                                                                   "c2_dst": "c2b_dst"}}}
REACH_M = (0.22, 0.78)     # t034_layout: the arm reaches every grasp yaw from 0.22 to 0.78 m from its axis
EDGE_MARGIN_M = 0.03       # every footprint at least this far inside the table edge


def places():
    """{label_full|label_empty: place} and the checks: footprints >= MIN_GAP_M apart, on the table, slot reach."""
    import cell_config as cfg
    import t034_layout as L
    from cell import holder_slots, slot_xy
    widths = [L.RACK_TYPES[t].size_xy[0] for _, t in ORDER]
    x = -(sum(widths) + GAP * (len(ORDER) - 1)) / 2
    out = {}
    for k, ((label, t), w0) in enumerate(zip(ORDER, widths)):
        cx = round(x + w0 / 2, 4)
        x += w0 + GAP
        for full, sy in ((True, -1.0), (False, 1.0)):
            part, model = MODEL[(label, full)]
            xy = [cx, round(sy * ROW_Y, 4)]
            rt = L.RACK_TYPES[t]
            r = [float(np.hypot(*slot_xy(rt, xy, i, j))) for i, j in holder_slots(rt)]
            w, d = rt.size_xy
            out[f"{label}_{'full' if full else 'empty'}"] = {
                "type": t, "xy": xy, "filled": full, "row": "front (y < 0, camera side)" if full else
                "back (y > 0)", "order": k + 1, "part": part, "model_holder": model,
                "slot_reach_m": [round(min(r), 3), round(max(r), 3)],
                "table_margin_m": round(min(cfg.TABLE_HALF[0] - abs(xy[0]) - w / 2,
                                            cfg.TABLE_HALF[1] - abs(xy[1]) - d / 2), 4)}
    names = list(out)
    gaps = {f"{a}|{b}": round(L._gap((out[a]["type"], out[a]["xy"]), (out[b]["type"], out[b]["xy"])), 4)
            for i, a in enumerate(names) for b in names[i + 1:]}
    assert min(gaps.values()) >= L.MIN_GAP_M, f"footprints closer than {L.MIN_GAP_M} m: {gaps}"
    margin = min(v["table_margin_m"] for v in out.values())
    assert margin >= EDGE_MARGIN_M, f"a footprint within {margin} m of the table edge"
    reach = [k for k, v in out.items() if v["slot_reach_m"][0] < REACH_M[0] or v["slot_reach_m"][1] > REACH_M[1]]
    return out, {"min_gap_m": min(gaps.values()), "rule_min_gap_m": L.MIN_GAP_M, "closest": min(gaps, key=gaps.get),
                 "min_table_margin_m": margin, "reach_m": list(REACH_M),
                 "slots_outside_reach": {k: out[k]["slot_reach_m"] for k in reach}}


HIDDEN_MAX = 0.05          # no holder (its box up to its items' tops) more than this share hidden by the robot


def _hull(pts):
    """Convex hull of 2-D points (monotone chain), as a list of tuples."""
    pts = sorted(set(map(tuple, np.round(pts, 1))))
    if len(pts) < 3:
        return pts

    def half(seq):
        h = []
        for q in seq:
            while len(h) >= 2 and ((h[-1][0] - h[-2][0]) * (q[1] - h[-2][1])
                                   - (h[-1][1] - h[-2][1]) * (q[0] - h[-2][0])) <= 0:
                h.pop()
            h.append(q)
        return h
    lo, hi = half(pts), half(pts[::-1])
    return lo[:-1] + hi[:-1]


def hidden_shares(model, d, boxes, cam, size, scale=0.25):
    """Rendering check (no Blender): the share of each holder's image (its footprint box, from the table up to its
    items' tops when full) covered by a robot part nearer the camera than the holder's centre. The robot's visual
    meshes (state d) and the boxes are projected with the hero camera's pinhole (t014's view_check projection),
    rasterised at `scale` of the image size. boxes: {name: (type, xy, filled)}."""
    import mujoco
    from PIL import Image, ImageDraw
    import t014_render_compare as R14
    import t034_layout as L
    W, H = int(size[0] * scale), int(size[1] * scale)
    pos = np.asarray(cam["pos"], float)
    R = R14.look_mat(cam["pos"], cam["target"])
    f = (H / 2) / np.tan(np.radians(cam["fovy"]) / 2)

    def project(P):
        c = (np.atleast_2d(P) - pos) @ R
        depth = -c[:, 2]
        return np.stack([W / 2 + c[:, 0] / depth * f, H / 2 - c[:, 1] / depth * f], 1), depth
    parts = []
    err = np.errstate(divide="ignore", over="ignore", invalid="ignore")   # NumPy's spurious matmul flags (view_check)
    err.__enter__()
    for g in range(model.ngeom):
        if model.geom_group[g] != 2 or model.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH:
            continue
        mid = model.geom_dataid[g]
        v = model.mesh_vert[model.mesh_vertadr[mid]:model.mesh_vertadr[mid] + model.mesh_vertnum[mid]][::3]
        uv, dep = project(d.geom_xpos[g] + v @ d.geom_xmat[g].reshape(3, 3).T)
        parts.append((_hull(uv), float(dep.min())))
    out = {}
    for name, (t, xy, filled) in boxes.items():
        rt = L.RACK_TYPES[t]
        w, dd = rt.size_xy
        top = (rt.base_t + rt.tube.length) if filled else rt.grid_z
        corners = [(xy[0] + sx * w / 2, xy[1] + sy * dd / 2, z) for sx in (-1, 1) for sy in (-1, 1) for z in (0, top)]
        uv, dep = project(np.array(corners))
        hm = Image.new("1", (W, H))
        ImageDraw.Draw(hm).polygon(_hull(uv), fill=1)
        rm = Image.new("1", (W, H))
        for hull, dmin in parts:
            if dmin < float(dep.mean()) and len(hull) >= 3:
                ImageDraw.Draw(rm).polygon(hull, fill=1)
        a, b = np.asarray(hm, bool), np.asarray(rm, bool)
        out[name] = round(float((a & b).sum() / max(a.sum(), 1)), 3)
    err.__exit__(None, None, None)
    return out


def part(kind, out):
    """One cell, built and exported (its own process)."""
    import mujoco
    import cell as cell_mod
    import cell_config as cfg
    import t014_render_compare as R14
    import t034_check as T
    import t034_layout as L
    import t040_record as REC
    import t040_render as RND
    spec = PARTS[kind]
    pl, _ = places()
    mine = {v["model_holder"]: v for v in pl.values() if v["part"] == kind}
    T.setup(spec["setup"])
    ref = L.default_layout(spec["cell"])
    racks, off = {}, iter(OFF_TABLE)
    for name, (t, _, _) in ref["racks"].items():
        racks[name] = ([mine[name]["type"], mine[name]["xy"], mine[name]["filled"]] if name in mine
                       else [t, list(next(off)), False])
    layout = {"name": "overview", "racks": racks, "park": list(ref["park"]),
              **({"cell": "tube"} if spec["cell"] == "tube" else {})}
    L.apply(layout)
    folder = out / f"_part_{kind}"
    shutil.rmtree(folder, ignore_errors=True)
    (folder / "_cell").mkdir(parents=True)
    cell = T.build(folder / "_cell")
    m = cell.model
    d = mujoco.MjData(m)
    for jn, q in zip(cfg.ARM_JOINTS, cfg.HOME):            # the robot at rest
        d.qpos[m.jnt_qposadr[m.joint(jn).id]] = q
    mujoco.mj_forward(m, d)
    shown = list(mine)
    if spec["cell"] == "item":
        fills = {}
        for name in cell.tube_body:
            rack, (i, j) = R14.tube_slot(name)
            rt = cfg.RACKS[rack][0]
            fills[name] = float(cell_mod.FILLS[(i * rt.ny + j) % len(cell_mod.FILLS)])
        scene = RND.export_item_scene(cell, {"fills": fills}, folder / "scene", dict(R14.HERO_CAM))
        scene["items"] = [it for it in scene["items"] if R14.tube_slot(it["name"])[0] in shown]
        key = "items"
    else:
        scene = R14.export_scene(cell, folder / "scene")
        scene["tubes"] = [t for t in scene["tubes"] if R14.tube_slot(t["name"])[0] in shown]
        key = "tubes"
    scene["racks"] = [r for r in scene["racks"] if r["name"] in shown]
    states = [(m.body_pos.copy(), d.qpos.copy(), None, None)]
    R14.export_poses(cell, scene, states, folder / "poses.npz")
    o = spec["offset"]
    for r in scene["racks"]:
        r["family"] = spec["cell"]
    for x in scene[key] + scene["racks"]:
        x["body"] += o
        for a, b in spec["rename"].items():       # a second copy of a holder: its own object names in Blender
            x["name"] = x["name"].replace(a, b)
    if kind != "item":
        scene["geoms"] = []                       # the robot is drawn once, from the item cell
    scene["show_bodies"] = [x["body"] for x in scene[key] + scene["racks"]]
    (folder / "scene" / "scene.json").write_text(json.dumps(scene))
    tilts = {n: round(t, 3) for n, (t, _) in REC.item_tilts(cell, d.qpos).items() if R14.tube_slot(n)[0] in shown}
    info = {"part": kind, "holders_shown": {v_name: lab for lab, v in pl.items() if v["part"] == kind
                                            for v_name in [v["model_holder"]]},
            "holders_built_off_table": [n for n in racks if n not in mine], "items_shown": len(scene[key]),
            "worst_tilt_deg": max(tilts.values()) if tilts else 0.0,
            "hidden_by_robot": hidden_shares(m, d, {n: (mine[n]["type"], mine[n]["xy"], mine[n]["filled"])
                                                    for n in shown}, dict(R14.HERO_CAM), R14.SIZE),
            "view_check": R14.view_check(cell, states, dict(R14.HERO_CAM), R14.SIZE, shown, every=1)}
    (folder / "part.json").write_text(json.dumps(info, indent=1))
    print(json.dumps(info), flush=True)


def merge(out):
    """One scene and one pose file from the parts (the body ids already offset per part)."""
    base = json.loads((out / "_part_item" / "scene" / "scene.json").read_text())
    scene = dict(base, tubes=[], items=[], racks=[])
    poses, ids, pos, quat = None, [], [], []
    for kind, spec in PARTS.items():
        sc = json.loads((out / f"_part_{kind}" / "scene" / "scene.json").read_text())
        scene["tubes"] += sc.get("tubes", [])
        scene["items"] += sc.get("items", [])
        scene["racks"] += sc["racks"]
        P = np.load(out / f"_part_{kind}" / "poses.npz")
        bid = np.array(P["body_ids"]) + spec["offset"]
        show = set(sc["show_bodies"])
        if kind == "item":             # the robot's bodies, and the shown holders and items
            show |= {g["body"] for g in base["geoms"]}
            poses = {k: P[k] for k in P.files}
        keep = np.array([int(b) in show for b in bid])
        ids.append(bid[keep])
        pos.append(P["pos"][:, keep])
        quat.append(P["quat"][:, keep])
    poses.update(body_ids=np.concatenate(ids), pos=np.concatenate(pos, axis=1), quat=np.concatenate(quat, axis=1))
    scene["body_ids"] = sorted(int(b) for b in poses["body_ids"])
    sd = out / "_scene"
    shutil.rmtree(sd, ignore_errors=True)
    sd.mkdir(parents=True)
    (sd / "scene.json").write_text(json.dumps(scene))
    shutil.copy(out / "_part_item" / "scene" / "meshes.npz", sd / "meshes.npz")
    np.savez_compressed(out / "_poses_overview.npz", **poses)
    return sd, out / "_poses_overview.npz"


def main():
    args = sys.argv[1:]
    if "--part" in args:
        k = args.index("--part")
        part(args[k + 1], Path(args[0]).resolve())
        return
    samples = SAMPLES
    if "--samples" in args:
        k = args.index("--samples")
        samples = int(args[k + 1])
        del args[k:k + 2]
    check_only, quick = "--check-only" in args, "--quick" in args
    args = [a for a in args if a not in ("--check-only", "--quick")]
    if len(args) != 1:
        sys.exit(__doc__)
    out = Path(args[0]).resolve()
    out.mkdir(parents=True, exist_ok=True)
    started = time.perf_counter()
    pl, gap = places()
    info = {"still": "overview", "what": WHAT,
            "evidence": "a static picture of the cell models (no job replayed, no run); development render",
            "holders": pl, "gap_check": gap,
            "state": "the cell models as built: sources full (build-time fill pattern), destinations empty, items "
                     "upright at their slots as the model places them, the robot at rest (cell_config.HOME, gripper "
                     "open)", "parts": {}}
    for kind in PARTS:                                  # one process at a time
        r = subprocess.run([sys.executable, __file__, str(out), "--part", kind], capture_output=True, text=True)
        if r.returncode:
            sys.exit(f"{kind} part failed:\n{r.stdout[-2000:]}\n{r.stderr[-3000:]}")
        info["parts"][kind] = json.loads((out / f"_part_{kind}" / "part.json").read_text())
    ok = all(p["view_check"]["states_with_a_rack_cut"] == 0 and p["worst_tilt_deg"] <= 10.0
             and max(p["hidden_by_robot"].values()) <= HIDDEN_MAX
             for p in info["parts"].values())
    print(json.dumps({k: {"view": v["view_check"], "tilt": v["worst_tilt_deg"], "items": v["items_shown"],
                          "hidden": v["hidden_by_robot"]}
                      for k, v in info["parts"].items()}), flush=True)
    if not ok or check_only:
        info.update(ok=ok, wall_s=round(time.perf_counter() - started, 1))
        (out / "overview.json").write_text(json.dumps(info, indent=1))
        sys.exit(0 if ok else 1)
    sd, poses = merge(out)
    import t014_render_compare as R14
    import t040_layout_stills as S
    size = R14.QUICK_SIZE if quick else R14.SIZE
    samples = 8 if quick else samples
    odir = out / "_bl_overview"
    odir.mkdir(exist_ok=True)
    with open(odir / "log.txt", "w") as log:
        r = subprocess.run([R14.BLENDER, "-b", "--factory-startup", "--python",
                            str(ROOT / "tools" / "t040_overview_scene.py"), "--", str(sd), str(poses), str(odir),
                            "--view", "hero", "--size", "x".join(map(str, size)), "--frames", "0:1",
                            "--samples", str(samples)], stdout=log, stderr=subprocess.STDOUT)
    frame = odir / "f00000.jpg"
    if r.returncode or not frame.exists():
        sys.exit("Blender failed: " + (odir / "log.txt").read_text()[-2000:])
    info["files"] = S.write_image(frame, out / "overview.png", out / f"overview_{S.WEB_W}.jpg")
    info.update(ok=True, on_screen=[], camera=dict(R14.HERO_CAM), size=list(size), samples=samples,
                blender_script="t040_overview_scene.py", wall_s=round(time.perf_counter() - started, 1))
    (out / "overview.json").write_text(json.dumps(info, indent=1))
    for p in [odir, sd] + [out / f"_part_{k}" for k in PARTS]:
        shutil.rmtree(p, ignore_errors=True)
    poses.unlink(missing_ok=True)
    for f in info["files"]:
        print(f"  {f['file']}: {f['bytes']} bytes, {f['size'][0]} x {f['size'][1]}, sha256 {f['sha256']}")


if __name__ == "__main__":
    main()
