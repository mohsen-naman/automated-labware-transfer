"""T009 camera check: can the overhead rack_rgbd camera be Agent 1's main camera, or is a new fixed camera needed?

Usage: .venv/bin/python tools/t009_camera_check.py <out dir>

A design check (development, not a study). For the overhead camera, the proposed main camera
(cell_config.MAIN_CAMERA) and three other fixed positions, it measures with the renderer's segmentation image:
  held_tube_visible   the visible fraction of a held tube (pixels seen with everything rendered, over pixels seen
                      with only the tubes, racks and table rendered), with the gripper above every slot of all six
                      racks (108 slots) at the transit height and 3 cm above the cap grasp height: 216 poses;
  gripper_px          visible gripper pixels at those poses;
  caps_visible        source-rack caps with at least 30 visible pixels, with the arm at the park pose;
and saves the crop around the gripper that each camera gives at a carry pose (PNG).
The segmentation image and the tube poses are simulator truth: used here only to choose the camera.
"""
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "sim"), str(ROOT / "controller"), str(ROOT / "supervisor"), str(ROOT / "tools")]

import mujoco  # noqa: E402
import numpy as np  # noqa: E402
from PIL import Image  # noqa: E402

import cell_config as cfg  # noqa: E402

cfg.MAIN_CAMERA_ENABLED = True
import cell  # noqa: E402

OTHERS = (  # name, position, look-at, fovy: alternatives considered
    ("alt_front", (1.55, 0.0, 1.25), (0.05, 0.0, 0.05), 55.0),
    ("alt_side", (0.05, -1.65, 1.25), (0.05, 0.0, 0.05), 55.0),
    ("alt_back_corner", (-1.2, -1.2, 1.4), (0.05, 0.0, 0.05), 55.0),
)
cell.CAMERAS = tuple(cfg.CAMERAS) + tuple((n, p, t) for n, p, t, _ in OTHERS)

import agent1  # noqa: E402
import transfer as tr  # noqa: E402
from cell import slot_xy  # noqa: E402
from planner import Planner, PlanError  # noqa: E402
from t003_grasp_check import GravCell, PLAN_MARGIN  # noqa: E402


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    out = Path(sys.argv[1]).resolve()
    out.mkdir(parents=True, exist_ok=True)
    c = GravCell(out)
    c.planner = Planner(c.model, cfg.PINCH_SITE, cfg.ARM_JOINTS, PLAN_MARGIN)
    m = c.model
    for n, _, _, fov in OTHERS:
        m.cam_fovy[m.camera(n).id] = fov
    W, H = cfg.MAIN_CAMERA[4]
    cams = [cfg.SUPERVISOR_CAMERA[0], cfg.MAIN_CAMERA[0]] + [x[0] for x in OTHERS]
    calib = {n: agent1.Calibration(m, n, (W, H)) for n in cams}
    seg_r = mujoco.Renderer(m, height=H, width=W)
    seg_r.enable_segmentation_rendering()
    rgb_r = mujoco.Renderer(m, height=H, width=W)
    only_static = mujoco.MjvOption()
    only_static.geomgroup[:] = 0
    only_static.geomgroup[0] = 1            # tubes, racks, table (the robot's visual geoms are in groups 1-2)
    grip_geoms = [g for g in range(m.ngeom) if m.geom_bodyid[g] in c.gripper_bodies]
    d = mujoco.MjData(m)
    rows = {n: [] for n in cams}
    crops = {}
    for rack, (rt, centre, _) in cfg.RACKS.items():
        tube = f"tube_{'r15' if rt.tube.name == '15ml' else 'r50'}_src_0_0"
        tb = c.tube_body[tube]
        tgeoms = [g for g in range(m.ngeom) if m.geom_bodyid[g] == tb]
        adr = m.jnt_qposadr[m.body_jntadr[tb]]
        for i in range(rt.nx):
            for j in range(rt.ny):
                x, y = slot_xy(rt, centre, i, j)
                cap_z = rt.base_t + 0.0005 + rt.tube.length - rt.tube.cap_h / 2
                for hname, z in (("transit", tr.TRANSIT_Z), ("low", cap_z + 0.03)):
                    try:
                        q, _ = c.planner.solve(np.array([x, y, z]), tr.down(), np.array(cfg.HOME),
                                               np.zeros(len(c.planner.grip_qadr)))
                    except PlanError:
                        continue
                    d.qpos[:] = m.qpos0
                    d.qpos[c.ik.qadr] = q
                    d.qpos[adr:adr + 7] = [x, y, z - (rt.tube.length - rt.tube.cap_h / 2), 1, 0, 0, 0]
                    mujoco.mj_forward(m, d)
                    for cam in cams:
                        seg_r.update_scene(d, camera=cam)
                        s = seg_r.render()[..., 0]
                        seg_r.update_scene(d, camera=cam, scene_option=only_static)
                        s0 = seg_r.render()[..., 0]
                        full = int(np.isin(s0, tgeoms).sum())
                        rows[cam].append({"rack": rack, "slot": [i, j], "height": hname,
                                          "held_tube_visible": round(int(np.isin(s, tgeoms).sum()) / max(1, full), 3),
                                          "gripper_px": int(np.isin(s, grip_geoms).sum())})
                        if rack == "r50_dst" and (i, j) == (1, 1) and hname == "transit":
                            rgb_r.update_scene(d, camera=cam)
                            img, _ = agent1.crop(rgb_r.render(), np.zeros((H, W), np.float32), calib[cam],
                                                 d.site_xpos[c.pinch])
                            crops[cam] = img
    d.qpos[:] = m.qpos0
    q_park, _ = c.planner.solve(np.array(tr.PARK_PINCH), tr.down(), np.array(cfg.HOME),
                                np.zeros(len(c.planner.grip_qadr)))
    d.qpos[c.ik.qadr] = q_park
    mujoco.mj_forward(m, d)
    summary = {}
    for cam in cams:
        seg_r.update_scene(d, camera=cam)
        s = seg_r.render()[..., 0]
        caps = sum(int((s == m.geom(f"{n}_cap").id).sum() >= 30) for n in c.tube_body)
        v = np.array([r["held_tube_visible"] for r in rows[cam]])
        gp = np.array([r["gripper_px"] for r in rows[cam]])
        summary[cam] = {"poses": len(v), "held_tube_visible_mean": round(float(v.mean()), 3),
                        "held_tube_visible_min": round(float(v.min()), 3),
                        "poses_below_30pct": int((v < 0.3).sum()), "poses_below_80pct": int((v < 0.8).sum()),
                        "gripper_px_median": int(np.median(gp)), "caps_visible_at_park": caps,
                        "caps_total": len(c.tube_body)}
        print(cam, summary[cam], flush=True)
    tiles = [Image.fromarray((crops[cam][:3].transpose(1, 2, 0) * 255).astype(np.uint8)).resize((192, 192))
             for cam in cams if cam in crops]
    canvas = Image.new("RGB", (192 * len(tiles), 192))
    for k, t in enumerate(tiles):
        canvas.paste(t, (192 * k, 0))
    canvas.save(out / "carry_crops.png")
    for cam in cams:
        rgb_r.update_scene(d, camera=cam)
        Image.fromarray(rgb_r.render()).save(out / f"park_{cam}.png")
    (out / "camera_check.json").write_text(json.dumps({"cameras": cams, "crop_order": [c_ for c_ in cams if c_ in crops],
                                                       "summary": summary, "rows": rows}, indent=1))


if __name__ == "__main__":
    main()
