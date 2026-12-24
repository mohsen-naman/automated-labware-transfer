"""T024 dataset: the agent's proposal crops from randomised scenes (tools/t024_scene.py), with truth labels.

Usage:
  .venv/bin/python tools/t024_dataset.py <out dir> --split train|val --range A-B [--none-keep 0.3] [--augment]
--augment (v3): each scene also as AUG_VIEWS views with a corrupted depth image (corrupt_depth).
Writes <out dir>/<split>_<A>_<B>.npz (crops as uint8, size measurements, labels) and a .jsonl with one line per scene
(the rack finder's and mark reader's results against the truth, for the record).

Each crop is made exactly as the runtime agent makes it (supervisor/agent_id.py: Ortho, find_racks, read_mark,
proposals), from the rendered colour and depth images and the camera's calibration. Truth is used only for labels:
  slot proposal   the object whose base centre lies within the slot's disc (and low: standing in the rack), else none
  free proposal   the object whose pixels cover at least half the proposal's cells (segmentation render), else none
Empty-slot crops are many and alike: a share --none-keep of them is kept (recorded).
"""
import json
import math
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "sim"), str(ROOT / "controller"), str(ROOT / "supervisor"), str(ROOT / "tools")]

import numpy as np  # noqa: E402

import agent_id as ag  # noqa: E402
import labware as lw  # noqa: E402
import t024_scene as ts  # noqa: E402

CLS = {c: k for k, c in enumerate(lw.CLASSES)}


def label_proposals(scene, props, lab, om, segid):
    """Truth labels for proposals: class index, pose (0 standing, 1 lying, -1 none), object name."""
    m = scene.model
    truth = scene.truth(segid)
    objs = {o["name"]: o for o in truth["objects"]}
    body_name = {b: n for n, b in scene.obj_body.items()}
    # the body each ortho cell shows (through the pixel it came from)
    pix = om.pix
    geom = np.where(pix >= 0, segid.reshape(-1)[np.clip(pix, 0, None)], -1)
    body = np.where(geom >= 0, m.geom_bodyid[np.clip(geom, 0, None)], -1)
    out = []
    for p in props:
        if p["kind"] == "slot":
            best = None
            for o in truth["objects"]:
                if o["xyz"][2] > 0.02:
                    continue
                dist = math.hypot(o["xyz"][0] - p["centre"][0], o["xyz"][1] - p["centre"][1])
                if dist <= p["radius"] and (best is None or dist < best[0]):
                    best = (dist, o)
            if best is None:
                out.append((CLS["none"], -1, None))
            else:
                o = best[1]
                out.append((CLS[o["class"]], 0 if o["pose"] == "standing" else 1, o["name"]))
        else:
            k = p["label_id"]
            sel = lab == k
            b = body[sel]
            ids, cnt = np.unique(b[b >= 0], return_counts=True)
            if len(ids) == 0:
                out.append((CLS["none"], -1, None))
                continue
            top = int(ids[cnt.argmax()])
            if top in body_name and cnt.max() >= 0.5 * sel.sum():
                o = objs[body_name[top]]
                out.append((CLS[o["class"]], 0 if o["pose"] == "standing" else 1, o["name"]))
            else:
                out.append((CLS["none"], -1, None))
    return out, truth


# v3: each scene also gives AUG_VIEWS views with a corrupted depth image, as a real depth camera gives it: Gaussian
# noise and no depth near depth steps and at random pixels, each view's levels drawn from these ranges.
AUG_VIEWS = 1
AUG_SIGMA_MM = (0.5, 2.5)
AUG_STEP_M = (0.006, 0.015)
AUG_GROW_PX = (0, 1, 2)
AUG_DROPOUT_P = (0.0, 0.01)


def corrupt_depth(depth, rng):
    from scipy import ndimage
    d = depth + rng.normal(0, rng.uniform(*AUG_SIGMA_MM) / 1000, depth.shape).astype(np.float32)
    thr = rng.uniform(*AUG_STEP_M)
    step = np.zeros(depth.shape, bool)
    dx, dy = np.abs(np.diff(depth, axis=1)) > thr, np.abs(np.diff(depth, axis=0)) > thr
    step[:, 1:] |= dx
    step[:, :-1] |= dx
    step[1:] |= dy
    step[:-1] |= dy
    grow = int(rng.choice(AUG_GROW_PX))
    if grow:
        step = ndimage.binary_dilation(step, iterations=grow)
    d[step | (rng.random(depth.shape) < rng.uniform(*AUG_DROPOUT_P))] = np.nan
    return d


def run_scene(seed, split, index, views=1, rng=None):
    sc = ts.draw(seed, split, index)
    s = ts.Scene(sc)
    rgb, depth0, segid = s.render()
    calib = ag.CameraCalib.from_config()
    out = []
    for v in range(views):
        depth = depth0 if v == 0 else corrupt_depth(depth0, rng)
        out.append(_view(s, sc, calib, rgb, depth, segid))
    return out


def _view(s, sc, calib, rgb, depth, segid):
    with np.errstate(all="ignore"):
        P = calib.points(depth).reshape(-1, 3)
        if ag.LEVEL:
            P, _ = ag.level(P)
        om = ag.Ortho(P, rgb)
        sel = np.isfinite(P[:, 2]) & (P[:, 2] < ag.ROBOT_ABOVE_M)
        racks = ag.find_racks(P[sel])
        col = rgb.reshape(-1, 3)[sel]
        for r in racks:
            rt = lw.RACK_TYPES[r["type"]]
            r["mark"] = ag.read_mark(P[sel], col, rt, r["centre"], r["yaw"])
            r["yaw_full"] = r["mark"]["yaw"] if r["mark"]["status"] == "ok" else r["yaw"]
        props, lab = ag.proposals(om, racks)
    for p in props:
        if p["kind"] == "slot":
            p["radius"] = lw.RACK_TYPES[racks[p["rack"]]["type"]].pitch / 2 - 0.001
    labels, truth = label_proposals(s, props, lab, om, segid)
    return sc, truth, racks, props, labels


def main():
    args = sys.argv[1:]
    out = Path(args[0])
    out.mkdir(parents=True, exist_ok=True)
    split = args[args.index("--split") + 1]
    a, b = (int(x) for x in args[args.index("--range") + 1].split("-"))
    none_keep = float(args[args.index("--none-keep") + 1]) if "--none-keep" in args else 0.3
    rng = np.random.default_rng(ts.SPLITS[split] + 7_000_000 + a)
    views = 1 + (AUG_VIEWS if "--augment" in args else 0)
    X, F, Y, Q, META = [], [], [], [], []
    t0 = time.perf_counter()
    with open(out / f"{split}_{a}_{b}.jsonl", "w") as fh:
        for i in range(a, b + 1):
            for vi, (sc, truth, racks, props, labels) in enumerate(run_scene(ts.SPLITS[split] + i, split, i, views, rng)):
                kept = 0
                for p, (c, pose, name) in zip(props, labels):
                    if p["kind"] == "slot" and c == CLS["none"] and rng.random() > none_keep:
                        continue
                    x = np.clip(p["crop"], 0, 1)
                    X.append(np.round(x * 255).astype(np.uint8))
                    F.append(p["feat"])
                    Y.append(c)
                    Q.append(pose)
                    META.append((i, 0 if p["kind"] == "slot" else 1, vi))
                    kept += 1
                fh.write(json.dumps({"index": i, "view": vi, "seed": sc["seed"], "racks": [{k: v for k, v in r.items()} for r in racks],
                                     "truth_racks": truth["racks"], "objects": len(truth["objects"]),
                                     "proposals": len(props), "kept": kept}, default=float) + "\n")
                print(f"{split} {i} view {vi}: {len(props)} proposals, {kept} kept ({time.perf_counter() - t0:.0f} s)", flush=True)
    np.savez_compressed(out / f"{split}_{a}_{b}.npz", x=np.stack(X), f=np.stack(F), y=np.array(Y, np.int64),
                        pose=np.array(Q, np.int64), meta=np.array(META, np.int64), none_keep=none_keep)


if __name__ == "__main__":
    main()
