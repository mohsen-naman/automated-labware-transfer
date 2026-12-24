"""Labware Transfer demo (T035 step 7b, D77, D78): the cell's drawing for the page's 3D view, exported from the compiled
MuJoCo model (the same model the job runner uses). Nothing is downloaded.

  .venv/bin/python operator_ui/demo/export_cell.py <out.json> --seed-base N [--faces 40000] [--official]
                                                   [--cell tubes|items]

--layout <t034 layout.json> --key <slug> (demo Layout): the cell of --cell (the item cell, or since 17 Dec 2026 the
tube cell with a tube layout: "cell": "tube") built with that layout as the server builds it
(tools/t034_layout.build_cell); its scenes are keyed "<type>@<slug>" (build.py merges them with the others).
--cell items (step 9, D78): the item cell (tools/t034_check setup, the same runner), its scene per item type (cryo2,
bottle100, bottle250); build.py merges it with the tube cell's file (the robot is the same model).

Exported:
  robot     the arm's and gripper's body tree (each body's parent, position and orientation, its hinge joint's axis,
            anchor and index in the library's joint vector: 6 arm joints then 8 gripper joints) and their visible
            geoms (the meshes of MuJoCo's default visible groups 0 to 2), coloured in neutral greys (no maker colours)
  meshes    the robot meshes, reduced by vertex clustering to about --faces faces in all, flat shaded; positions as
            int16 over each mesh's box, normals as int8, base64
  scene     per tube size, the cell as that size's job sees it (the conditions seed (base, k, 0), as the library):
            the floor, the table and every rack (boxes, world poses), and every tube (its geoms in its own frame and its
            pose at the job's start is the library's)
  holders   each holder's parameters for drawing (D78): grid nx x ny, pitch, hole, height, footprint, used pattern
  view      the live view's camera (server.py VIEW) and field of view, and the lights
The verification at the end computes the body poses from the exported tree for a recorded joint vector and compares
them with MuJoCo's (exits 1 over 1e-6 m).
"""
import base64
import json
import math
import sys
import tempfile
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
UI = HERE.parent
ROOT = UI.parent
for p in (str(HERE), str(UI), str(ROOT / "tools"), str(ROOT / "sim")):
    if p not in sys.path:
        sys.path.insert(0, p)

ROBOT_BODIES = range(1, 22)


def grey(rgba):
    y = 0.2126 * rgba[0] + 0.7152 * rgba[1] + 0.0722 * rgba[2]
    return [round(float(y), 3)] * 3 + [round(float(rgba[3]), 3)]


def decimate(verts, faces, target):
    """Vertex clustering: the smallest grid that leaves at most `target` faces. Returns (verts, faces)."""
    lo, hi = verts.min(0), verts.max(0)
    ext = float((hi - lo).max())
    if len(faces) <= target:
        return verts, faces
    best = None
    a, b = ext / 400, ext / 4
    for _ in range(18):
        cell = math.sqrt(a * b)
        key = np.floor((verts - lo) / cell).astype(np.int64)
        _, inv = np.unique(key, axis=0, return_inverse=True)
        inv = inv.reshape(-1)
        f = inv[faces]
        ok = (f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 0] != f[:, 2])
        f = np.unique(np.sort(f[ok], 1), axis=0, return_index=True)[1]
        nf = len(f)
        if nf > target:
            a = cell
        else:
            b = cell
            best = cell
    cell = best or b
    key = np.floor((verts - lo) / cell).astype(np.int64)
    uk, inv = np.unique(key, axis=0, return_inverse=True)
    inv = inv.reshape(-1)
    nv = np.zeros((len(uk), 3))
    np.add.at(nv, inv, verts)
    nv /= np.bincount(inv, minlength=len(uk))[:, None]
    f = inv[faces]
    ok = (f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 0] != f[:, 2])
    f = f[ok]
    _, idx = np.unique(np.sort(f, 1), axis=0, return_index=True)
    return nv, f[np.sort(idx)]


def pack_mesh(verts, faces):
    """Flat shaded: three vertices per face. int16 positions over the box, int8 normals."""
    p = verts[faces].reshape(-1, 3)
    n = np.cross(verts[faces[:, 1]] - verts[faces[:, 0]], verts[faces[:, 2]] - verts[faces[:, 0]])
    ln = np.linalg.norm(n, axis=1, keepdims=True)
    n = np.where(ln > 0, n / np.maximum(ln, 1e-12), [0, 0, 1])
    n = np.repeat(n, 3, axis=0)
    lo, hi = p.min(0), p.max(0)
    scale = np.maximum(hi - lo, 1e-9)
    q = np.round((p - lo) / scale * 65534 - 32767).astype(np.int16)
    nq = np.round(n * 127).astype(np.int8)
    return {"count": int(len(p)), "lo": [float(x) for x in lo], "hi": [float(x) for x in hi],
            "pos": base64.b64encode(q.tobytes()).decode(), "nrm": base64.b64encode(nq.tobytes()).decode()}


def geom_entry(m, g, robot):
    rgba = m.mat_rgba[m.geom_matid[g]] if m.geom_matid[g] >= 0 else m.geom_rgba[g]
    return {"type": {0: "plane", 3: "capsule", 5: "cylinder", 6: "box", 7: "mesh"}.get(int(m.geom_type[g]), "box"),
            "size": [round(float(x), 6) for x in m.geom_size[g]], "pos": [round(float(x), 6) for x in m.geom_pos[g]],
            "quat": [round(float(x), 6) for x in m.geom_quat[g]],
            "rgba": grey(rgba) if robot else [round(float(x), 3) for x in rgba],
            "mesh": int(m.geom_dataid[g]) if m.geom_type[g] == 7 else None}


def visible(m, g):
    return int(m.geom_group[g]) <= 2 and float(m.geom_rgba[g][3] if m.geom_matid[g] < 0 else m.mat_rgba[m.geom_matid[g]][3]) > 0


def main():
    args = sys.argv[1:]
    import t035_common as tc
    base = tc.take_option(args, "--seed-base", int, None)
    target = tc.take_option(args, "--faces", int, 40000)
    official = tc.take_flag(args, "--official")
    own = tuple(tc.take_option(args, "--own", str, "T035").split(","))   # the run's own protocols (seed guard)
    which = tc.take_option(args, "--cell", str, "tubes")
    layout_file = tc.take_option(args, "--layout", str, None)
    slug = tc.take_option(args, "--key", str, None)
    if (layout_file is None) != (slug is None):
        sys.exit("--layout and --key go together")
    if base is None or len(args) != 1 or which not in ("tubes", "items"):
        sys.exit(__doc__)
    if layout_file and (json.loads(Path(layout_file).read_text()).get("cell") == "tube") != (which == "tubes"):
        sys.exit("--layout: the layout's cell is not --cell")
    tc.check_seed_base(base, official, own=own)
    import mujoco
    import runner as rn
    import server as sv
    import labware
    import demo_trace as dtr
    rn.configure(which)
    if layout_file:
        import t034_layout as L
        cell, _ = L.build_cell(json.loads(Path(layout_file).read_text()), Path(tempfile.mkdtemp(prefix="t035exp")),
                               rn.build_cell)
    else:
        cell = rn.build_cell(Path(tempfile.mkdtemp(prefix="t035exp")))
    m = cell.model
    qadr = list(cell.ik.qadr) + list(cell.planner.grip_qadr)
    out = {"format": "tube-transfer-cell/1", "seed_base": base, "official": official, "cell": which,
           "layout": slug,
           "run": tc.run_record(base, official), "robot": [], "meshes": [], "scene": {},
           "holders": {}, "view": {**sv.VIEW, "lookat": list(sv.VIEW["lookat"]), "fovy": float(m.vis.global_.fovy),
                                   "size": list(sv.FRAME_SIZE)},
           "lights": {"head": {"ambient": list(map(float, m.vis.headlight.ambient)),
                               "diffuse": list(map(float, m.vis.headlight.diffuse)),
                               "specular": list(map(float, m.vis.headlight.specular))},
                      "dirs": [{"dir": list(map(float, m.light_dir[i])), "diffuse": list(map(float, m.light_diffuse[i])),
                                "specular": list(map(float, m.light_specular[i]))} for i in range(m.nlight)]}}
    # robot body tree
    used_meshes = set()
    for b in ROBOT_BODIES:
        js = [j for j in range(m.njnt) if m.jnt_bodyid[j] == b]
        jnt = None
        if js:
            j = js[0]
            jnt = {"axis": list(map(float, m.jnt_axis[j])), "pos": list(map(float, m.jnt_pos[j])),
                   "index": qadr.index(int(m.jnt_qposadr[j]))}
        geoms = [geom_entry(m, g, True) for g in range(m.ngeom) if m.geom_bodyid[g] == b and visible(m, g)]
        used_meshes |= {x["mesh"] for x in geoms if x["mesh"] is not None}
        out["robot"].append({"name": m.body(b).name, "parent": int(m.body_parentid[b]) - 1,
                             "pos": list(map(float, m.body_pos[b])), "quat": list(map(float, m.body_quat[b])),
                             "joint": jnt, "geoms": geoms})
    # meshes
    total = sum(int(m.mesh_facenum[i]) for i in used_meshes)
    mesh_map = {}
    faces_out = 0
    for i in sorted(used_meshes):
        va, nv = m.mesh_vertadr[i], m.mesh_vertnum[i]
        fa, nf = m.mesh_faceadr[i], m.mesh_facenum[i]
        v = m.mesh_vert[va:va + nv].astype(float)
        f = m.mesh_face[fa:fa + nf].astype(np.int64)
        v2, f2 = decimate(v, f, max(60, int(nf * target / total)))
        faces_out += len(f2)
        mesh_map[i] = len(out["meshes"])
        out["meshes"].append({"name": m.mesh(i).name, "faces_in": int(nf), **pack_mesh(v2, f2)})
    for b in out["robot"]:
        for g in b["geoms"]:
            if g["mesh"] is not None:
                g["mesh"] = mesh_map[g["mesh"]]
    out["mesh_faces"] = {"in": total, "out": faces_out}
    # the scene per size (the conditions of that size's library)
    for size in ((15, 50) if which == "tubes" else tuple(rn.ITEM_TYPES)):
        src, dst = dtr.RACKS[size]
        order = {"format": "tube-transfer-job/1", "job_id": "X", "created": "2026-12-10T10:00:00", **dtr.order_type(size),
                 "from_rack": src, "to_rack": dst, "tubes": "all", "slot_map": "same",
                 "order": "rows", "loads": 1, "operator": "X"}
        cond = rn.t8.Conditions(cell, np.random.default_rng([base, dtr.SEED_INDEX[size], 0]))
        r = rn.Runner(cell, order, None, cond)
        job = r.prepare()
        d = job.d
        mujoco.mj_forward(m, d)
        statics, tubes = [], {}
        for g in range(m.ngeom):
            b = int(m.geom_bodyid[g])
            if b in ROBOT_BODIES or not visible(m, g):
                continue
            name = m.body(b).name
            if name.startswith("tube_"):
                tubes.setdefault(name, []).append(geom_entry(m, g, False))
                continue
            e = geom_entry(m, g, False)
            R = d.xmat[b].reshape(3, 3)
            e["pos"] = [round(float(x), 6) for x in d.xpos[b] + R @ m.geom_pos[g]]
            q = np.zeros(4)
            mujoco.mju_mulQuat(q, d.xquat[b], m.geom_quat[g])
            e["quat"] = [round(float(x), 6) for x in q]
            e["body"] = name
            statics.append(e)
        skey = str(size) if slug is None else f"{size}@{slug}"
        out["scene"][skey] = {
            "statics": statics, "tube_geoms": tubes,
            "tubes_at_start": {n: [round(float(x), 6) for x in (*d.xpos[bb], *d.xquat[bb])]
                               for n, bb in cell.tube_body.items()},
            "racks": {rk: {"pos": list(map(float, d.xpos[m.body(rk).id])), "quat": list(map(float, d.xquat[m.body(rk).id]))}
                      for rk in rn.cfg.RACKS}}
        # verification: forward kinematics from the exported tree against MuJoCo's, at a joint vector of this job
        qv = np.array([d.qpos[a] for a in qadr])
        err = check_fk(out["robot"], qv, d)
        rng = np.random.default_rng(7)
        saved = d.qpos.copy()
        for _ in range(5):                       # and at random joint vectors
            for k, a in enumerate(qadr):
                d.qpos[a] = rng.uniform(-3, 3) if k < 6 else rng.uniform(-0.5, 0.8)
            mujoco.mj_kinematics(m, d)
            err = max(err, check_fk(out["robot"], np.array([d.qpos[a] for a in qadr]), d))
        d.qpos[:] = saved
        mujoco.mj_forward(m, d)
        out["scene"][skey]["fk_check_m"] = err
        job.close()
        cond.restore()
        if err > 1e-6:
            sys.exit(f"forward kinematics check failed: {err} m")
    # holders (D78): every holder type's drawing parameters
    for name, rt in {**{k: v[0] for k, v in rn.cfg.RACKS.items()}}.items():
        out["holders"][name] = holder_params(rt)
    for name, rt in labware.ITEM_RACK_TYPES.items():
        out["holders"][name] = holder_params(rt)
    Path(args[0]).write_text(json.dumps(out, separators=(",", ":")))
    print(f"exported {len(out['robot'])} robot bodies, {len(out['meshes'])} meshes, faces {total} -> {faces_out}, "
          f"fk check {[out['scene'][s]['fk_check_m'] for s in out['scene']]} m, {Path(args[0]).stat().st_size / 1e6:.2f} MB")


def holder_params(rt):
    fp = getattr(rt, "footprint", None)
    return {"type": rt.name, "nx": rt.nx, "ny": rt.ny, "pitch": rt.pitch, "hole": rt.hole, "grid_z": rt.grid_z,
            "footprint": list(fp) if fp else list(rt.size_xy), "pattern": getattr(rt, "pattern", "all"),
            "item": rt.tube.name}


def quat_mul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                     w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2])


def quat_rot(q, v):
    w, x, y, z = q
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    return R @ v


def fk(robot, qv):
    """Body world poses from the exported tree (as MuJoCo: parent pose, body offset, then the hinge about its anchor)."""
    poses = []
    for b in robot:
        if b["parent"] < 0:
            pp, pq = np.zeros(3), np.array([1.0, 0, 0, 0])
        else:
            pp, pq = poses[b["parent"]]
        p = pp + quat_rot(pq, np.array(b["pos"]))
        q = quat_mul(pq, np.array(b["quat"]))
        if b["joint"]:
            ang = qv[b["joint"]["index"]]
            ax = np.array(b["joint"]["axis"])
            anchor = p + quat_rot(q, np.array(b["joint"]["pos"]))
            qj = np.array([math.cos(ang / 2), *(math.sin(ang / 2) * ax)])
            q = quat_mul(q, qj)
            p = anchor - quat_rot(q, np.array(b["joint"]["pos"]))
        poses.append((p, q))
    return poses


def check_fk(robot, qv, d):
    poses = fk(robot, qv)
    return float(max(np.linalg.norm(p - d.xpos[i + 1]) for i, (p, _) in enumerate(poses)))


if __name__ == "__main__":
    main()
