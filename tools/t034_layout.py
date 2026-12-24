"""T034 step 10 (D89, owner's decision): holder positions per job.

The cell plan names every holder's position before a job; only the holder positions and the robot's motion change.
The default layout (sim/cell_config.ITEM_RACKS) is the page's and the demo's: each source in front of the robot (+y,
the arm's HOME direction), its destination on the opposite side of the table. For the tests, each job draws its
holders onto a list of 16 spots all round the table: 8 directions (every 45 degrees, front first), each with a near
spot (0.50 m from the arm's base axis) and a far one (0.58 m). Each holder takes its own direction, near or far at
random, yaw 0; a draw with two footprints closer than MIN_GAP_M is drawn again. One of the two free directions takes
the park pose (the other if a slot is hidden from it), the other the moved kind's new place.

Why these radii (docs/T034-items-design.md section 21): a plate's exit leg towards the base (80 mm) must stay outside
the drop-safe rule's 0.25 m (near spots at 0.44 m left three 250 mL positions without an exit); the overhead camera
keeps 30 px of margin to |x| <= 0.62 m at a 250 mL cap's height (far spots at 0.58 m). The arm itself reaches every
grasp yaw from 0.22 to 0.78 m.
"""
import math

import numpy as np

import cell_config as cfg
import labware
import transfer as tr

DIRECTIONS = {"F": 90, "FR": 45, "R": 0, "BR": -45, "B": -90, "BL": -135, "L": 180, "FL": 135}   # degrees, front +y
SPOT_R = {"near": 0.50, "far": 0.58}
MIN_GAP_M = 0.03
HOLDERS = (("c2_src", "rackSBS24", True), ("c2_dst", "rackSBS24", False), ("b100_src", "plateB100", True),
           ("b100_dst", "plateB100", False), ("b250_src", "plateB250", True), ("b250_dst", "plateB250", False))
# Step 14 (D100): the tube cell's six racks (cell_config.RACKS as configured: both sources filled, the destinations and
# the spare racks empty), drawn onto the same 16 spots by the same rules. A tube layout sets cell_config.RACKS itself;
# the item cell is not enabled. The configured tube positions (cell_config.RACKS, the registered tube studies') are
# never changed by this module: "default" for the tubes is that configuration, and every tube tool that does not ask
# for a layout builds it unchanged.
def _configured(module, attr):
    """An attribute as its source file configures it (a fresh copy of the module: the live one may have been changed
    by items.enable or a layout before this module was imported)."""
    import importlib.util
    spec = importlib.util.spec_from_file_location(f"_t034_fresh_{module.__name__}", module.__file__)
    fresh = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(fresh)
    return getattr(fresh, attr)


_TUBE_RACKS = _configured(cfg, "RACKS")
TUBE_RACKS_DEFAULT = {k: (getattr(cfg, "RACK_15" if rt.name == cfg.RACK_15.name else "RACK_50"), tuple(c), f)
                      for k, (rt, c, f) in _TUBE_RACKS.items()}          # the configured tube cell
TUBE_HOLDERS = tuple((n, rt.name, f) for n, (rt, _, f) in TUBE_RACKS_DEFAULT.items())
TUBE_DEFAULT_PARK = tuple(_configured(tr, "PARK_PINCH"))    # the tube cell's park pose (transfer.PARK_PINCH as configured)
RACK_TYPES = {**labware.ITEM_RACK_TYPES, cfg.RACK_15.name: cfg.RACK_15, cfg.RACK_50.name: cfg.RACK_50}


def is_tube_pair(pair):
    """A source/destination pair of the tube cell (cell_config.RACKS as configured)."""
    return pair[0] in TUBE_RACKS_DEFAULT


PARK_R, PARK_Z = 0.36, 0.45
DEFAULT_PARK = (-0.30, -0.20, 0.45)     # the default layout's park pose: over free table (direction L to BL), no slot
                                        # hidden from it (development check)
DEFAULT_FREE = ("L", "R")
MOVED_R = (0.46, 0.60)                  # the moved holder's new centre: in its free direction, this far from the axis,
MOVED_DTH_DEG = 12.0                    # and within this of the direction


def spot(direction, reach):
    a = math.radians(DIRECTIONS[direction])
    return (round(SPOT_R[reach] * math.cos(a), 4), round(SPOT_R[reach] * math.sin(a), 4))


def _gap(a, b):
    (ta, ca), (tb, cb) = a, b
    sa, sb = RACK_TYPES[ta].size_xy, RACK_TYPES[tb].size_xy
    dx = max(abs(ca[0] - cb[0]) - (sa[0] + sb[0]) / 2, 0.0)
    dy = max(abs(ca[1] - cb[1]) - (sa[1] + sb[1]) / 2, 0.0)
    return math.hypot(dx, dy)


def default_layout(cell="item"):
    if cell == "tube":      # step 14: the tube cell as configured (the registered tube studies' layout and park pose)
        return {"name": "default", "cell": "tube",
                "racks": {k: [rt.name, list(c), f] for k, (rt, c, f) in TUBE_RACKS_DEFAULT.items()},
                "park": list(TUBE_DEFAULT_PARK)}
    return {"name": "default", "racks": {k: [t, list(c), f] for k, (t, c, f) in cfg.ITEM_RACKS.items()},
            "free": list(DEFAULT_FREE), "park": list(DEFAULT_PARK)}


def draw(rng, holders=HOLDERS):
    """A drawn layout: {name, racks {holder: [type, [x, y], filled]}, spots {holder: [direction, near/far]}, free}.
    holders: the item cell's (HOLDERS, the default) or the tube cell's (TUBE_HOLDERS, step 14); the draws use the
    stream the same way for both (six holders), so an item layout is drawn exactly as before."""
    dirs = list(DIRECTIONS)
    for tries in range(1, 1001):
        pick = [dirs[k] for k in rng.permutation(len(dirs))[:len(holders)]]
        reach = [("near", "far")[int(k)] for k in rng.integers(0, 2, len(holders))]
        racks = {n: [t, list(spot(d, r)), f] for (n, t, f), d, r in zip(holders, pick, reach)}
        items = list(racks.values())
        if min(_gap((a[0], a[1]), (b[0], b[1])) for i, a in enumerate(items) for b in items[i + 1:]) >= MIN_GAP_M:
            free = [d for d in dirs if d not in pick]
            out = {"name": "drawn", "racks": racks, "spots": {n: [d, r] for (n, _, _), d, r in zip(holders, pick, reach)},
                   "free": free, "draw_tries": tries}
            if holders is TUBE_HOLDERS:
                out["cell"] = "tube"
            return out
    raise RuntimeError("no layout drawn")


def park_candidates(layout):
    if layout.get("park"):
        return [tuple(layout["park"])]
    out = []
    for d in layout["free"]:
        a = math.radians(DIRECTIONS[d])
        out.append((round(PARK_R * math.cos(a), 4), round(PARK_R * math.sin(a), 4), PARK_Z))
    return out


def apply(layout, park=None):
    """Set the cell plan's holder positions (before the cell is built) and the park pose. A tube layout (step 14) sets
    cell_config.RACKS with the tube rack types; an item layout sets cell_config.ITEM_RACKS and the item racks."""
    if layout.get("cell") == "tube":
        import cell as cell_model
        cfg.RACKS = {k: (RACK_TYPES[t], tuple(c), f) for k, (t, c, f) in layout["racks"].items()}
        cell_model.RACKS = cfg.RACKS    # sim/cell.py binds the tube cell's RACKS at import (the item cell reads
                                        # cell_config.ITEM_RACKS when it is built): the drawn racks reach the model
    else:
        cfg.ITEM_RACKS = {k: (t, tuple(c), f) for k, (t, c, f) in layout["racks"].items()}
        cfg.RACKS = labware.item_racks()
    tr.PARK_PINCH = tuple(park or park_candidates(layout)[0])


def moved_direction(layout):
    """The free direction the moved kind puts a holder into: the one the park pose is not over."""
    park = np.asarray(tr.PARK_PINCH[:2], float)
    th = math.degrees(math.atan2(park[1], park[0]))
    return max(layout["free"], key=lambda d: abs((DIRECTIONS[d] - th + 180) % 360 - 180))


def moved_draw(layout, rng):
    a = math.radians(DIRECTIONS[moved_direction(layout)] + float(rng.uniform(-MOVED_DTH_DEG, MOVED_DTH_DEG)))
    r = float(rng.uniform(*MOVED_R))
    return (r * math.cos(a), r * math.sin(a))


LAYOUT_STREAM = 34010                   # the layout draw's own random stream (the job's or case's draws are unchanged)


def for_job(mode, seed_base, *key, cell="item"):
    """The layout of one job or case: "default" (the D89 layout; for the tubes the configured cell) or "random"
    (drawn from its own stream)."""
    if mode == "default":
        return default_layout(cell)
    return draw(np.random.default_rng([seed_base, LAYOUT_STREAM, *key]), TUBE_HOLDERS if cell == "tube" else HOLDERS)


def hidden_slots(cell):
    """Slots the overhead camera cannot judge with the arm at tr.PARK_PINCH (a throwaway job: the cell's own look)."""
    import mujoco
    import t008_study as t8
    from cell import holder_slots, slot_xy
    cond = t8.Conditions(cell, np.random.default_rng(0))
    job = t8.new_job(cell, cond)
    try:
        mujoco.mj_forward(cell.model, job.d)
        job.park(np.array(cfg.HOME, float), "layout")
        job.cam.capture(job.d)
        out = []
        for name, (rt, c, _) in cfg.RACKS.items():
            for i, j in holder_slots(rt):
                m = job.cam.measure_slot(slot_xy(rt, c, i, j), rt.grid_z, rt.pitch / 2 - 0.001,
                                         rt.base_t + rt.tube.length)
                if m["status"] == "unknown":
                    out.append([name, i, j])
        return out
    finally:      # step 12: this throwaway job's conditions (masses, friction, holder jitter) no longer leak into the
        job.close()   # job that follows: before, every drawn-layout job ran at its own friction scale times this one's
        cond.restore()


def build_cell(layout, out, build):
    """Apply the layout, build the cell (build(out)) and, for a drawn layout, take the first park candidate from which
    no slot is hidden (else the one hiding fewest). Returns (cell, record)."""
    cands = park_candidates(layout)
    apply(layout, cands[0])
    cell = build(out)
    rec = {k: layout[k] for k in ("name", "cell", "racks", "spots", "free", "draw_tries") if k in layout}
    best = None
    for p in cands:
        tr.PARK_PINCH = tuple(p)
        hid = hidden_slots(cell) if layout["name"] != "default" else []
        if best is None or len(hid) < len(best[1]):
            best = (p, hid)
        if not hid:
            break
    tr.PARK_PINCH = tuple(best[0])
    rec["park"], rec["park_hidden"] = list(best[0]), best[1]
    return cell, rec


# --- step 12 (D92, D93, D98; T039c review item 5): only layouts the robot can serve ----------------------------------
SERVE_MAX_DRAWS = 50            # a key whose first SERVE_MAX_DRAWS draws are all refused raises (none did in development)


PARK_FROM_PREVIOUS = True      # T052b: a later transfer is also planned from the park the job reaches, when the
                               # after-place look before it would park (False: the park solved from HOME only, as
                               # before; kept for tools/t035_plan_recheck.py)
PARK_LOOK_MARGIN_M = 0.005     # T052b: the after-place look is taken to park when its slot circle, this much wider
                               # than the job's, is hidden (the arm ends a few mm from where the planner puts it)
CHECK_TOL_M = 0.003            # step 13: the drop-safe margin is this much wider in the check (below)


def plan_check(cell, pair, order=None):
    """Can the robot serve this layout for one item type? Planning only (the cell's own planner, its collision model
    and the item settings already installed by t034_check.setup, with every planner substitution and fall-back the job
    uses); no physics, no simulator truth.
    order (step 13, T039g review): the job's own transfers, in its order (the source positions t034_check.run_job
    draws). Planned as the job plans them: from the park pose (job start) the first; each later one from where the
    previous one ended (its retract and the look move after a placement), and also from the park pose (the after-place
    look parks the arm when the slot is hidden); T052b: when the overhead camera would not see the placed slot from
    where the look move ends (look_parks), also from the park solved from that pose, as job.park solves it; every item not yet moved still in the source, every moved one in its
    destination position; the pick at the grasp angle the job takes from that arm pose, the lift, the place (the
    drop-safe carry with all its fall-backs), the retract.
    No order (the faults tool, whose transfers depend on the fault): every source position planned from the park pose
    twice, first (every other item still in the source) and last (every other item already in its destination).
    The job measures each holder's offset at its start (up to about 1 mm) and plans with it; the check plans the
    configured positions with the drop-safe margin from every holder CHECK_TOL_M wider, so a route the check finds is
    also free for the job (T039g: an exit point 0.6 mm outside the margin was 0.8 mm inside it after the offsets).
    Returns [] if every transfer can be planned, else the first failure (a list of one)."""
    import items
    import t007_recovery_check as t7
    from cell import holder_slots
    from t002_cell_check import ctrl_for_gap
    from t003_grasp_check import open_grip_state
    src, dst = pair
    p = cell.planner
    rt = cfg.RACKS[src][0]
    gq_open = cell.open_grip[rt.tube.name]
    closed = cell.__dict__.setdefault("t034_closed_grip", {})
    if rt.tube.name not in closed:
        closed[rt.tube.name] = open_grip_state(cell, ctrl_for_gap(cell, rt.tube.cap_od))
    gq_closed = closed[rt.tube.name]
    world = p.world.copy()
    body_of = lambda s_: cell.tube_body.get(f"tube_{src}_{s_[0]}_{s_[1]}")   # noqa: E731
    items_ = [(tuple(s_), body_of(s_)) for s_ in holder_slots(rt) if body_of(s_) is not None]
    align = {"align": True} if t7.FAST and tr.ALIGN_CARRY else {}
    saved = (dict(tr.RACK_OFFSET), dict(tr.RACK_POSE), dict(items.DROP_SAFE_MARGIN_M))
    tr.RACK_OFFSET.clear()
    tr.RACK_POSE.clear()
    for k in items.DROP_SAFE_MARGIN_M:
        items.DROP_SAFE_MARGIN_M[k] = saved[2][k] + CHECK_TOL_M
    try:
        q_park = p.solve(tr.PARK_PINCH, tr.down(), np.array(cfg.HOME, float), gq_open)[0]
    except Exception as exc:  # noqa: BLE001
        _restore(p, world, saved, items)
        return [{"step": "park", "error": f"{type(exc).__name__}: {str(exc)[:120]}"}]

    def one(slot, body, q, moved, order_name):
        """Plan one transfer from arm pose q with the items of `moved` in their destination positions; returns the
        arm pose at its end (after the look move), or raises."""
        p.world[:] = world
        p.attached = None
        for s_, b in items_:
            if s_ in moved:
                p.set_body_pos(b, tr.slot_pose(dst, s_)[1])
        yaw = tr.grasp_yaw(src)
        if t7.FAST and tr.ALIGN_CARRY:
            yaw = tr.pick_yaw(p, tr.slot_pose(src, slot)[0][:2], q, yaw)
        pick = tr.plan_pick(p, body, src, slot, q, gq_open, (0.0, 0.0), yaw)
        q_grasp = pick["descend"][-1]
        p.attach(body, q_grasp)
        lift = tr.plan_lift(p, src, slot, q_grasp, gq_closed, (0.0, 0.0), yaw)
        place = tr.plan_place(p, dst, slot, lift[-1], gq_closed, **align)
        p.detach(tr.slot_pose(dst, slot)[1])
        kw = {"yaw": place["yaw"], "aim_shift": place["aim_shift"]} if "yaw" in place else {}
        retract = tr.plan_retract(p, body, dst, slot, place["lower"][-1], gq_open, **kw)
        return look_move_end(p, src, rt, retract[-1], gq_open)

    look = {}

    def look_parks(slot, q):
        """Would the after-place look park the arm (t034_recover.after_place_look: the placed slot unclear from
        where the look move leaves the hand)? The cell's own overhead camera, rendered on the planner's world (every
        item where the job's log puts it), the slot circle PARK_LOOK_MARGIN_M wider than the job's."""
        import mujoco
        import vision
        if "cam" not in look:
            name, _, _, _, size = cfg.SUPERVISOR_CAMERA
            look["cam"] = vision.OverheadCamera(p.pm, name, size)
        cam = look["cam"]
        p._place(q, gq_open)
        mujoco.mj_camlight(p.pm, p.pd)
        cam.capture(p.pd)
        drt = cfg.RACKS[dst][0]
        cap, _ = tr.slot_pose(dst, slot)
        m = cam.measure_slot(cap[:2], drt.grid_z, drt.pitch / 2 - 0.001 + PARK_LOOK_MARGIN_M, t7.seated_top(dst))
        return m["status"] == "unknown"

    try:
        if order is not None:
            moved, q, prev = set(), q_park, None
            for slot in [tuple(s_) for s_ in order]:
                body = body_of(slot)
                # the after-place look parks the arm, when it cannot see the slot, from where the previous transfer
                # ended (job.park solves the park nearest to that pose: its base joint may be a full turn from the
                # park solved from HOME, T052b); the park solved from HOME is planned as before
                starts = [("after previous", q)] + ([("park", q_park)] if q is not q_park else [])
                if moved and PARK_FROM_PREVIOUS and look_parks(prev, q):
                    q_pk = p.solve(tr.PARK_PINCH, tr.down(), q, gq_open)[0]
                    if not np.allclose(q_pk, q_park, atol=1e-3):
                        starts.append(("park after the look", q_pk))
                q_next = None
                for label, q0 in starts:
                    try:
                        q_end = one(slot, body, q0, moved, label)
                    except Exception as exc:  # noqa: BLE001   (PlanError or no IK solution: this layout is not served)
                        return [{"slot": [src, list(slot)], "order": f"job order {len(moved) + 1}", "from": label,
                                 "error": f"{type(exc).__name__}: {str(exc)[:160]}"}]
                    q_next = q_end if q_next is None else q_next
                moved.add(slot)
                q, prev = q_next, slot
            return []
        for order_name in ("first", "last"):
            for slot, body in items_:
                moved = {s_ for s_, _ in items_ if s_ != slot} if order_name == "last" else set()
                try:
                    one(slot, body, q_park, moved, order_name)
                except Exception as exc:  # noqa: BLE001
                    return [{"slot": [src, list(slot)], "order": order_name,
                             "error": f"{type(exc).__name__}: {str(exc)[:160]}"}]
        return []
    finally:
        _restore(p, world, saved, items)


def _restore(p, world, saved, items):
    p.attached = None
    p.world[:] = world
    tr.RACK_OFFSET.clear()
    tr.RACK_OFFSET.update(saved[0])
    tr.RACK_POSE.clear()
    tr.RACK_POSE.update(saved[1])
    items.DROP_SAFE_MARGIN_M.clear()
    items.DROP_SAFE_MARGIN_M.update(saved[2])


def look_move_end(p, src, rt, q, gq_open):
    """Where the job's look move after a placement (t034_check.look_move) leaves the empty hand; q if it has none or
    it cannot be planned (the job then stays, as here)."""
    import items
    dist = items.LOOK_MOVE_M.get(rt.tube.name)
    if not dist:
        return q
    site = p._place(q)
    pos, R = site.site_xpos[p.site].copy(), site.site_xmat[p.site].reshape(3, 3)
    if rt.tube.name in items.LOOK_MOVE_RT:
        rad = pos[:2] / np.linalg.norm(pos[:2])
        a, b = items.LOOK_MOVE_RT[rt.tube.name]
        u = rad * a + np.array([-rad[1], rad[0]]) * b
        dist = float(np.linalg.norm(u))
        u = u / dist
    else:
        return q            # (the item cell's look move is radial for every item type: LOOK_MOVE_RT)
    try:
        path = p.cartesian_path(pos, pos + np.append(u * dist, 0.0), tr.down(math.atan2(R[1, 1], R[0, 1])), q,
                                tr.APPROACH_STEP, gq_open)
    except Exception:  # noqa: BLE001
        return q
    return path[-1]


def serviceable_cell(mode, seed_base, key, out, build, pair, order=None):
    """The layout of one job or case (for_job), built (build_cell). A drawn layout is kept only if the robot can serve
    it for the job's item type (pair: its source and destination holders): a park pose from which no position of
    either holder is hidden (so the after-place look, and its fall-back look from the park pose, can see every
    position; a holder the job start cannot measure gets step 11's second look), and every transfer planned
    (plan_check; order, a function of the built cell giving the job's own transfers, step 13). Otherwise the next
    layout is drawn from the same stream; the refused ones are recorded with
    their reason. The default layout is used as it is. Returns (cell, record)."""
    cell_kind = "tube" if is_tube_pair(pair) else "item"
    if mode == "default":
        return build_cell(default_layout(cell_kind), out, build)
    rng = np.random.default_rng([seed_base, LAYOUT_STREAM, *key])
    refused = []
    for _ in range(SERVE_MAX_DRAWS):
        layout = draw(rng, TUBE_HOLDERS if cell_kind == "tube" else HOLDERS)
        cell, rec = build_cell(layout, out, build)
        hidden = [h for h in rec["park_hidden"] if h[0] in pair]
        why = {"hidden": hidden} if hidden else None
        if why is None:
            fails = plan_check(cell, pair, None if order is None else order(cell))
            if fails:
                why = {"plan": fails[0]}
        if why is None:
            rec["refused"] = refused
            return cell, rec
        refused.append({"spots": rec.get("spots"), "park": rec.get("park"), **why})
    raise RuntimeError(f"no serviceable layout in {SERVE_MAX_DRAWS} draws for {pair}: {refused[-1]}")
