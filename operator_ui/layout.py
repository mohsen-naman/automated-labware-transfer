"""Labware Transfer: holder layouts (T035 step L1, D106; docs/T035-design.md §14).

The operator chooses or confirms the holder layout: a saved layout, or holders placed on the table's 16 marked spots.
This module checks a layout with the rules of the random-layout tool (tools/t034_layout.py), in two parts:

  static_check   no cell needed (the server process, at once): every holder of the cell placed once; each footprint
                 on the table and every used slot within the arm's reach; each holder on a marked spot or at its
                 built-in place; footprints at least t034_layout.MIN_GAP_M apart
  cell_check     the cell's own process, on a cell built with the layout (t034_layout.build_cell, the same apply()
                 path as the tool): a park pose from which no slot of the job's two holders is hidden
                 (t034_layout.hidden_slots) and the job's own transfers planned (t034_layout.plan_check)

Saved layouts are JSON files (`labware-layout/1`, §14.2) in the layouts folder. A holder's place is a spot id
("F-near": t034_layout's direction and ring), "built-in" (its place in the cell as configured) or [x, y] in metres (a
place measured on site; refused unless it is a spot or the built-in place). The positions the cell is built with are
always computed here from the spots and the cell's own holder list; a file gives only places.

Nothing here reads simulator truth. Every text a screen shows is in plain words (no codes, no spot ids).
"""
import json
import math
import re
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent

import t034_layout as L  # noqa: E402   (tools/ is on sys.path: runner.py puts it there)
from cell import holder_slots, slot_xy  # noqa: E402

FORMAT = "labware-layout/1"
CELLS = ("items", "tubes")                     # the interface's cell names (runner.configure)
T034_CELL = {"items": "item", "tubes": "tube"}
TABLE_HALF_M = 0.80                            # the table spans +-0.8 m (docs/T035-design.md §3)
REACH_M = (0.22, 0.78)                         # every used slot this far from the arm's base axis (t034_layout: "the arm
                                               # itself reaches every grasp yaw from 0.22 to 0.78 m")
ON_SPOT_TOL_M = 0.002                          # a measured place within this of a spot or the built-in place is on it
BUILTIN_NAME = {"items": "Standard layout", "tubes": "Standard layout"}   # one per cell
# The 16 spots for the screens: numbered 1 to 8 on the near ring and 9 to 16 on the far ring, clockwise as the
# operator at the -y edge sees the table from above, starting at the robot's back (-y, nearest the operator).
SPOT_ORDER = ("B", "BL", "L", "FL", "F", "FR", "R", "BR")


def _defaults():
    """The built-in layouts as t034_layout.default_layout gives them for the cell as configured. The item one is
    built from a fresh copy of sim/cell_config.py (t034_layout._configured): in the item cell's process, apply() has
    changed cell_config.ITEM_RACKS after the first other layout, and default_layout("item") reads the live value."""
    import cell_config as cfg
    item = L.default_layout("item")
    item["racks"] = {k: [t, list(c), f] for k, (t, c, f) in L._configured(cfg, "ITEM_RACKS").items()}
    return {"items": item, "tubes": L.default_layout("tube")}


DEFAULTS = _defaults()


def spot_ids():
    return [f"{d}-{r}" for r in ("near", "far") for d in SPOT_ORDER]


def spot_number(sid):
    return spot_ids().index(sid) + 1


def spot_xy(sid):
    d, r = sid.split("-")
    return L.spot(d, r)


def spots():
    """The 16 marked spots: id, number (screens), xy (m)."""
    return [{"id": s, "number": spot_number(s), "xy": list(spot_xy(s)), "direction_deg": L.DIRECTIONS[s.split("-")[0]],
             "ring": s.split("-")[1]} for s in spot_ids()]


def _rack_names():
    import runner as rn
    return rn.RACK_NAMES


def holders(cell):
    """The cell's holders in the cell's own order: name, type, footprint (m), filled, built-in place, used slots."""
    rows = L.HOLDERS if cell == "items" else L.TUBE_HOLDERS
    builtin = DEFAULTS[cell]["racks"]
    out = {}
    for n, t, filled in rows:
        rt = L.RACK_TYPES[t]
        out[n] = {"type": t, "size_xy": [round(float(v), 5) for v in rt.size_xy], "filled": bool(filled),
                  "builtin_xy": [float(v) for v in builtin[n][1]], "name": _rack_names().get(n, n),
                  "role": "source" if filled else ("spare" if n.endswith("_aux") else "destination")}
    return out


def builtin(cell):
    """The built-in layout of a cell: every holder at its configured place (the D89 layout for the items, the
    registered tube studies' layout for the tubes)."""
    return {"format": FORMAT, "name": BUILTIN_NAME[cell], "cell": cell, "built_in": True,
            "holders": {n: "built-in" for n in holders(cell)}}


def _on_spot(xy):
    for s in spot_ids():
        if math.dist(xy, spot_xy(s)) <= ON_SPOT_TOL_M:
            return s
    return None


class LayoutError(ValueError):
    pass


def resolve(lay):
    """A layout file's places as positions. Returns {cell, name, places {holder: spot id | "built-in" | None},
    xy {holder: [x, y]}}. Raises LayoutError for a file that is not a layout of a known cell."""
    if not isinstance(lay, dict) or lay.get("format", FORMAT) != FORMAT:
        raise LayoutError("not a layout file")
    cell = lay.get("cell")
    if cell not in CELLS:
        raise LayoutError("the layout names no known cell")
    hs = holders(cell)
    given = lay.get("holders") or {}
    if not isinstance(given, dict) or set(given) - set(hs):
        raise LayoutError("the layout names a holder this cell does not have")
    places, xy = {}, {}
    for n, h in hs.items():
        p = given.get(n)
        if p is None:
            places[n], xy[n] = None, None
        elif p == "built-in":
            places[n], xy[n] = "built-in", list(h["builtin_xy"])
        elif isinstance(p, str) and p in spot_ids():
            places[n], xy[n] = p, list(spot_xy(p))
        elif isinstance(p, (list, tuple)) and len(p) == 2 and all(isinstance(v, (int, float)) for v in p):
            v = [float(p[0]), float(p[1])]
            s = _on_spot(v)
            on_builtin = math.dist(v, h["builtin_xy"]) <= ON_SPOT_TOL_M
            places[n] = s or ("built-in" if on_builtin else "measured")
            xy[n] = list(spot_xy(s)) if s else (list(h["builtin_xy"]) if on_builtin else v)
        else:
            raise LayoutError(f"the place of {hs[n]['name']} is not valid")
    name = str(lay.get("name") or "Unnamed layout")[:60]
    return {"cell": cell, "name": name, "places": places, "xy": xy}


def is_builtin(res):
    return all(p == "built-in" for p in res["places"].values())


def _corners(h, xy):
    w, d = h["size_xy"]
    return [(xy[0] + sx * w / 2, xy[1] + sy * d / 2) for sx in (-1, 1) for sy in (-1, 1)]


DEV_MEASURED = False      # development only (server --dev-measured-places): a measured place off the spots is not
                          # refused, so the cell's own rules (hidden slots, paths) can be tried on places off the spots


def static_check(lay, pair=None):
    """The rules that need no cell. Returns (resolved, problems); each problem {rule, holders, text}."""
    res = resolve(lay)
    hs = holders(res["cell"])
    probs = []
    for n, h in hs.items():
        if res["places"][n] is None:
            probs.append({"rule": "missing", "holders": [n], "text": f"{h['name']} has no place. Put it on a spot."})
    for n, h in hs.items():
        xy = res["xy"][n]
        if xy is None:
            continue
        rt = L.RACK_TYPES[h["type"]]
        rs = [math.hypot(*slot_xy(rt, xy, i, j)) for i, j in holder_slots(rt)]
        off_table = any(abs(c) > TABLE_HALF_M for p in _corners(h, xy) for c in p)
        if off_table or max(rs) > REACH_M[1] or min(rs) < REACH_M[0]:
            why = "is off the table" if off_table else ("is too far from the robot" if max(rs) > REACH_M[1]
                                                         else "is too close to the robot's base")
            probs.append({"rule": "reach", "holders": [n],
                          "text": f"Out of reach: {h['name']} {why}. Put it on a marked spot."})
        elif res["places"][n] == "measured" and not DEV_MEASURED:
            probs.append({"rule": "spot", "holders": [n],
                          "text": f"{h['name']} is not on a marked spot. Put it on one of the 16 spots."})
    names = [n for n in hs if res["xy"][n] is not None]
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            if res["places"][a] in spot_ids() and res["places"][a] == res["places"][b]:
                probs.append({"rule": "gap", "holders": [a, b], "gap_mm": None,
                              "text": f"{hs[a]['name']} and {hs[b]['name']} are on the same spot."})
                continue
            g = L._gap((hs[a]["type"], res["xy"][a]), (hs[b]["type"], res["xy"][b]))
            if g < L.MIN_GAP_M:
                txt = ("overlap" if g <= 0 else f"are only {g * 1000:.0f} mm apart")
                probs.append({"rule": "gap", "holders": [a, b], "gap_mm": round(g * 1000, 1),
                              "text": f"Too close: {hs[a]['name']} and {hs[b]['name']} {txt} (at least "
                                      f"{L.MIN_GAP_M * 1000:.0f} mm). Move one to another spot."})
    return res, probs


def free_directions(res):
    """The directions with no holder: no holder centre within half a direction step (22.5 degrees) of it. For a layout
    on the spots these are t034_layout.draw's free directions (the park pose goes over one of them)."""
    used = set()
    for xy in res["xy"].values():
        th = math.degrees(math.atan2(xy[1], xy[0]))
        for d, a in L.DIRECTIONS.items():
            if abs((a - th + 180) % 360 - 180) < 22.5 + 1e-6:
                used.add(d)
    return [d for d in L.DIRECTIONS if d not in used]


def to_t034(res):
    """The layout as tools/t034_layout.py takes it (apply, build_cell). The built-in layout is t034_layout's
    default_layout itself (name "default", its own park pose: used as it is, as the tool does). Any other layout is
    named "operator": its park pose is the first park candidate over a free direction from which no slot is hidden."""
    cell = res["cell"]
    if is_builtin(res):
        return json.loads(json.dumps(DEFAULTS[cell]))
    rows = L.HOLDERS if cell == "items" else L.TUBE_HOLDERS
    out = {"name": "operator", "racks": {n: [t, [round(v, 4) for v in res["xy"][n]], f] for n, t, f in rows},
           "spots": {n: (res["places"][n].split("-") if res["places"][n] in spot_ids() else None) for n, _, _ in rows},
           "free": free_directions(res)}
    if cell == "tubes":
        out["cell"] = "tube"
    if not out["free"]:
        raise LayoutError("no free side of the table for the robot's waiting pose")
    return out


def key(t034):
    """A layout's identity for the cell (the positions and the park pose it is built with)."""
    return json.dumps({"racks": t034["racks"], "park": t034.get("park"), "free": t034.get("free")}, sort_keys=True)


# ---- the cell part (runs in the cell's process) --------------------------------------------------------------------

def setup_problem(exc):
    """A layout the cell could not be built or looked at with (development places off the spots: the overhead camera's
    slot measure fails for a slot outside its picture, supervisor/vision.py measure_slot)."""
    return {"rule": "hidden", "holders": [], "error": f"{type(exc).__name__}: {exc}",
            "text": "The camera cannot see every holder from above: one is outside its view. Put every holder on a "
                    "marked spot."}


def cell_check(cell, rec, pair, order):
    """On a cell built with the layout (t034_layout.build_cell; rec its record): the park pose hides no slot of the
    job's two holders, and every transfer of the job is planned (t034_layout.plan_check, in the job's order).
    Returns problems in plain words (empty: pass) and the raw findings."""
    import runner as rn
    names = _rack_names()
    hidden = rec.get("park_hidden")
    if hidden is None or rec.get("name") == "default":      # the tool does not search the built-in layout's park
        hidden = L.hidden_slots(cell)
    hidden = [h for h in hidden if h[0] in pair]
    probs, raw = [], {"hidden": hidden, "plan": []}
    if hidden:
        by = {}
        for r, i, j in hidden:
            by.setdefault(r, []).append(rn.slot_name((i, j), r))
        for r, sl in by.items():
            probs.append({"rule": "hidden", "holders": [r],
                          "text": f"The camera cannot see {', '.join(sl)} of the {names.get(r, r)} while the robot "
                                  f"waits: the arm would hide {'it' if len(sl) == 1 else 'them'}. Give the holders "
                                  f"other spots."})
        return probs, raw
    fails = L.plan_check(cell, pair, order)
    raw["plan"] = fails
    for f in fails:
        if f.get("step") == "park":
            probs.append({"rule": "path", "holders": [],
                          "text": "No safe path: the robot cannot reach its waiting pose with this layout."})
            continue
        r, s = f["slot"]
        sn = rn.slot_name(tuple(s), r)
        probs.append({"rule": "path", "holders": list(pair),
                      "text": f"No safe path: the robot cannot move {sn} of the {names.get(r, r)} to the "
                              f"{names.get(pair[1], pair[1])} without risk of a collision. Give the holders more "
                              f"room or other spots."})
    return probs, raw


# ---- saved layouts (the layouts folder) ----------------------------------------------------------------------------

def slug(name):
    s = re.sub(r"[^A-Za-z0-9]+", "-", name).strip("-").lower()[:48]
    return s or "layout"


def saved(folder):
    out = []
    for p in sorted(Path(folder).glob("*.json")):
        try:
            lay = json.loads(p.read_text())
            resolve(lay)
        except (ValueError, OSError):
            continue
        out.append({**lay, "id": p.stem})
    return out


def find(folder, cell, name):
    """A layout by its name: the cell's built-in one or a saved one."""
    if name in (None, "", BUILTIN_NAME[cell], "built-in"):
        return builtin(cell)
    for lay in saved(folder):
        if lay.get("name") == name and lay.get("cell") == cell:
            return lay
    raise LayoutError("no saved layout of this name")


def save(folder, lay, when):
    res = resolve(lay)
    if res["name"] in BUILTIN_NAME.values():
        raise LayoutError("a built-in layout cannot be replaced: give it another name")
    out = {"format": FORMAT, "name": res["name"], "cell": res["cell"],
           "holders": {n: (p if p in spot_ids() or p == "built-in" else res["xy"][n])
                       for n, p in res["places"].items() if p is not None},
           "saved": when}
    Path(folder).mkdir(parents=True, exist_ok=True)
    (Path(folder) / f"{slug(res['name'])}.json").write_text(json.dumps(out, indent=1))
    return out


def delete(folder, name):
    for p in Path(folder).glob("*.json"):
        try:
            if json.loads(p.read_text()).get("name") == name:
                p.unlink()
                return True
        except (ValueError, OSError):
            continue
    return False
