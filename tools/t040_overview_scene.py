"""T040 Blender scene for the static overview (tools/t040_overview.py): the tube cell's racks and tubes and the item
cell's holders and items on one table.

Run by tools/t040_overview.py:
  Blender -b --factory-startup --python tools/t040_overview_scene.py -- <scene dir> <poses.npz> <out dir> --view hero ...

tools/t040_item_scene.py is loaded without its last three lines (which replace t014's builders and run t014's
main()); t014's own build_tubes and build_racks are kept and run beside the item builders: the tube racks
("family": "tube") and scene["tubes"] by t014's, the item holders ("family": "item") and scene["items"] by
t040_item_scene's. Everything else is t014's main() unchanged (robot, room, lights, hero camera, EEVEE, AgX).
"""
from pathlib import Path

HERE = Path(__file__).resolve().parent
SRC = HERE / "t040_item_scene.py"
TAIL = 'ns["build_tubes"] = build_items\nns["build_racks"] = build_holders\nns["main"]()'

_src = SRC.read_text().rstrip()
assert _src.endswith(TAIL), "t040_item_scene.py no longer ends with its builder swap and main(): check the reuse"
g = {"__name__": "t040_item_scene", "__file__": str(SRC)}
exec(compile(_src[:-len(TAIL)], str(SRC), "exec"), g)      # noqa: S102  (the project's own file, read only)
ns = g["ns"]
tube_build, rack_build = ns["build_tubes"], ns["build_racks"]


def build_all_items(scene, empties, mats):
    tube_build(scene, empties, mats)
    g["build_items"](scene, empties, mats)


def build_all_holders(scene, poses0, mats, tracks=None, frames=None):
    rack_build({**scene, "racks": [r for r in scene["racks"] if r.get("family") == "tube"]}, poses0, mats,
               tracks, frames)
    g["build_holders"]({**scene, "racks": [r for r in scene["racks"] if r.get("family") == "item"]}, poses0, mats,
                       tracks, frames)


ns["build_tubes"] = build_all_items
ns["build_racks"] = build_all_holders
ns["main"]()
