"""T053 Blender scene (film): one shot of the cell from replayed poses, with a moving camera, light motion blur and a
depth of field. Development renders are checks, never evidence.

Run by tools/t053_film.py (never by hand in a registered run):
  Blender -b --factory-startup --python tools/t053_blender.py -- <scene dir> <poses.npz> <out dir>
        --base t014|t040 --view closeup --size WxH --frames A:B --samples N --fstop F --mblur S

The approved scene code is reused unchanged, as t040_item_scene.py reuses t014's:
  --base t014   tools/t014_blender_scene.py (the tube cell), its source without the final main() call;
  --base t040   tools/t040_item_scene.py (the item cell), its source without the final ns["main"]() call (it loads
                t014 itself and replaces t014's build_tubes and build_racks by its item and holder builders).
Everything drawn is therefore t014's or t040's: robot meshes, items, holders, room, lights, materials, AgX look.
The camera is t014's "closeup" camera, which t014 already keys per frame from the poses file (closeup_pos,
closeup_mat, closeup_fovy, closeup_dist); t053_film.py writes the film's camera path into those arrays.

Three things are added here, by wrapping two of t014's functions in its namespace (no t014/t040 file is changed):
  keyframe     t014 keys every moving body (and the camera) with CONSTANT interpolation, which suits a still frame
               but gives a motion blur that spans a whole frame step. The wrapper keeps each quaternion track on one
               hemisphere (q and -q are the same rotation) and switches the keys to LINEAR, so the blur between two
               keyed frames follows the straight path between the replayed poses. The keys themselves (one per
               output frame, at the replayed poses) are t014's, unchanged: at every whole frame the pose shown is the
               replayed pose exactly.
  build_lights after t014's lights, EEVEE motion blur with a short shutter (--mblur, in frames; 0 turns it off).
  CLOSEUP_FSTOP t014's f-number for the close-up camera's depth of field, set per shot (--fstop).

The film look (--look film, the default; owner, 19 Dec: the media colours clearly visible). Materials and lights only;
no geometry and no fill level changes (D50). Each value replaces a module constant of t014 or t040 before their
builders run, or adjusts a material after they built it:
  liquids      richer culture-medium colours (FILM_MEDIA for the items, FILM_LIQUIDS for the tubes; t014's "clear"
               liquid becomes a coloured medium), a stronger soft self-light (LIQUID_GLOW), as light carried through
               the liquid, and the tube liquids nearly opaque (LIQUID_ALPHA)
  clear parts  the tube shells, the glass and the cryovials a little clearer face-on (FILM_TUBE_ALPHA, FILM_GLASS_ALPHA,
               FILM_PP_ALPHA), so the liquid reads through them
  contrast     less soft fill: t014's world light 0.18 -> 0.10 and its far ceiling panels halved (FILM_WORLD_STRENGTH,
               FILM_PANEL_ENERGY); three small, high edge lights round the robot (EDGE_LIGHTS), a thin rim on its edges
  backlight    two soft area lights low behind the tables (RIM_LIGHTS, decoration, nothing they light is touched),
               so the liquids and the clear edges catch light from behind
"""
import math
import sys
from pathlib import Path

import bpy
import numpy as np

HERE = Path(__file__).resolve().parent


def _opts():
    a = sys.argv[sys.argv.index("--") + 1:]
    out = {}
    for i, v in enumerate(a):
        if v.startswith("--") and i + 1 < len(a):
            out[v[2:]] = a[i + 1]
    return out


OPTS = _opts()
BASE = OPTS.get("base", "t014")
FSTOP = float(OPTS.get("fstop", 8.0))
MBLUR = float(OPTS.get("mblur", 0.15))
MBLUR_STEPS = int(OPTS.get("mblur-steps", 1))

if BASE == "t040":
    path = HERE / "t040_item_scene.py"
    src, tail = path.read_text().rstrip(), 'ns["main"]()'
    assert src.endswith("\n" + tail), "t040_item_scene.py no longer ends with ns[\"main\"](): check the reuse"
    g = {"__name__": "t040_item_scene", "__file__": str(path)}
    exec(compile(src[:-len(tail)], str(path), "exec"), g)       # noqa: S102  (the project's own file, read only)
    ns = g["ns"]
elif BASE == "t014":
    path = HERE / "t014_blender_scene.py"
    src, tail = path.read_text().rstrip(), "main()"
    assert src.endswith("\n" + tail), "t014_blender_scene.py no longer ends with main(): check the reuse"
    ns = {"__name__": "t014_blender_scene", "__file__": str(path)}
    exec(compile(src[:-len(tail)], str(path), "exec"), ns)      # noqa: S102
else:
    sys.exit(f"--base {BASE}: t014 or t040")

LOOK = OPTS.get("look", "film")
FILM_LIQUIDS = [("pink", (0.92, 0.10, 0.36), 0.0), ("green", (0.36, 0.80, 0.26), 0.0),
                ("orange", (0.98, 0.42, 0.08), 0.0), ("amber", (0.86, 0.40, 0.04), 0.0)]
FILM_MEDIA = [("pink", (0.80, 0.04, 0.24)), ("green", (0.22, 0.66, 0.12)), ("orange", (0.92, 0.36, 0.04)),
              ("amber", (0.78, 0.30, 0.02))]
MEDIA_FACE, MEDIA_EDGE, MEDIA_COAT = 0.38, 0.20, 0.15   # the item media: face-on and grazing shades of the colour (t040: 0.75c+0.25, 0.8c)
FILM_TUBE_ALPHA, FILM_GLASS_ALPHA, FILM_PP_ALPHA = (0.06, 0.66), (0.02, 0.50), (0.05, 0.58)
LIQUID_GLOW, MEDIA_GLOW, LIQUID_ALPHA = 0.45, 0.10, 0.97
RIM_LIGHTS = (((-1.25, 1.25, 0.75), 260.0), ((1.35, 1.15, 0.75), 200.0))    # (position, watts), aimed at the cell
# 22 Dec revision (owner: more contrast, a slight rim light on the robot's edges, a product-film look):
# less soft fill (world light and the three far ceiling panels), and three small, high edge lights round the robot.
FILM_WORLD_STRENGTH = 0.05                          # t014: 0.18
FILM_PANEL_ENERGY = (85, 85, 80, 18, 12, 12)         # t014: (120, 120, 120, 60, 45, 45): the key panels a little down
                                                    # (the white table top no longer clips), the far fills down by 70 %
EDGE_LIGHTS = (((-1.40, -1.20, 1.10), 160.0), ((-1.30, 1.30, 1.05), 150.0), ((1.7, -1.5, 1.00), 110.0))   # spots
EDGE_CONE_DEG = 16.0                                # narrow: on the robot's upper arm, not on the bench
EDGE_AIM = (0.0, 0.0, 0.40)                         # the robot's upper arm
if LOOK == "film":
    ns["WORLD_STRENGTH"], ns["PANEL_ENERGY"] = FILM_WORLD_STRENGTH, FILM_PANEL_ENERGY
    if BASE == "t040":
        g["MEDIA"], g["GLASS_ALPHA"], g["PP_ALPHA"] = FILM_MEDIA, FILM_GLASS_ALPHA, FILM_PP_ALPHA
    ns["LIQUIDS"], ns["TUBE_ALPHA"] = FILM_LIQUIDS, FILM_TUBE_ALPHA

LINEAR = 1     # Blender's keyframe interpolation enum: CONSTANT 0, LINEAR 1, BEZIER 2 (checked below on every curve)
_keyframe = ns["keyframe"]
KEYED = []


def keyframe(obj, frames, pos, quat):
    q = np.array(quat, dtype=np.float64)
    for i in range(1, len(q)):              # one hemisphere: q and -q are the same rotation
        if float(np.dot(q[i], q[i - 1])) < 0.0:
            q[i] = -q[i]
    _keyframe(obj, frames, pos, q.astype(np.float32))
    act = obj.animation_data.action
    n = len(frames)
    for layer in act.layers:
        for strip in layer.strips:
            for bag in strip.channelbags:
                for fc in bag.fcurves:
                    fc.keyframe_points.foreach_set("interpolation", np.full(n, LINEAR, dtype=np.int32))
                    fc.update()
                    assert fc.keyframe_points[0].interpolation == "LINEAR", fc.keyframe_points[0].interpolation
    KEYED.append(obj.name)


_build_lights = ns["build_lights"]


def build_lights(jitter=False):
    _build_lights(jitter)
    sc = bpy.context.scene
    sc.render.use_motion_blur = MBLUR > 0
    if MBLUR > 0:
        sc.render.motion_blur_shutter = MBLUR
        sc.render.motion_blur_position = "CENTER"
        sc.eevee.motion_blur_steps = MBLUR_STEPS
    if LOOK == "film":
        for m in bpy.data.materials:
            if not m.use_nodes or "Principled BSDF" not in m.node_tree.nodes:
                continue
            b = m.node_tree.nodes["Principled BSDF"]
            if m.name.startswith("liquid_") or (m.name.startswith("medium_") and not m.name.endswith("_top")):
                b.inputs["Emission Strength"].default_value = LIQUID_GLOW if m.name.startswith("liquid_") else MEDIA_GLOW
                for nd in m.node_tree.nodes:          # t040's facing mix: deeper, less washed towards white
                    if nd.bl_idname == "ShaderNodeMix" and m.name.startswith("medium_"):
                        c = dict(FILM_MEDIA)[m.name[len("medium_"):]]
                        nd.inputs[6].default_value = (*(MEDIA_FACE * v for v in c), 1.0)
                        nd.inputs[7].default_value = (*(MEDIA_EDGE * v for v in c), 1.0)
                        b.inputs["Coat Weight"].default_value = MEDIA_COAT   # less white sheen over the colour
                if m.name.startswith("liquid_") and not b.inputs["Alpha"].is_linked:
                    b.inputs["Alpha"].default_value = LIQUID_ALPHA
        # 22 Dec (owner: items never blurred): a BLENDED surface writes no depth, so EEVEE's depth of field blurs
        # it like whatever stands behind it; the media looked soft though the camera was focused on them. The
        # media (liquid_*, medium_*) are made DITHERED, which writes depth and takes the focus of its own distance.
        # The clear shells, glass and racks stay BLENDED: dithered, they showed a coarse grain (development check).
        for m in bpy.data.materials:
            if m.name.startswith(("liquid_", "medium_")) and getattr(m, "surface_render_method", None) == "BLENDED":
                m.surface_render_method = "DITHERED"
        from mathutils import Vector
        for k, (pos, watts) in enumerate(RIM_LIGHTS):
            ld = bpy.data.lights.new(f"film_rim{k}", "AREA")
            ld.shape, ld.size, ld.size_y = "RECTANGLE", 1.6, 0.8
            ld.energy, ld.color = watts, (1.0, 0.96, 0.90)
            o = bpy.data.objects.new(f"film_rim{k}", ld)
            bpy.context.scene.collection.objects.link(o)
            o.location = pos
            o.rotation_mode = "QUATERNION"
            o.rotation_quaternion = (Vector((0.0, 0.0, 0.15)) - Vector(pos)).to_track_quat("-Z", "Y")
        for k, (pos, watts) in enumerate(EDGE_LIGHTS):      # small and high: a thin bright edge on the robot
            ld = bpy.data.lights.new(f"film_edge{k}", "SPOT")
            ld.spot_size, ld.spot_blend, ld.shadow_soft_size = math.radians(EDGE_CONE_DEG), 0.6, 0.08
            ld.energy, ld.color = watts, (0.92, 0.96, 1.0)
            o = bpy.data.objects.new(f"film_edge{k}", ld)
            bpy.context.scene.collection.objects.link(o)
            o.location = pos
            o.rotation_mode = "QUATERNION"
            o.rotation_quaternion = (Vector(EDGE_AIM) - Vector(pos)).to_track_quat("-Z", "Y")
    print(f"T053: look {LOOK}; motion blur {'shutter %.2f frame, %d step(s)' % (MBLUR, MBLUR_STEPS) if MBLUR > 0 else 'off'}; "
          f"close-up f/{FSTOP}", flush=True)


ns["keyframe"] = keyframe
ns["build_lights"] = build_lights
ns["CLOSEUP_FSTOP"] = FSTOP
ns["main"]()
print(f"T053: {len(KEYED)} keyed objects with linear keys", flush=True)
