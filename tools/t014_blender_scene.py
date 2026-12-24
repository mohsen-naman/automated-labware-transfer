"""T014 Blender scene (D49, D50): builds the lab cell from an exported MuJoCo scene, keyframes the replayed body poses
and renders one camera view to numbered frames.

Run by tools/t014_render_compare.py (never by hand in a registered run):
  Blender -b --factory-startup --python tools/t014_blender_scene.py -- <scene dir> <poses.npz> <out dir>
        --view overview|closeup|hero --size WxH [--frames A:B] [--engine EEVEE|CYCLES] [--samples N]

<scene dir> holds scene.json and meshes.npz (written by t014_render_compare.export_scene): every visual geom of the
robot (the Menagerie UR5e and Robotiq 2F-85 meshes as MuJoCo compiled them, unchanged), the racks', tubes' and
table's dimensions, and the cameras. <poses.npz> holds, per output frame, every exported body's world pose (MuJoCo
forward kinematics of the replayed state), the finger joints, and the close-up camera's pose.

Exact geometry (D50): everything the robot or a tube touches is drawn where the simulation has it: the robot's
meshes, the tube bodies and caps, the racks' base plate, top plate (at the simulated grid height and thickness, with
a hole at every simulated slot centre) and posts, and the table top at z = 0. Only materials and decoration change:
the tube tip is drawn as a cone ending at the simulated tip radius, the racks' square grid holes as round holes of
the same width, and the decoration (room, shelving, cabinets, tray borders) stays outside the robot's
reach. Nothing is downloaded: every material is a Blender node setup made here.

T020 (D51): 1920 x 1080 and a more realistic EEVEE look, with no change to what is shown. Full-resolution ray-traced
reflections; six area lights shaped like ceiling panels (each with an emissive panel above it, seen in reflections),
with EEVEE's traced soft shadows (not jittered: jitter left a sand-like speckle at the close-ups' samples); AgX at
EXPOSURE, the white bench below clipping; a light depth of field in the close-ups only, focused on the close-up's aim
point. Materials, all procedural: frosted polypropylene tubes with faint graduations and a white writing patch drawn
by the shader in the tube's own frame; a smooth matt liquid fill with a 1 mm meniscus; knurled caps (bump); brushed
aluminium links; clear acrylic with a dark tint and 0.5 mm rounded edges inside each part's simulated outline; a
matt epoxy bench and a vinyl floor. Lab detail (side bench with a sink and a centrifuge, wall cabinets, sockets, a
door with a window, tip boxes and reagent bottles) is asserted to lie beyond the robot's reach (out_of_reach).
Development options (--jitter, --liquid, --tube-shadows, --bevel, --hide, --eevee, --light, --rt-scale, --rt-rough,
--dof) exist for tuning only; the render tool uses the defaults. The tube shells and liquids cast no shadow (T020).
"""
import json
import math
import sys
import time
from pathlib import Path

import bmesh
import bpy
import numpy as np
from mathutils import Matrix, Quaternion, Vector

# --- the look (D50) -------------------------------------------------------------------------------------------
ROBOT_MATERIALS = {          # Menagerie material name -> (base colour, metallic, roughness): UR silver and light blue
    "linkgray": ((0.80, 0.81, 0.83), 0.85, 0.30), "urblue": ((0.52, 0.68, 0.82), 0.0, 0.36),
    "jointgray": ((0.62, 0.63, 0.65), 0.6, 0.35), "black": ((0.025, 0.025, 0.028), 0.0, 0.45),
    "gripper/metal": ((0.60, 0.60, 0.62), 0.8, 0.35), "gripper/silicone": ((0.05, 0.05, 0.05), 0.0, 0.7),
    "gripper/gray": ((0.30, 0.30, 0.32), 0.3, 0.45), "gripper/black": ((0.04, 0.04, 0.045), 0.0, 0.5)}
BRUSHED = {"linkgray", "jointgray"}      # T020: brushed aluminium links and joints
CAP_COLOURS = {"15ml": (1.0, 0.22, 0.02), "50ml": (0.04, 0.22, 0.85)}   # orange 15 mL, blue 50 mL
LIQUIDS = [("pink", (0.95, 0.25, 0.55), 0.0), ("pale green", (0.62, 0.88, 0.55), 0.0),
           ("clear", (0.90, 0.95, 1.00), 1.0), ("amber", (0.85, 0.45, 0.08), 0.0)]   # (name, colour, transmission)
WALL = (0.60, 0.67, 0.76)
FLOOR = (0.42, 0.46, 0.52)
WHITE = (0.86, 0.87, 0.88)
WORLD_COLOUR, WORLD_STRENGTH = (0.75, 0.80, 0.88), 0.18
# Ceiling light panels (T020): 1.2 m x 0.6 m area lights, each with an emissive panel of the same size just above it,
# so reflections in the robot and the acrylic show the panels. (x, y) at z = PANEL_Z.
PANELS = ((0.3, -0.65), (0.3, 0.65), (-0.95, 0.0), (1.45, -1.0), (-1.2, 1.9), (-1.9, -1.2))
PANEL_Z, PANEL_SIZE, PANEL_ENERGY = 2.1, (1.2, 0.6), (120, 120, 120, 60, 45, 45)
# Lab detail (T020), all decoration: beyond the robot's reach from its base (asserted) and off the bench.
BEVEL = True
EXPOSURE = -0.4          # T020: AgX; the white bench top stays below clipping (measured on development stills)
CLOSEUP_FSTOP = 8.0       # T020: about 0.48 to 0.65 m sharp at the close-up's 0.55 m
REACH_M, SHOULDER_Z = 0.85, 0.163     # UR5e reach, from the shoulder joint (0.163 m above the base)
# Clear plastic (tube shells, acrylic racks): alpha-blended gloss rather than screen-space refraction, which in EEVEE
# fogged the racks' interiors and hid the slots (development stills, T014). The liquids show through unchanged.
# Alpha rises from face-on to grazing (Layer Weight "Facing"), so edges and outlines read as glass.
ACRYLIC_TINT = (0.05, 0.06, 0.07)    # T020: a dark tint, so the acrylic dims what lies behind it (as clear acrylic does)
                                    # instead of whitening it: the tray border no longer shows in dashes through the holes
TUBE_ALPHA, ACRYLIC_ALPHA = (0.16, 0.80), (0.10, 0.85)     # T020: frosted tubes a little less clear
TUBE_NO_SHADOW = ("_shell", "_liquid")     # T020: see main(), --tube-shadows
DECO_NO_SHADOW = {"upright", "shelf", "bottle", "item", "tipbox", "tiplid", "reagent", "reagent_cap"}
FLOOR_NO_SHADOW = {"bench_top", "cabinet", "plinth", "door_seam"}   # they would only shadow the floor


def parse(argv):
    a = argv[argv.index("--") + 1:]
    pos, opts = [], {}
    i = 0
    while i < len(a):
        if a[i].startswith("--"):
            opts[a[i][2:]] = a[i + 1]
            i += 2
        else:
            pos.append(a[i])
            i += 1
    return pos, opts


# --- materials ------------------------------------------------------------------------------------------------
def principled(name, colour, metallic=0.0, rough=0.5, transmission=0.0, ior=1.45, alpha=1.0, coat=0.0,
               thin=False, emission=None):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    b = m.node_tree.nodes["Principled BSDF"]
    b.inputs["Base Color"].default_value = (*colour, 1.0)
    b.inputs["Metallic"].default_value = metallic
    b.inputs["Roughness"].default_value = rough
    b.inputs["IOR"].default_value = ior
    b.inputs["Transmission Weight"].default_value = transmission
    b.inputs["Alpha"].default_value = alpha
    b.inputs["Coat Weight"].default_value = coat
    if emission is not None:
        b.inputs["Emission Color"].default_value = (*emission[0], 1.0)
        b.inputs["Emission Strength"].default_value = emission[1]
    if transmission > 0:
        m.surface_render_method = "DITHERED"
        m.use_raytrace_refraction = True
        if thin:
            m.thickness_mode = "SLAB"
    elif alpha < 1:
        m.surface_render_method = "BLENDED"
        m.use_transparency_overlap = True
    return m


def edge_alpha(m, a0, a1):
    """Alpha a0 face-on rising to a1 at grazing angles (Layer Weight, Facing): a clear part's outline stays visible."""
    nt = m.node_tree
    lw = nt.nodes.new("ShaderNodeLayerWeight")
    lw.inputs["Blend"].default_value = 0.4
    mr = nt.nodes.new("ShaderNodeMapRange")
    mr.inputs["To Min"].default_value, mr.inputs["To Max"].default_value = a0, a1
    pw = nt.nodes.new("ShaderNodeMath")
    pw.operation, pw.inputs[1].default_value = "POWER", 2.0
    nt.links.new(lw.outputs["Facing"], pw.inputs[0])
    nt.links.new(pw.outputs["Value"], mr.inputs["Value"])
    nt.links.new(mr.outputs["Result"], nt.nodes["Principled BSDF"].inputs["Alpha"])
    return m


def noise_ramp(m, scale, c0, c1, target="Base Color", detail=2.0, coords=None, lo=0.35, hi=0.65):
    """A procedural noise mapped between two colours (or values) into one Principled input (no texture files)."""
    nt = m.node_tree
    noise = nt.nodes.new("ShaderNodeTexNoise")
    noise.inputs["Scale"].default_value = scale
    noise.inputs["Detail"].default_value = detail
    if coords is not None:
        nt.links.new(coords, noise.inputs["Vector"])
    ramp = nt.nodes.new("ShaderNodeValToRGB")
    e0, e1 = ramp.color_ramp.elements
    e0.position, e1.position = lo, hi
    e0.color = (*c0, 1) if len(c0) == 3 else (c0[0],) * 3 + (1,)
    e1.color = (*c1, 1) if len(c1) == 3 else (c1[0],) * 3 + (1,)
    nt.links.new(noise.outputs["Fac"], ramp.inputs["Fac"])
    nt.links.new(ramp.outputs["Color"], nt.nodes["Principled BSDF"].inputs[target])
    return m


def bump(m, height, strength, distance):
    """Feed a height socket into the Principled normal through a Bump node."""
    nt = m.node_tree
    b = nt.nodes.new("ShaderNodeBump")
    b.inputs["Strength"].default_value = strength
    b.inputs["Distance"].default_value = distance
    nt.links.new(height, b.inputs["Height"])
    nt.links.new(b.outputs["Normal"], nt.nodes["Principled BSDF"].inputs["Normal"])


class Nodes:
    """Small helper for procedural masks: object coordinates and math on sockets or numbers."""

    def __init__(self, m):
        self.nt = m.node_tree
        tc = self.nt.nodes.new("ShaderNodeTexCoord")
        self.obj = tc.outputs["Object"]
        sep = self.nt.nodes.new("ShaderNodeSeparateXYZ")
        self.nt.links.new(self.obj, sep.inputs["Vector"])
        self.x, self.y, self.z = sep.outputs["X"], sep.outputs["Y"], sep.outputs["Z"]

    def m(self, op, a, b=None):
        n = self.nt.nodes.new("ShaderNodeMath")
        n.operation = op
        for i, v in enumerate((a, b)):
            if v is None:
                continue
            if isinstance(v, (int, float)):
                n.inputs[i].default_value = float(v)
            else:
                self.nt.links.new(v, n.inputs[i])
        return n.outputs["Value"]

    def inside(self, v, lo, hi):          # 1 where lo <= v < hi
        return self.m("MULTIPLY", self.m("GREATER_THAN", v, lo), self.m("LESS_THAN", v, hi))

    def mix(self, fac, a, b):             # colour mix: a where fac = 0, b where fac = 1
        n = self.nt.nodes.new("ShaderNodeMix")
        n.data_type = "RGBA"
        self.nt.links.new(fac, n.inputs["Factor"])
        for sock, v in ((n.inputs[6], a), (n.inputs[7], b)):
            if isinstance(v, tuple):
                sock.default_value = (*v, 1.0)
            else:
                self.nt.links.new(v, sock)
        return n.outputs[2]


def bench_material():
    """Matt white epoxy (T020): a faint procedural mottle and a low sheen (no texture files)."""
    m = principled("bench", WHITE, rough=0.55, coat=0.12)
    m.node_tree.nodes["Principled BSDF"].inputs["Coat Roughness"].default_value = 0.35
    noise_ramp(m, 60.0, (0.85, 0.86, 0.87), (0.89, 0.90, 0.91), detail=4.0)
    noise_ramp(m, 400.0, (0.50,), (0.62,), target="Roughness")
    return m


def floor_material():
    """Sheet vinyl (T020): a light grey with fine darker and lighter flecks and a soft sheen."""
    m = principled("floor", FLOOR, rough=0.45, coat=0.15)
    m.node_tree.nodes["Principled BSDF"].inputs["Coat Roughness"].default_value = 0.3
    tc = m.node_tree.nodes.new("ShaderNodeTexCoord")
    noise_ramp(m, 160.0, (0.19, 0.21, 0.25), (0.29, 0.32, 0.36), detail=2.0, coords=tc.outputs["Object"],
               lo=0.40, hi=0.60)                         # flecks of about 6 mm (object coordinates, metres)
    return m


def tube_shell_material(t):
    """Frosted, slightly translucent polypropylene (T020), with faint printed graduations and a white writing patch,
    both drawn by the shader in the tube's own frame (object coordinates: z up from the tip, x and y across)."""
    m = edge_alpha(principled(f"tube_shell_{t['size']}", (0.86, 0.88, 0.90), rough=0.30, ior=1.49, alpha=0.5,
                              coat=0.35), *TUBE_ALPHA)
    nt = m.node_tree
    bsdf = nt.nodes["Principled BSDF"]
    nt.nodes["Principled BSDF"].inputs["Coat Roughness"].default_value = 0.08
    alpha_in = bsdf.inputs["Alpha"].links[0].from_socket
    N = Nodes(m)
    ang = N.m("ARCTAN2", N.y, N.x)                      # around the tube; the cameras look from about -45 degrees
    zr = N.m("SUBTRACT", N.z, t["tip_h"])
    r_in = t["od"] / 2 - 0.001
    vol = 0.5e-6 if t["size"] == "15ml" else 2.5e-6     # a line every 0.5 mL (15 mL) or 2.5 mL (50 mL)
    pitch = vol / (math.pi * r_in ** 2)
    lw = 0.00035
    minor = N.m("LESS_THAN", N.m("FLOORED_MODULO", zr, pitch), lw)
    major = N.m("LESS_THAN", N.m("FLOORED_MODULO", zr, 2 * pitch), lw)
    g_c = -0.785 + 0.65                                  # graduations to one side of the patch
    da = N.m("ABSOLUTE", N.m("SUBTRACT", ang, g_c))
    ticks = N.m("MAXIMUM", N.m("MULTIPLY", minor, N.m("LESS_THAN", da, 0.20)),
                N.m("MULTIPLY", major, N.m("LESS_THAN", da, 0.38)))
    ticks = N.m("MULTIPLY", ticks, N.inside(zr, 0.004, 0.80 * t["body_h"]))
    p_c = -0.785 - 0.45                                  # the writing patch
    patch = N.m("MULTIPLY", N.inside(ang, p_c - 0.42, p_c + 0.42),
                N.inside(zr, 0.30 * t["body_h"], 0.72 * t["body_h"]))
    col = N.mix(N.m("MULTIPLY", ticks, 0.75), tuple(bsdf.inputs["Base Color"].default_value)[:3], (0.10, 0.11, 0.13))
    col = N.mix(patch, col, (0.93, 0.93, 0.92))
    nt.links.new(col, bsdf.inputs["Base Color"])
    a = N.m("MAXIMUM", alpha_in, N.m("MAXIMUM", N.m("MULTIPLY", ticks, 0.7), N.m("MULTIPLY", patch, 0.93)))
    nt.links.new(a, bsdf.inputs["Alpha"])
    nt.links.new(N.m("ADD", 0.30, N.m("MULTIPLY", patch, 0.25)), bsdf.inputs["Roughness"])
    return m


LIQUID_STYLE = "smooth"


def liquid_material(name, colour, trans):
    """The liquid fill. "smooth" (T020): a matt, softly self-lit coloured fill with no sharp reflections (its
    roughness is above the ray tracer's limit, so no traced reflection noise), alpha-blended so it reads as a
    translucent liquid through the frosted shell. "gloss": the first T020 version (glossy, coated), which speckled
    like glitter in the 1080p close-ups."""
    alpha = 0.30 if trans > 0 else 0.86
    if LIQUID_STYLE == "gloss":
        return principled(f"liquid_{name}", colour, rough=0.08, ior=1.33, alpha=alpha, coat=0.4)
    m = principled(f"liquid_{name}", colour, rough=0.7, ior=1.33, alpha=0.30 if trans > 0 else 0.90,
                   emission=(colour, 0.25))
    b = m.node_tree.nodes["Principled BSDF"]
    b.inputs["Specular IOR Level"].default_value = 0.15
    return m


def cap_material(size, cap_od):
    """A screw cap's colour with fine vertical knurling as a bump (T020): about one ridge per millimetre."""
    m = principled(f"cap_{size}", CAP_COLOURS[size], rough=0.38, coat=0.15)
    N = Nodes(m)
    n_ridges = round(math.pi * cap_od / 0.0011)
    ridge = N.m("SINE", N.m("MULTIPLY", N.m("ARCTAN2", N.y, N.x), n_ridges))
    bump(m, ridge, 0.35, 0.0003)
    return m


def brushed_metal(name, colour, metallic, rough):
    """Brushed aluminium (T020): roughness streaks from a noise stretched along the mesh's local z, and a faint bump
    from the same streaks (EEVEE has no anisotropic reflection)."""
    m = principled(name, colour, metallic=metallic, rough=rough)
    nt = m.node_tree
    N = Nodes(m)
    sc = nt.nodes.new("ShaderNodeVectorMath")
    sc.operation = "MULTIPLY"
    sc.inputs[1].default_value = (900.0, 900.0, 12.0)
    nt.links.new(N.obj, sc.inputs[0])
    noise = nt.nodes.new("ShaderNodeTexNoise")
    noise.inputs["Scale"].default_value = 1.0
    noise.inputs["Detail"].default_value = 3.0
    nt.links.new(sc.outputs["Vector"], noise.inputs["Vector"])
    nt.links.new(N.m("ADD", rough - 0.07, N.m("MULTIPLY", noise.outputs["Fac"], 0.14)),
                 nt.nodes["Principled BSDF"].inputs["Roughness"])
    bump(m, noise.outputs["Fac"], 0.04, 0.0002)
    return m


# --- geometry helpers -----------------------------------------------------------------------------------------
def link(obj, coll=None):
    (coll or bpy.context.scene.collection).objects.link(obj)
    return obj


def mesh_object(name, verts, faces, material=None, smooth=False):
    me = bpy.data.meshes.new(name)
    me.from_pydata([tuple(v) for v in verts], [], [tuple(f) for f in faces])
    me.update()
    if smooth:
        me.shade_smooth()
    obj = bpy.data.objects.new(name, me)
    if material is not None:
        obj.data.materials.append(material)
    return link(obj)


def box(name, half, centre, material, rot=None):
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=1.0)
    for v in bm.verts:
        v.co = Vector((v.co.x * 2 * half[0], v.co.y * 2 * half[1], v.co.z * 2 * half[2]))
    me = bpy.data.meshes.new(name)
    bm.to_mesh(me)
    bm.free()
    obj = link(bpy.data.objects.new(name, me))
    obj.location = centre
    if rot is not None:
        obj.rotation_euler = rot
    obj.data.materials.append(material)
    return obj


def lathe(name, profile, material, segments=48, cap_top=True, cap_bottom=True):
    """A solid of revolution about z from a (r, z) profile, bottom to top."""
    verts, faces = [], []
    n = len(profile)
    for k in range(segments):
        a = 2 * math.pi * k / segments
        for r, z in profile:
            verts.append((r * math.cos(a), r * math.sin(a), z))
    for k in range(segments):
        k2 = (k + 1) % segments
        for i in range(n - 1):
            faces.append((k * n + i, k2 * n + i, k2 * n + i + 1, k * n + i + 1))
    if cap_bottom and profile[0][0] > 0:
        faces.append(tuple(k * n for k in reversed(range(segments))))
    if cap_top and profile[-1][0] > 0:
        faces.append(tuple(k * n + n - 1 for k in range(segments)))
    return mesh_object(name, verts, faces, material, smooth=True)


def primitive(name, gtype, size, material):
    """A MuJoCo primitive geom (box 6, cylinder 5, sphere 2, capsule 3) in its own frame."""
    if gtype == 6:
        return box(name, size, (0, 0, 0), material)
    if gtype == 5:
        return lathe(name, [(size[0], -size[1]), (size[0], size[1])], material, 32)
    if gtype == 2:
        prof = [(size[0] * math.sin(math.pi * i / 12), -size[0] * math.cos(math.pi * i / 12)) for i in range(13)]
        return lathe(name, prof, material, 32)
    if gtype == 3:
        r, h = size[0], size[1]
        prof = [(r * math.sin(math.pi / 2 * i / 6), -h - r * math.cos(math.pi / 2 * i / 6)) for i in range(7)]
        prof += [(r * math.cos(math.pi / 2 * i / 6), h + r * math.sin(math.pi / 2 * i / 6)) for i in range(7)]
        return lathe(name, prof, material, 32)
    return None


def place_local(obj, parent, pos, quat):
    obj.parent = parent
    obj.rotation_mode = "QUATERNION"
    obj.location = pos
    obj.rotation_quaternion = Quaternion(quat)


# --- the cell -------------------------------------------------------------------------------------------------
def build_robot(scene, meshes, mats, empties):
    cache, robot_objs = {}, []
    for g in scene["geoms"]:
        if g["role"] != "robot":
            continue
        mat = mats.get(g["material"]) or mats.setdefault(
            f"rgba{g['rgba']}", principled(f"rgba{g['rgba']}", tuple(g["rgba"][:3]), rough=0.45))
        if g["type"] == 7:
            key = g["mesh"]
            if key not in cache:
                v, f = meshes[f"v{key}"], meshes[f"f{key}"]
                me = bpy.data.meshes.new(f"mesh{key}")
                me.vertices.add(len(v))
                me.vertices.foreach_set("co", v.astype(np.float32).ravel())
                me.loops.add(f.size)
                me.loops.foreach_set("vertex_index", f.astype(np.int32).ravel())
                me.polygons.add(len(f))
                me.polygons.foreach_set("loop_start", np.arange(0, f.size, 3, dtype=np.int32))
                me.update()
                me.validate()
                cache[key] = me
            obj = link(bpy.data.objects.new(f"g{g['id']}", cache[key]))
            if not obj.data.materials:
                obj.data.materials.append(mat)
            else:
                obj.material_slots[0].link = "OBJECT"
                obj.material_slots[0].material = mat
        else:
            obj = primitive(f"g{g['id']}", g["type"], g["size"], mat)
            if obj is None:
                continue
        place_local(obj, empties[g["body"]], g["pos"], g["quat"])
        robot_objs.append(obj)
    # smooth shading with sharp edges above 35 degrees (MuJoCo's compiled vertices carry no split normals)
    for me in cache.values():
        me.shade_smooth()
    bpy.ops.object.select_all(action="DESELECT")
    meshes_done = set()
    for obj in robot_objs:
        if obj.type == "MESH" and obj.data.name not in meshes_done:
            obj.select_set(True)
            bpy.context.view_layer.objects.active = obj
            meshes_done.add(obj.data.name)
    if meshes_done:
        bpy.ops.object.shade_smooth_by_angle(angle=math.radians(35), keep_sharp_edges=True)
    return robot_objs


def build_tubes(scene, empties, mats):
    for k, t in enumerate(scene["tubes"]):
        shell = mats.get(f"tube_shell_{t['size']}") or mats.setdefault(f"tube_shell_{t['size']}",
                                                                         tube_shell_material(t))
        e = empties[t["body"]]
        od, tip_h, tip_r = t["od"], t["tip_h"], t["tip_r"]
        top = tip_h + t["body_h"]
        prof = [(tip_r, 0.0), (od / 2 * 0.85, tip_h * 0.85), (od / 2, tip_h), (od / 2, top)]
        o = lathe(f"{t['name']}_shell", prof, shell, 40, cap_top=False)
        place_local(o, e, (0, 0, 0), (1, 0, 0, 0))
        cap_mat = mats.get(f"cap_{t['size']}") or mats.setdefault(f"cap_{t['size']}",
                                                                   cap_material(t["size"], t["cap_od"]))
        cr, ch = t["cap_od"] / 2, t["cap_h"]
        cprof = [(cr - 0.0008, top), (cr, top + 0.0008)]
        for i in range(10):                                  # the grip ridges of a screw cap
            z0 = top + 0.0015 + (ch - 0.004) * i / 10
            cprof += [(cr, z0), (cr - 0.0004, z0 + (ch - 0.004) / 20)]
        cprof += [(cr, top + ch - 0.0012), (cr - 0.0012, top + ch)]
        o = lathe(f"{t['name']}_cap", cprof, cap_mat, 48)
        place_local(o, e, (0, 0, 0), (1, 0, 0, 0))
        if t["liquid_h"] > 0:
            name, colour, trans = LIQUIDS[k % len(LIQUIDS)]
            lm = mats.get(f"liquid_{name}") or mats.setdefault(f"liquid_{name}", liquid_material(name, colour, trans))
            lr = t["liquid_r"]
            lh = tip_h + t["liquid_h"]
            # T020: a meniscus, the surface 1 mm higher at the wall than at the centre, about the simulated level
            lprof = [(max(tip_r - 0.0008, 0.0005), 0.0012), (lr * 0.85, tip_h * 0.85), (lr, tip_h),
                     (lr, lh + 0.0006), (lr * 0.92, lh + 0.0002), (lr * 0.75, lh - 0.0002), (lr * 0.4, lh - 0.0004),
                     (0.0004, lh - 0.0004)]
            o = lathe(f"{t['name']}_liquid", lprof, lm, 32)
            place_local(o, e, (0, 0, 0), (1, 0, 0, 0))


def build_racks(scene, poses0, mats, tracks=None, frames=None):
    """The racks at their first poses; a rack in tracks (T026: moved during the job) is keyed per frame, the same
    rigid transform as its body in the replay. Its tray station stays where the rack stood at the start."""
    acrylic = mats.setdefault("acrylic", edge_alpha(principled("acrylic", ACRYLIC_TINT, rough=0.02, ior=1.49,
                                                               alpha=0.5, coat=1.0), *ACRYLIC_ALPHA))
    acrylic.node_tree.nodes["Principled BSDF"].inputs["Coat Roughness"].default_value = 0.02
    tray = mats.setdefault("tray_border", principled("tray_border", (0.02, 0.02, 0.025), rough=0.6))
    for r in scene["racks"]:
        pos, quat = poses0[r["body"]]
        w, d = r["w"], r["d"]
        parent = link(bpy.data.objects.new(r["name"], None))
        parent.location, parent.rotation_mode = pos, "QUATERNION"
        parent.rotation_quaternion = Quaternion(quat)
        station = parent
        if tracks and r["body"] in tracks:
            keyframe(parent, frames, *tracks[r["body"]])
            station = link(bpy.data.objects.new(f"{r['name']}_station", None))
            station.location, station.rotation_mode = pos, "QUATERNION"
            station.rotation_quaternion = Quaternion(quat)
        base = box(f"{r['name']}_lower", (w / 2, d / 2, r["base_t"] / 2), (0, 0, r["base_t"] / 2), acrylic)
        base.parent = parent
        topz = r["grid_z"] - r["grid_t"] / 2
        plate = box(f"{r['name']}_top", (w / 2, d / 2, r["grid_t"] / 2), (0, 0, topz), acrylic)
        plate.parent = parent
        bm = bmesh.new()
        for i in range(r["nx"]):
            for j in range(r["ny"]):
                x = (i - (r["nx"] - 1) / 2) * r["pitch"]
                y = (j - (r["ny"] - 1) / 2) * r["pitch"]
                m = Matrix.Translation((x, y, 0))
                bmesh.ops.create_cone(bm, cap_ends=True, segments=40, radius1=r["hole"] / 2, radius2=r["hole"] / 2,
                                      depth=r["grid_t"] * 3, matrix=m)
        cut_me = bpy.data.meshes.new(f"{r['name']}_holes")
        bm.to_mesh(cut_me)
        bm.free()
        cut = link(bpy.data.objects.new(f"{r['name']}_holes", cut_me))
        cut.parent = plate
        cut.hide_render = cut.hide_viewport = True
        mod = plate.modifiers.new("holes", "BOOLEAN")
        mod.operation, mod.object, mod.solver = "DIFFERENCE", cut, "EXACT"
        with bpy.context.temp_override(object=plate, active_object=plate):      # bake it: no per-frame evaluation
            bpy.ops.object.modifier_apply(modifier=mod.name)
        bpy.data.objects.remove(cut)
        for sx in (-1, 1):
            for sy in (-1, 1):
                leg = box(f"{r['name']}_post", (r["bar"] / 2, r["bar"] / 2, r["grid_z"] / 2),
                          (sx * (w - r["bar"]) / 2, sy * (d - r["bar"]) / 2, r["grid_z"] / 2), acrylic)
                leg.parent = parent
        # T020: 0.5 mm rounded edges inside each part's simulated outline, so the acrylic's edges catch the light
        for part in [o for o in parent.children if o.name.startswith(r["name"]) and BEVEL]:
            bev = part.modifiers.new("edges", "BEVEL")
            bev.width, bev.segments, bev.limit_method = 0.0005, 2, "ANGLE"
            bev.angle_limit = math.radians(40)
            bev.harden_normals = False
        # the tray station's black border, on the bench outside the rack's footprint (0.4 mm, decoration)
        m_in, bw, th = 0.012, 0.010, 0.0004
        for sx in (-1, 1):
            b = box(f"{r['name']}_tray", (bw / 2, d / 2 + m_in + bw, th / 2),
                    (sx * (w / 2 + m_in + bw / 2), 0, th / 2), tray)
            b.parent = station
        for sy in (-1, 1):
            b = box(f"{r['name']}_tray", (w / 2 + m_in, bw / 2, th / 2), (0, sy * (d / 2 + m_in + bw / 2), th / 2),
                    tray)
            b.parent = station


def build_room(scene, mats, base_xy):
    tx, ty, tz = scene["table_half"]
    fz = scene["floor_z"]
    bench = bench_material()
    white = principled("cabinet", WHITE, rough=0.4)
    grey = principled("seam", (0.55, 0.56, 0.58), rough=0.5)
    box("bench_top", (tx, ty, tz), (0, 0, -tz), bench)                 # the simulated table top, top at z = 0
    h = (-2 * tz - fz) / 2
    for sx in (-1, 1):                                                 # cabinets under the bench, set back 3 cm
        box("cabinet", (tx - 0.03, ty / 2 - 0.04, h), (0, sx * ty / 2, fz + h), white)
        box("door_seam", (0.002, 0.002, h - 0.03), (tx - 0.029, sx * ty / 2, fz + h), grey)
        box("plinth", (tx - 0.05, ty / 2 - 0.05, 0.04), (0.02, sx * ty / 2, fz + 0.04), grey)
    box("floor", (6, 6, 0.01), (0, 0, fz - 0.01), floor_material())
    wall = principled("wall", WALL, rough=0.8)
    box("wall_back", (0.02, 6, 1.8), (-2.4, 0, fz + 1.8), wall)
    box("wall_side", (6, 0.02, 1.8), (0, 2.6, fz + 1.8), wall)
    panel = principled("wall_panel", (0.92, 0.95, 1.0), rough=0.3, emission=((0.9, 0.95, 1.0), 1.5))
    box("window", (0.55, 0.01, 0.45), (1.45, 2.57, fz + 1.85), panel)
    # white metal shelving along the back wall, with a few items (soft-focus background)
    metal = principled("shelf_metal", (0.88, 0.89, 0.90), metallic=0.5, rough=0.35)
    tip_base = principled("tipbox", (0.92, 0.93, 0.95), rough=0.35)
    amber = principled("amber_glass", (0.45, 0.17, 0.03), rough=0.08, coat=0.6, alpha=0.92)
    blue_cap = principled("reagent_cap", (0.05, 0.20, 0.65), rough=0.4)
    lid_mats = [principled("tiplid_blue", (0.15, 0.35, 0.80), rough=0.3, alpha=0.85),
                principled("tiplid_yellow", (0.95, 0.75, 0.10), rough=0.3, alpha=0.85),
                principled("tiplid_clear", (0.85, 0.88, 0.92), rough=0.1, alpha=0.5)]
    item_mats = [principled("item_white", (0.92, 0.92, 0.9), rough=0.4),
                 principled("item_box", (0.75, 0.72, 0.65), rough=0.7),
                 principled("item_blue", (0.3, 0.45, 0.65), rough=0.5)]
    for u, y0 in enumerate((-1.6, -0.4, 0.8)):
        for dy in (0.0, 1.1):
            for dx in (0.0, 0.45):
                box("upright", (0.018, 0.018, 1.0), (-2.3 + dx, y0 + dy, fz + 1.0), metal)
        for k, z in enumerate((0.15, 0.6, 1.05, 1.5, 1.95)):
            box("shelf", (0.24, 0.57, 0.012), (-2.075, y0 + 0.55, fz + z), metal)
            if k in (1, 2, 3):
                rng = np.random.default_rng(7 * u + k)
                for n in range(int(rng.integers(2, 6))):
                    kind = int(rng.integers(0, 3))
                    yy = y0 + 0.1 + float(rng.uniform(0, 0.9))
                    if kind == 0:     # a row of bottles
                        for b in range(6):
                            o = lathe("bottle", [(0.018, 0), (0.018, 0.09), (0.008, 0.11), (0.008, 0.12)],
                                      item_mats[0], 16)
                            o.location = (-2.05 + (b % 3) * 0.05, yy + (b // 3) * 0.05, fz + z + 0.012)
                    elif kind == 1 and k != 2:     # T020: stacked pipette-tip boxes with coloured lids
                        for b in range(int(rng.integers(2, 4))):
                            zz = fz + z + 0.012 + 0.0
                            lid = lid_mats[(u + k + b) % len(lid_mats)]
                            o = box("tipbox", (0.06, 0.04, 0.035), (-2.05, yy + b * 0.095, zz + 0.035), tip_base)
                            o2 = box("tiplid", (0.062, 0.042, 0.008), (-2.05, yy + b * 0.095, zz + 0.078), lid)
                    elif kind == 2 and k == 2:     # T020: amber reagent bottles with blue caps
                        for b in range(4):
                            o = lathe("reagent", [(0.0, 0), (0.035, 0), (0.035, 0.12), (0.03, 0.14), (0.015, 0.16),
                                                  (0.015, 0.17)], amber, 24, cap_bottom=False)
                            o.location = (-2.04, yy + b * 0.085, fz + z + 0.012)
                            c = lathe("reagent_cap", [(0.0, 0.17), (0.018, 0.17), (0.018, 0.195), (0.0, 0.195)],
                                      blue_cap, 24)
                            c.location = o.location
                    else:
                        box("item", (0.12, 0.09, 0.07 + 0.05 * kind), (-2.08, yy, fz + z + 0.08 + 0.05 * kind),
                            item_mats[kind])
    # no monitor or keyboard on the bench (owner, 9 December 2026: the bench shows only the cell)
    build_lab_detail(fz, base_xy)


def out_of_reach(objs, base_xy):
    """D50: decoration stays beyond the robot's reach: the nearest point of each object's world bounding box (which
    contains the object) is at least REACH_M from the shoulder (SHOULDER_Z above the base)."""
    bpy.context.view_layer.update()
    c = Vector((base_xy[0], base_xy[1], SHOULDER_Z))
    for o in objs:
        pts = [o.matrix_world @ Vector(b) for b in o.bound_box]
        lo = [min(p[i] for p in pts) for i in range(3)]
        hi = [max(p[i] for p in pts) for i in range(3)]
        near = Vector([min(max(c[i], lo[i]), hi[i]) for i in range(3)])
        dist = (near - c).length
        assert dist >= REACH_M, f"{o.name} is {dist:.2f} m from the robot's shoulder, inside its reach"


def build_lab_detail(fz, base_xy):
    """T020 lab detail, all decoration away from the cell: a side bench along the right-hand wall with a sink and a
    small centrifuge, wall cabinets above it, wall sockets, and a door with a window in the back wall."""
    before = set(bpy.data.objects)
    white = principled("lab_white", (0.88, 0.89, 0.90), rough=0.45)
    epoxy = principled("epoxy_dark", (0.06, 0.065, 0.07), rough=0.5, coat=0.25)
    steel = brushed_metal("steel", (0.75, 0.76, 0.78), 0.95, 0.28)
    dark = principled("lab_dark", (0.05, 0.05, 0.055), rough=0.5)
    glass = principled("door_glass", (0.85, 0.9, 0.95), rough=0.05, alpha=0.25, coat=0.5,
                       emission=((0.85, 0.9, 1.0), 0.4))
    door_m = principled("door", (0.72, 0.74, 0.76), rough=0.45)
    # side bench along the wall at y = 2.6: top 0.90 m above the floor, 0.65 m deep, x from -2.3 to 1.0
    x0, x1, y0, y1, top = -2.3, 1.0, 1.93, 2.58, fz + 0.90
    xm, ym = (x0 + x1) / 2, (y0 + y1) / 2
    box("side_top", ((x1 - x0) / 2, (y1 - y0) / 2, 0.015), (xm, ym, top - 0.015), epoxy)
    box("side_cabinet", ((x1 - x0) / 2 - 0.02, (y1 - y0) / 2 - 0.03, (0.87 - 0.08) / 2),
        (xm, ym + 0.02, fz + 0.08 + (0.87 - 0.08) / 2), white)
    for k in range(6):                                                    # door seams of the cabinets
        box("side_seam", (0.002, 0.002, 0.36), (x0 + 0.02 + k * (x1 - x0) / 6, y0 + 0.009, fz + 0.48), dark)
    # sink: a steel basin let into the top, with a tap
    sx = -1.25
    box("sink_rim", (0.26, 0.21, 0.004), (sx, ym, top + 0.004), steel)
    box("sink_basin", (0.22, 0.17, 0.004), (sx, ym, top + 0.0085), dark)
    tap = lathe("tap", [(0.012, 0), (0.012, 0.30), (0.0, 0.30)], steel, 16)
    tap.location = (sx, ym + 0.20, top)
    spout = box("tap_spout", (0.008, 0.10, 0.008), (sx, ym + 0.11, top + 0.29), steel)
    # a small benchtop centrifuge
    cx = 0.25
    body = lathe("centrifuge", [(0.0, 0), (0.17, 0), (0.18, 0.02), (0.18, 0.20), (0.16, 0.24), (0.0, 0.24)], white, 40)
    body.location = (cx, ym, top)
    lid = lathe("centrifuge_lid", [(0.0, 0.24), (0.15, 0.24), (0.12, 0.27), (0.0, 0.27)], dark, 40)
    lid.location = (cx, ym, top)
    box("centrifuge_panel", (0.05, 0.004, 0.022), (cx, ym - 0.181, top + 0.13), dark)
    # wall cabinets over the side bench
    for k in range(4):
        x = x0 + 0.05 + 0.72 * k + 0.35
        box("wall_cabinet", (0.35, 0.17, 0.33), (x, 2.58 - 0.17, fz + 1.88), white)
        box("cabinet_handle", (0.06, 0.008, 0.006), (x, 2.58 - 0.345, fz + 1.60), steel)
        box("cabinet_seam", (0.002, 0.002, 0.32), (x + 0.35, 2.58 - 0.341, fz + 1.88), dark)
    # wall sockets above the side bench and on the back wall
    for x in (-1.9, -0.6, 0.6):
        box("socket", (0.04, 0.006, 0.04), (x, 2.574, top + 0.25), white)
        box("socket_hole", (0.012, 0.002, 0.012), (x, 2.567, top + 0.25), dark)
    for y in (-1.95, 1.95):
        box("socket", (0.006, 0.04, 0.04), (-2.374, y, fz + 0.35), white)
    # a door with a window, at the back wall's right end
    box("door", (0.02, 0.46, 1.02), (-2.37, -2.2, fz + 1.02), door_m)
    box("door_window", (0.005, 0.16, 0.30), (-2.35, -2.2, fz + 1.45), glass)
    box("door_handle", (0.03, 0.07, 0.01), (-2.33, -1.90, fz + 1.02), steel)
    # ceiling light panels: emissive panels just above the area lights (see build_lights)
    lamp = principled("panel_lamp", (1.0, 1.0, 1.0), rough=0.5, emission=((1.0, 0.98, 0.95), 6.0))
    for x, y in PANELS:
        box("ceiling_panel", (PANEL_SIZE[0] / 2, PANEL_SIZE[1] / 2, 0.01), (x, y, PANEL_Z + 0.02), lamp)
    out_of_reach([o for o in bpy.data.objects if o not in before and o.type == "MESH"], base_xy)
    for o in bpy.data.objects:
        if o.name.startswith("ceiling_panel"):
            o.visible_shadow = False


def build_lights(jitter=False):
    w = bpy.data.worlds.new("world")
    w.use_nodes = True
    bg = w.node_tree.nodes["Background"]
    bg.inputs["Color"].default_value = (*WORLD_COLOUR, 1)
    bg.inputs["Strength"].default_value = WORLD_STRENGTH
    bpy.context.scene.world = w
    for k, (x, y) in enumerate(PANELS):        # T020: soft area lights shaped like the ceiling panels
        ld = bpy.data.lights.new(f"panel{k}", "AREA")
        ld.shape, (ld.size, ld.size_y) = "RECTANGLE", PANEL_SIZE
        ld.energy = PANEL_ENERGY[k]
        ld.color = (1.0, 0.98, 0.95)
        # Soft shadows from EEVEE's shadow tracing over the light's area. Jittered shadows (sampled over the area,
        # accumulated over the samples) left a sand-like speckle on the bench and in the liquids seen through the
        # tubes and racks at the close-ups' 16 samples (T020 review); without jitter the frame is clean and faster.
        ld.use_shadow_jitter = jitter
        o = link(bpy.data.objects.new(f"panel{k}", ld))
        o.location = (x, y, PANEL_Z)


def make_camera(name, spec, size):
    cd = bpy.data.cameras.new(name)
    cd.sensor_fit = "VERTICAL"
    cd.angle_y = math.radians(spec["fovy"])
    cd.clip_start, cd.clip_end = 0.01, 30.0
    cam = link(bpy.data.objects.new(name, cd))
    if spec.get("dof"):
        cd.dof.use_dof = True
        cd.dof.focus_distance = spec["dof"]["focus_m"]
        cd.dof.aperture_fstop = spec["dof"]["fstop"]
    bpy.context.scene.camera = cam
    return cam


def set_cam(cam, pos, mat):
    m = Matrix([list(mat[0]) + [pos[0]], list(mat[1]) + [pos[1]], list(mat[2]) + [pos[2]], [0, 0, 0, 1]])
    cam.matrix_world = m


# --- animation ------------------------------------------------------------------------------------------------
def keyframe(obj, frames, pos, quat):
    """Keyframes on the object's location and quaternion (layered actions, Blender 4.4+), constant interpolation."""
    obj.rotation_mode = "QUATERNION"
    act = bpy.data.actions.new(f"{obj.name}_act")
    slot = act.slots.new(id_type="OBJECT", name=obj.name)
    strip = act.layers.new("poses").strips.new(type="KEYFRAME")
    bag = strip.channelbag(slot, ensure=True)
    n = len(frames)
    for path, arr in (("location", pos), ("rotation_quaternion", quat)):
        for i in range(arr.shape[1]):
            fc = bag.fcurves.new(path, index=i)
            fc.keyframe_points.add(n)
            co = np.empty(2 * n, dtype=np.float32)
            co[0::2], co[1::2] = frames, arr[:, i]
            fc.keyframe_points.foreach_set("co", co)
            fc.keyframe_points.foreach_set("interpolation", np.zeros(n, dtype=np.int32))   # CONSTANT
            fc.update()
    obj.animation_data_create()
    obj.animation_data.action = act
    obj.animation_data.action_slot = slot


def main():
    t_start = time.perf_counter()
    pos_args, opts = parse(sys.argv)
    global BEVEL, LIQUID_STYLE
    BEVEL = opts.get("bevel", "1") == "1"
    LIQUID_STYLE = opts.get("liquid", LIQUID_STYLE)
    scene_dir, poses_path, out = Path(pos_args[0]), Path(pos_args[1]), Path(pos_args[2])
    view = opts.get("view", "overview")
    W, H = (int(v) for v in opts.get("size", "1280x720").split("x"))
    scene = json.loads((scene_dir / "scene.json").read_text())
    meshes = np.load(scene_dir / "meshes.npz")
    P = np.load(poses_path)
    body_ids = [int(b) for b in P["body_ids"]]
    pos, quat = P["pos"], P["quat"]
    F = pos.shape[0]
    a, b = (int(v) for v in opts.get("frames", f"0:{F}").split(":"))
    bpy.ops.wm.read_factory_settings(use_empty=True)
    sc = bpy.context.scene
    mats = {k: (brushed_metal(k, *v) if k in BRUSHED else principled(k, *v)) for k, v in ROBOT_MATERIALS.items()}
    poses0 = {bid: (pos[0, k], quat[0, k]) for k, bid in enumerate(body_ids)}
    empties = {}
    frames = np.arange(F, dtype=np.float32)
    rack_tracks = {}
    for k, bid in enumerate(body_ids):
        if bid in {r["body"] for r in scene["racks"]}:
            if np.ptp(pos[:, k], axis=0).max() > 1e-7 or np.ptp(quat[:, k], axis=0).max() > 1e-7:
                rack_tracks[bid] = (pos[:, k], quat[:, k])          # T026: a rack moved during the job
            continue
        e = link(bpy.data.objects.new(f"body{bid}", None))
        empties[bid] = e
        moving = bool(np.ptp(pos[:, k], axis=0).max() > 1e-7 or np.ptp(quat[:, k], axis=0).max() > 1e-7)
        if moving:
            keyframe(e, frames, pos[:, k], quat[:, k])
        else:
            e.rotation_mode = "QUATERNION"
            e.location, e.rotation_quaternion = pos[0, k], Quaternion(quat[0, k])
    build_robot(scene, meshes, mats, empties)
    build_tubes(scene, empties, mats)
    build_racks(scene, poses0, mats, rack_tracks, frames)
    robot_bodies = [g["body"] for g in scene["geoms"] if g["role"] == "robot"]
    base_xy = tuple(poses0[min(robot_bodies)][0][:2])
    build_room(scene, mats, base_xy)
    if opts.get("deco-shadows", "0") == "0":
        # The background shelving casts no shadow: its soft shadows on the back wall stayed speckled in EEVEE up to
        # 64 samples (development, T014); decoration only, nothing simulated is affected.
        for o in bpy.data.objects:
            if o.name.split(".")[0] in DECO_NO_SHADOW | (FLOOR_NO_SHADOW if opts.get("floor-shadow", "0") == "0"
                                                         else set()):
                o.visible_shadow = False
    if opts.get("tube-shadows", "0") == "0":
        # T020: the tube shells and liquids cast no shadow. Their shadows (alpha-blended casters, each on the other
        # and on the neighbouring tubes) were the sand-like grain in the 1080p close-ups; with them off the liquid at
        # 16 samples is as smooth as at 128. Rendering only: no geometry changes, the racks and robot still cast.
        for o in bpy.data.objects:
            if any(part in o.name for part in TUBE_NO_SHADOW):
                o.visible_shadow = False
    build_lights(opts.get("jitter", "0") == "1")
    for prefix in filter(None, opts.get("hide", "").split(",")):         # hide parts by name (T031: a removed tube)
        for o in bpy.data.objects:
            if prefix in o.name:
                o.hide_render = True
    cam = make_camera(view, scene["cameras"][view], (W, H))
    if view == "closeup":
        cp, cm = P["closeup_pos"], P["closeup_mat"]
        cam.rotation_mode = "QUATERNION"
        qs = np.array([Matrix([list(r) for r in m]).to_quaternion() for m in cm], dtype=np.float32)
        keyframe(cam, frames, cp, qs)
        if "closeup_fovy" in P.files and np.ptp(P["closeup_fovy"]) > 1e-6:
            # T020b: a shot's own lens (the vertical field of view, as MuJoCo's free camera), keyed per frame
            for f, fov in zip(frames, P["closeup_fovy"]):
                cam.data.angle_y = math.radians(float(fov))
                cam.data.keyframe_insert("lens", frame=int(f))
        elif "closeup_fovy" in P.files:
            cam.data.angle_y = math.radians(float(P["closeup_fovy"][0]))
        if "closeup_dist" in P.files and opts.get("dof", "1") == "1":
            # T020: a light depth of field, focused on the close-up's aim point (the event) in every frame
            cam.data.dof.use_dof = True
            cam.data.dof.aperture_fstop = CLOSEUP_FSTOP
            for f, dist in zip(frames, P["closeup_dist"]):
                if dist > 0:
                    cam.data.dof.focus_distance = float(dist)
                    cam.data.dof.keyframe_insert("focus_distance", frame=int(f))
    else:
        c = scene["cameras"][view]
        set_cam(cam, c["pos"], c["mat"])
    engine = opts.get("engine", "EEVEE").upper()
    sc.render.resolution_x, sc.render.resolution_y, sc.render.resolution_percentage = W, H, 100
    sc.render.fps = 30
    sc.view_settings.view_transform = opts.get("view-transform", "AgX")
    looks = [i.identifier for i in sc.view_settings.bl_rna.properties["look"].enum_items]
    for want in () if sc.view_settings.view_transform != "AgX" else ("AgX - Medium High Contrast", "Medium High Contrast", "AgX - Punchy", "Punchy"):
        if want in looks:
            sc.view_settings.look = want
            break
    sc.view_settings.exposure = float(opts.get("exposure", EXPOSURE))
    print("T014 look:", sc.view_settings.view_transform, sc.view_settings.look, looks)
    if engine == "CYCLES":
        sc.render.engine = "CYCLES"
        prefs = bpy.context.preferences.addons["cycles"].preferences
        prefs.compute_device_type = "METAL"
        prefs.get_devices()
        for dev in prefs.devices:
            dev.use = True
        sc.cycles.device = "GPU"
        sc.cycles.samples = int(opts.get("samples", 64))
        sc.cycles.use_denoising = True
    else:
        sc.render.engine = "BLENDER_EEVEE"
        e = sc.eevee
        e.taa_render_samples = int(opts.get("samples", 32))
        e.use_raytracing = opts.get("raytracing", "1") == "1"
        e.ray_tracing_method = "SCREEN"
        e.ray_tracing_options.resolution_scale = opts.get("rt-scale", "1")      # T020: full-resolution reflections
        e.ray_tracing_options.trace_max_roughness = float(opts.get("rt-rough", "0.5"))
        e.use_shadows = True
        e.use_fast_gi = opts.get("fast-gi", "1") == "1"
        for kv in filter(None, opts.get("eevee", "").split(",")):     # e.g. fast_gi_ray_count=4 (tuning)
            k, v = kv.split("=")
            target = e.ray_tracing_options if k.startswith("rt.") else e
            k = k[3:] if k.startswith("rt.") else k
            cur = getattr(target, k)
            setattr(target, k, type(cur)(v) if not isinstance(cur, bool) else v in ("1", "True", "true"))
        for kv in filter(None, opts.get("light", "").split(",")):     # e.g. shadow_filter_radius=3 (tuning)
            k, v = kv.split("=")
            for ld in bpy.data.lights:
                cur = getattr(ld, k)
                setattr(ld, k, type(cur)(v) if not isinstance(cur, bool) else v in ("1", "True", "true"))
        if opts.get("dof") == "0":
            cam.data.dof.use_dof = False
    sc.render.image_settings.file_format = "JPEG"
    sc.render.image_settings.quality = 95
    out.mkdir(parents=True, exist_ok=True)
    sc.render.filepath = str(out / "f#####")
    sc.frame_start, sc.frame_end = a, b - 1
    t_build = time.perf_counter() - t_start
    bpy.ops.render.render(animation=True)
    t_render = time.perf_counter() - t_start - t_build
    (out / f"timing_{a}_{b}.json").write_text(json.dumps({
        "view": view, "size": [W, H], "engine": engine, "frames": b - a, "build_s": round(t_build, 1),
        "render_s": round(t_render, 1), "s_per_frame": round(t_render / max(b - a, 1), 3),
        "samples": int(opts.get("samples", 64 if engine == "CYCLES" else 32))}))
    print(f"T014 Blender: {view} {W}x{H} {engine}: {b - a} frames, build {t_build:.1f} s, "
          f"render {t_render:.1f} s ({t_render / max(b - a, 1):.2f} s per frame)")


main()
