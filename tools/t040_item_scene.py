"""T040 Blender scene (D87): the item cell (media bottles on locating plates, cryovials in an SBS rack) in the look of
the tube videos (D49, D50, D51, T020).

Run by tools/t040_render.py (never by hand in a registered run):
  Blender -b --factory-startup --python tools/t040_item_scene.py -- <scene dir> <poses.npz> <out dir>
        --view hero|closeup|overview --size WxH [--frames A:B] [--samples N] [--hide name,name]

The tube scene's builder is reused unchanged: tools/t014_blender_scene.py is loaded (its source without the final
main() call) and its main() runs with two of its builders replaced: build_tubes by build_items and build_racks by
build_holders below. Everything else is t014's: the robot (the Menagerie meshes as MuJoCo compiled them), the room,
the bench at the simulated table top, the lights, the cameras, the keyframing, EEVEE and the AgX look of T020, and its
rendering rules (the clear shells and liquids cast no shadow; decoration beyond the robot's reach, asserted).

<scene dir> holds scene.json and meshes.npz (written by tools/t040_render.export_item_scene): the robot's visual
geoms, every item (type, its parts as MuJoCo has them, the drawn fill, the cap colour) and every holder (type,
grid, footprint, its side tab as the compiled model has it).

Exact geometry (D50): every surface the robot or an item touches is drawn where the simulation has it:
  items     the clear body at the simulated radius and height, the cap at the simulated radius and height (the
            fingers close on it), the base at z = 0 of the body frame. Between the simulation's stepped cylinders
            (bottle shoulder and neck, which nothing touches) the glass is drawn as a smooth shoulder; the cryovial's
            foot at the simulated radius;
  holders   the base plate, the top plate at the simulated grid height and thickness with a hole or pocket at every
            simulated position (the simulation's square openings drawn round, of the same width, as t014 draws the
            tube racks' holes), the corner posts, and the side tab where the model has one.
Only materials and decoration are added: printed white graduation ticks and a white marking field (no numbers, no
words, no brand), a GL 45 pouring ring under the bottle cap (between the neck and the cap, where nothing touches), the
caps' knurling (bump only), the cryovial caps' coloured inserts (recessed in the cap top, inside the simulated cap).
Liquid: drawn at the job's simulated fill (the volume its mass stands for), from the item's liquid floor.

Materials, all procedural (nothing downloaded):
  borosilicate glass  clear, alpha-blended gloss with a coat (as t014's clear parts, for the same reason: EEVEE's
                      refraction fogged what lies behind), a faint blue-green edge tint
  GL 45 cap           blue polypropylene, knurled (t014's cap shader), with its pouring ring
  cryovial            clear polypropylene (t014's frosted tube look, a little clearer), external-thread cap in the
                      simulated cap colour with a coloured insert
  SBS rack            polypropylene, blue (ASSUMED colour)
  locating plates     neutral grey polymer, matt (ASSUMED: the design note gives no material)
"""
import math
import sys
from pathlib import Path

import bpy
from mathutils import Matrix, Quaternion

HERE = Path(__file__).resolve().parent
T14 = HERE / "t014_blender_scene.py"

# --- load the tube scene's builder without running it ----------------------------------------------------------------
_src = T14.read_text().rstrip()
assert _src.endswith("\nmain()"), "t014_blender_scene.py no longer ends with main(): check the reuse"
ns = {"__name__": "t014_blender_scene", "__file__": str(T14)}
exec(compile(_src[:-len("main()")], str(T14), "exec"), ns)       # noqa: S102  (the project's own file, read only)
principled, edge_alpha, Nodes, lathe, box, link = (ns[k] for k in ("principled", "edge_alpha", "Nodes", "lathe",
                                                                     "box", "link"))

# --- the look of the items -------------------------------------------------------------------------------------------
GLASS = (0.93, 0.96, 0.96)
GLASS_ALPHA = (0.05, 0.78)              # face-on to grazing (t014's edge_alpha)
PP_CLEAR = (0.88, 0.90, 0.92)
PP_ALPHA = (0.12, 0.75)                 # the cryovial: a little clearer than the frosted tubes (0.16, 0.80)
PRINT_WHITE = (0.95, 0.95, 0.94)
PRINT_GLOW = 0.35
SHOULDER_MARGIN = 0.002                  # the bottle's S-shoulder: its middle this far below the simulated shoulder
SBS_COLOUR = (0.16, 0.36, 0.66)         # ASSUMED: a blue polypropylene rack
PLATE_COLOUR = (0.43, 0.45, 0.48)       # ASSUMED: a neutral grey polymer
INSERTS = [(0.95, 0.80, 0.10), (0.20, 0.65, 0.30), (0.15, 0.40, 0.85), (0.85, 0.15, 0.15), (0.93, 0.93, 0.92),
           (0.55, 0.25, 0.70)]          # the cryovial caps' coloured inserts, in turn
# Liquids, in turn: culture media colours (t014's pink, pale green and amber; a pale straw instead of its clear one)
MEDIA = [("pink", (0.95, 0.25, 0.55)), ("pale green", (0.62, 0.88, 0.55)), ("straw", (0.93, 0.80, 0.45)),
         ("amber", (0.85, 0.45, 0.08))]
# Graduation ticks: (minor step, major step, first, last) in mL, per item type. No numbers are printed.
SCALE_ML = {"bottle100": (10.0, 50.0, 20.0, 100.0), "bottle250": (25.0, 50.0, 50.0, 250.0),
            "cryo2": (0.25, 0.5, 0.5, 2.0)}
FACE = -0.785                            # the cameras look from about -45 degrees about the item's axis (as t014)


def printed_shell(name, colour, alpha, item, rough, coat, ior):
    """A clear shell (alpha-blended gloss, edge alpha) with white graduation ticks and a white marking field, both
    drawn by the shader in the item's own frame (object coordinates: z up from the base); the field on the cryovial
    only."""
    m = edge_alpha(principled(name, colour, rough=rough, ior=ior, alpha=0.5, coat=coat), *alpha)
    nt = m.node_tree
    bsdf = nt.nodes["Principled BSDF"]
    bsdf.inputs["Coat Roughness"].default_value = 0.04
    alpha_in = bsdf.inputs["Alpha"].links[0].from_socket
    N = Nodes(m)
    ang = N.m("ARCTAN2", N.y, N.x)
    z0, z1, r_l = item["liquid"]
    area = math.pi * r_l ** 2
    minor, major, first, last = SCALE_ML[item["type"]]
    lw = 0.0006 if item["type"] != "cryo2" else 0.00035
    zr = N.m("SUBTRACT", N.z, z0)
    pitch = minor * 1e-6 / area
    mod_minor = N.m("LESS_THAN", N.m("FLOORED_MODULO", N.m("ADD", zr, lw / 2), pitch), lw)
    mod_major = N.m("LESS_THAN", N.m("FLOORED_MODULO", N.m("ADD", zr, lw / 2), major * 1e-6 / area), lw)
    g_c = FACE + 0.55
    da = N.m("ABSOLUTE", N.m("SUBTRACT", ang, g_c))
    w_minor, w_major = (0.16, 0.30) if item["type"] != "cryo2" else (0.30, 0.55)
    ticks = N.m("MAXIMUM", N.m("MULTIPLY", mod_minor, N.m("LESS_THAN", da, w_minor)),
                N.m("MULTIPLY", mod_major, N.m("LESS_THAN", da, w_major)))
    ticks = N.m("MULTIPLY", ticks, N.inside(zr, first * 1e-6 / area - lw, last * 1e-6 / area + lw))
    p_c = FACE - 0.55                                 # the marking field
    if item["type"] == "cryo2":
        field = N.m("MULTIPLY", N.inside(ang, p_c - 0.55, p_c + 0.55), N.inside(N.z, 0.010, 0.030))
        mark = N.m("MAXIMUM", ticks, field)
    else:       # the bottles: ticks only (a marking field read as a grey label through the glass, development stills)
        mark = ticks
    col = N.mix(mark, colour, PRINT_WHITE)
    nt.links.new(col, bsdf.inputs["Base Color"])
    nt.links.new(N.m("MAXIMUM", alpha_in, N.m("MULTIPLY", mark, 0.95)), bsdf.inputs["Alpha"])
    nt.links.new(N.m("ADD", rough, N.m("MULTIPLY", mark, 0.45)), bsdf.inputs["Roughness"])
    # the print reads white, not grey, where the bench light does not reach it (development stills: the field
    # looked like a grey label); a faint self-light on the print only
    bsdf.inputs["Emission Color"].default_value = (*PRINT_WHITE, 1.0)
    nt.links.new(N.m("MULTIPLY", mark, PRINT_GLOW), bsdf.inputs["Emission Strength"])
    return m


def cap_mat(mats, key, colour, cap_od):
    """t014's knurled screw-cap shader in the item's cap colour."""
    ns["CAP_COLOURS"][key] = colour
    return mats.get(f"cap_{key}") or mats.setdefault(f"cap_{key}", ns["cap_material"](key, cap_od))


def liquid_mat(mats, k):
    """A culture medium's colour, opaque and matt with t014's soft self-light. Opaque, not alpha-blended as t014's
    tube liquids: behind the alpha-blended glass the blended liquid's faces sorted badly (a saw-tooth edge at the
    meniscus, development still); the clear shell in front still shows it through."""
    name, colour = MEDIA[k % len(MEDIA)]
    if f"medium_{name}" not in mats:
        m = principled(f"medium_{name}", colour, rough=0.30, ior=1.33, coat=0.6, emission=(colour, 0.10))
        b = m.node_tree.nodes["Principled BSDF"]
        b.inputs["Specular IOR Level"].default_value = 0.35
        b.inputs["Coat Roughness"].default_value = 0.08      # a glossy sheen on the surface (step 1 review: "a block")
        # richer towards grazing angles, as a coloured liquid seen through a longer path at its edges, lighter where
        # it faces the camera, so the column reads round and the top reads as a surface
        nt = m.node_tree
        lw = nt.nodes.new("ShaderNodeLayerWeight")
        lw.inputs["Blend"].default_value = 0.35
        mix = nt.nodes.new("ShaderNodeMix")
        mix.data_type = "RGBA"
        nt.links.new(lw.outputs["Facing"], mix.inputs["Factor"])
        mix.inputs[6].default_value = (*(min(1.0, 0.75 * c + 0.25) for c in colour), 1.0)
        mix.inputs[7].default_value = (*(0.80 * c for c in colour), 1.0)
        nt.links.new(mix.outputs[2], b.inputs["Base Color"])
        mats[f"medium_{name}"] = m
        # the free surface: the medium's colour, deeper, glossy, so it reflects the room as a liquid does
        top = principled(f"medium_{name}_top", tuple(0.70 * c for c in colour), rough=0.06, ior=1.33,
                         emission=(colour, 0.05))
        top.node_tree.nodes["Principled BSDF"].inputs["Specular IOR Level"].default_value = 0.6
        mats[f"medium_{name}_top"] = top
    return mats[f"medium_{name}"]


def liquid_top_mat(mats, k):
    liquid_mat(mats, k)
    return mats[f"medium_{MEDIA[k % len(MEDIA)][0]}_top"]


def liquid(name, z0, r, h, mat, round_bottom=0.0, top_mat=None):
    """A liquid column from z0, h high, radius r, with t014's 1 mm meniscus (the surface higher at the wall)."""
    top = z0 + h
    prof = ([(max(r - round_bottom, 0.0004), z0), (r, z0 + round_bottom)] if round_bottom else [(r, z0)])
    prof += [(r, top + 0.0006), (r * 0.92, top + 0.0002), (r * 0.75, top - 0.0002), (r * 0.4, top - 0.0004),
             (0.0004, top - 0.0004)]
    obj = lathe(name, prof, mat, 40)
    if top_mat is not None:            # the free surface: its own glossy material (faces above the wall's top)
        obj.data.materials.append(top_mat)
        for poly in obj.data.polygons:
            if poly.center.z > top - 0.0008 and poly.normal.z > 0.3:
                poly.material_index = 1
    return obj


def place(obj, parent):
    obj.parent = parent
    obj.rotation_mode = "QUATERNION"
    obj.location = (0, 0, 0)
    obj.rotation_quaternion = Quaternion((1, 0, 0, 0))


def ridged_cap(z_bottom, z_top, r, ridges=10, top_recess=None):
    """A screw cap's profile, bottom to top: t014's grip ridges, a rounded top edge, and optionally a recess in the
    top for an insert (radius, depth)."""
    ch = z_top - z_bottom
    prof = [(r - 0.0006, z_bottom), (r, z_bottom + 0.0006)]
    for i in range(ridges):
        z = z_bottom + 0.0012 + (ch - 0.003) * i / ridges
        prof += [(r, z), (r - 0.0003, z + (ch - 0.003) / (2 * ridges))]
    prof += [(r, z_top - 0.0010), (r - 0.0010, z_top)]
    if top_recess:
        rr, dz = top_recess
        prof += [(rr, z_top), (rr, z_top - dz), (0.0, z_top - dz)]
    return prof


def sim_radius(parts, z):
    """The simulated outline's radius at height z (the largest part covering z, cap included)."""
    return max([p[2] for p in parts if p[0] - 1e-9 <= z <= p[1] + 1e-9] or [0.0])


def build_bottle(it, e, mats, k):
    parts = it["parts"]
    R = parts[0][2]
    shoulder = parts[0][1]
    neck_z0, h = parts[2][0], parts[2][1]
    rn = parts[2][2]
    cz0, cz1, rc = parts[3][0], parts[3][1], parts[3][2]
    glass = mats.get(f"glass_{it['type']}") or mats.setdefault(
        f"glass_{it['type']}", printed_shell(f"glass_{it['type']}", GLASS, GLASS_ALPHA, it, 0.03, 0.6, 1.47))
    # The shoulder and neck inside the simulated outline (D50; reviewer, step 1: the bottles read as straight jars):
    # a smooth S from the body (vertical) to the neck (vertical), smoothstep in radius, ending at the simulated neck
    # radius where the simulated neck starts. Its middle (the mean of body and neck radius, which is the simulation's
    # shoulder cylinder) lies SHOULDER_MARGIN below that cylinder's bottom, so above it the S stays inside the shoulder
    # cylinder and below it inside the body. Every profile point is checked against the simulated radius at its height.
    z_n = neck_z0
    z_a = 2 * shoulder - z_n - SHOULDER_MARGIN
    prof = [(R - 0.004, 0.0), (R - 0.0012, 0.0003), (R - 0.0002, 0.0018), (R, 0.004), (R, z_a)]
    for i in range(1, 25):
        u = i / 24
        prof.append((R - (R - rn) * u * u * (3 - 2 * u), z_a + (z_n - z_a) * u))
    prof += [(rn, h)]
    for r, z in prof:
        assert r <= sim_radius(parts, z) + 1e-9, f"{it['name']}: glass at z {z:.4f} r {r:.4f} outside the simulation"
    place(lathe(f"{it['name']}_shell", prof, glass, 64, cap_top=False), e)
    cm = cap_mat(mats, it["type"], it["cap_rgb"], 2 * rc)
    place(lathe(f"{it['name']}_cap", ridged_cap(cz0, cz1, rc, ridges=14), cm, 64), e)
    ring = mats.get("pour_ring") or mats.setdefault("pour_ring", principled("pour_ring", tuple(
        0.85 * c for c in it["cap_rgb"]), rough=0.45))
    rr = rc - 0.0012               # the pouring ring: 2.5 mm under the cap, so the glass neck shows below it
    place(lathe(f"{it['name']}_ring", [(rn, cz0 - 0.0025), (rr - 0.0005, cz0 - 0.0025), (rr, cz0 - 0.0020),
                                       (rr, cz0 - 0.0003), (rn, cz0 - 0.0003)], ring, 64), e)
    if it["fill_h"] > 0:
        z0, _, r_l = it["liquid"]
        place(liquid(f"{it['name']}_liquid", z0, r_l, it["fill_h"], liquid_mat(mats, k), round_bottom=0.002,
                             top_mat=liquid_top_mat(mats, k)), e)


def build_cryovial(it, e, mats, k):
    parts = it["parts"]
    foot_h, r_f = parts[0][1], parts[0][2]
    r_b = parts[1][2]
    cz0, cz1, rc = parts[2][0], parts[2][1], parts[2][2]
    shell = mats.get("pp_cryo2") or mats.setdefault(
        "pp_cryo2", printed_shell("pp_cryo2", PP_CLEAR, PP_ALPHA, it, 0.28, 0.35, 1.49))
    prof = [(r_f - 0.0012, 0.0), (r_f - 0.0002, 0.0003), (r_f, 0.0008), (r_f, foot_h - 0.0004), (r_b, foot_h + 0.0002),
            (r_b, cz0 + 0.0015)]
    place(lathe(f"{it['name']}_shell", prof, shell, 40, cap_top=False), e)
    cm = cap_mat(mats, "cryo2", it["cap_rgb"], 2 * rc)
    place(lathe(f"{it['name']}_cap", ridged_cap(cz0, cz1, rc, ridges=8, top_recess=(rc - 0.0013, 0.0007)), cm, 48), e)
    ins = INSERTS[k % len(INSERTS)]
    im = mats.get(f"insert{k % len(INSERTS)}") or mats.setdefault(
        f"insert{k % len(INSERTS)}", principled(f"insert{k % len(INSERTS)}", ins, rough=0.35, coat=0.2))
    place(lathe(f"{it['name']}_insert", [(rc - 0.0015, cz1 - 0.0007), (rc - 0.0015, cz1 - 0.0002),
                                         (0.0, cz1 - 0.0002)], im, 40), e)
    if it["fill_h"] > 0:
        z0, _, r_l = it["liquid"]
        place(liquid(f"{it['name']}_liquid", z0, r_l, it["fill_h"], liquid_mat(mats, k), round_bottom=0.0025,
                             top_mat=liquid_top_mat(mats, k)), e)


def build_items(scene, empties, mats):
    """Replaces t014's build_tubes: every item on its body's (keyframed) empty."""
    for k, it in enumerate(scene["items"]):
        e = empties[it["body"]]
        if it["type"] == "cryo2":
            build_cryovial(it, e, mats, k)
        else:
            build_bottle(it, e, mats, k)


def holder_material(mats, kind):
    if kind == "sbs":
        if "sbs_pp" not in mats:
            mats["sbs_pp"] = principled("sbs_pp", SBS_COLOUR, rough=0.42, coat=0.1)
            ns["noise_ramp"](mats["sbs_pp"], 300.0, (0.38,), (0.46,), target="Roughness")   # a faint moulded texture
        return mats["sbs_pp"]
    m = mats.get("plate_polymer") or mats.setdefault("plate_polymer", principled("plate_polymer", PLATE_COLOUR,
                                                                                    rough=0.55, coat=0.05))
    return m


def build_holders(scene, poses0, mats, tracks=None, frames=None):
    """Replaces t014's build_racks: each holder at its first pose (keyed per frame if it moved during the job, as
    t014 keys a moved rack): base plate, top plate with a round opening at every simulated position (the
    simulation's square opening, same width), corner posts (the SBS rack; on a plate they lie inside the solid),
    and the side tab where the model has one."""
    for r in scene["racks"]:
        pos, quat = poses0[r["body"]]
        mat = holder_material(mats, r["kind"])
        parent = link(bpy.data.objects.new(r["name"], None))
        parent.location, parent.rotation_mode = pos, "QUATERNION"
        parent.rotation_quaternion = Quaternion(quat)
        if tracks and r["body"] in tracks:
            ns["keyframe"](parent, frames, *tracks[r["body"]])
        w, d = r["w"], r["d"]
        base = box(f"{r['name']}_lower", (w / 2, d / 2, r["base_t"] / 2), (0, 0, r["base_t"] / 2), mat)
        base.parent = parent
        topz = r["grid_z"] - r["grid_t"] / 2
        plate = box(f"{r['name']}_top", (w / 2, d / 2, r["grid_t"] / 2), (0, 0, topz), mat)
        plate.parent = parent
        import bmesh
        bm = bmesh.new()
        for i in range(r["nx"]):
            for j in range(r["ny"]):
                x = (i - (r["nx"] - 1) / 2) * r["pitch"]
                y = (j - (r["ny"] - 1) / 2) * r["pitch"]
                bmesh.ops.create_cone(bm, cap_ends=True, segments=64 if r["kind"] == "plate" else 40,
                                      radius1=r["hole"] / 2, radius2=r["hole"] / 2, depth=r["grid_t"] * 3,
                                      matrix=Matrix.Translation((x, y, 0)))
        cut_me = bpy.data.meshes.new(f"{r['name']}_holes")
        bm.to_mesh(cut_me)
        bm.free()
        cut = link(bpy.data.objects.new(f"{r['name']}_holes", cut_me))
        cut.parent = plate
        cut.hide_render = cut.hide_viewport = True
        mod = plate.modifiers.new("holes", "BOOLEAN")
        mod.operation, mod.object, mod.solver = "DIFFERENCE", cut, "EXACT"
        with bpy.context.temp_override(object=plate, active_object=plate):
            bpy.ops.object.modifier_apply(modifier=mod.name)
        bpy.data.objects.remove(cut)
        if r["kind"] == "sbs":
            for sx in (-1, 1):
                for sy in (-1, 1):
                    leg = box(f"{r['name']}_post", (r["bar"] / 2, r["bar"] / 2, r["grid_z"] / 2),
                              (sx * (w - r["bar"]) / 2, sy * (d - r["bar"]) / 2, r["grid_z"] / 2), mat)
                    leg.parent = parent
        for k, mk in enumerate(r["marks"]):
            mm = mats.get("side_tab") or mats.setdefault("side_tab", principled("side_tab", tuple(mk["rgba"][:3]),
                                                                                 rough=0.45))
            tab = box(f"{r['name']}_tab{k}", tuple(mk["size"]), tuple(mk["pos"]), mm)
            tab.parent = parent
        for part in [o for o in parent.children if o.name.startswith(r["name"]) and ns["BEVEL"]]:
            bev = part.modifiers.new("edges", "BEVEL")
            bev.width, bev.segments, bev.limit_method = 0.0005, 2, "ANGLE"
            bev.angle_limit = math.radians(40)
            bev.harden_normals = False


ns["build_tubes"] = build_items
ns["build_racks"] = build_holders
ns["main"]()
