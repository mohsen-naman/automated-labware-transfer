"""Evidence fusion for tube transfers (T006): the earlier supervisor's V0.1 rule, physical evidence first.

Port of the earlier supervisor's `benchmark/evidence_fusion_temporal_memory/fusion_rules.py` (rule set in its
FUSION_RULES.md), rewritten for capped tubes and racks. Inputs are the physical gate results
(supervisor/gates.py) and the overhead-camera slot measurements (supervisor/vision.py).
Output is a state with reasons; fusion has no execution authority (the guard decides).

Rules:
  1. A physical gate that fails decides the state; image evidence cannot overrule it.
  2. Image evidence can stop a step before any physical evidence exists (source slot empty or
     wrong size, destination slot occupied), or flag a placed tube as not seated.
  3. "unknown" image evidence never blocks; the physical gates still run.
"""
import math

CAP_DIAM_TOL_MM = 4.0       # measured cap diameter vs the expected cap (within 0.5 mm since T008b's narrower cap band)
SEATED_TOP_TOL_M = 0.003    # placed cap top within this of the seated height
SEATED_OFFSET_MM = 2.0      # and its centre within this of the slot centre: the success limit (T008b; was 3.0,
                            # looser than success, so 2-3 mm placements passed unnoticed in T008)
SEATED_OFFSET_EUCLID = False  # T013b: True measures the centre offset as a distance (was: larger of x and y)


def fuse_pre_pick(image, cap_od_mm):
    if image["status"] == "unknown":
        return {"state": "unclear", "reasons": ["source slot not visible: " + image.get("reason", "")]}
    if image["status"] == "empty":
        return {"state": "source_empty", "reasons": ["no surface above the rack grid in the source slot"]}
    if abs(image["cap_diam_mm"] - cap_od_mm) > CAP_DIAM_TOL_MM:
        return {"state": "wrong_tube", "reasons": [f"cap {image['cap_diam_mm']} mm, expected {cap_od_mm} mm"]}
    return {"state": "present", "reasons": [f"cap {image['cap_diam_mm']} mm at z {image['cap_top_z']}"]}


def fuse_grasp(grasp_ok, gap_mm):
    return {"state": "retained" if grasp_ok else "missed", "reasons": [f"finger gap {gap_mm} mm"]}


def fuse_pre_place(hold_ok, image):
    if not hold_ok:
        return {"state": "lost", "reasons": ["finger gap left the cap band"]}
    if image["status"] == "occupied":
        return {"state": "destination_blocked",
                "reasons": [f"surface at z {image['cap_top_z']} in the destination slot"]}
    if image["status"] == "unknown":
        return {"state": "retained_destination_unclear", "reasons": ["destination slot not visible"]}
    return {"state": "retained_destination_free", "reasons": ["destination slot empty"]}


def fuse_seated(image, seated_top_z, offset_mm=None):
    """offset_mm (T034): the centre limit for this item; None (the default) is SEATED_OFFSET_MM."""
    limit = SEATED_OFFSET_MM if offset_mm is None else offset_mm
    if image["status"] == "unknown":
        return {"state": "unclear", "reasons": ["slot not visible"]}
    if image["status"] == "empty":
        return {"state": "not_placed", "reasons": ["slot empty"]}
    dz = image["cap_top_z"] - seated_top_z
    if SEATED_OFFSET_EUCLID:     # distance from the slot centre, as the success limit is measured (T013b)
        off = float(math.hypot(*image["offset_mm"]))
    else:                        # larger of the x and y offsets (T006-T013)
        off = max(abs(x) for x in image["offset_mm"])
    if abs(dz) <= SEATED_TOP_TOL_M and off <= limit:
        return {"state": "seated", "reasons": [f"cap top {dz * 1000:+.1f} mm, centre offset {off:.1f} mm"]}
    return {"state": "not_seated", "reasons": [f"cap top {dz * 1000:+.1f} mm, centre offset {off:.1f} mm"]}
