"""T024 development: find "rack moved during a job" cases (tools/t008_study.py run_moved_case) whose rack, when moved,
holds a half-turn symmetric set of tubes: the version 2 contents check cannot tell its orientation (D61).

Usage:
  .venv/bin/python tools/t024_moved_screen.py --seed-base N --range A-B
Replays only each case's random draws (nothing is simulated): the conditions, the variant, the transfer order, the
transfer after which the rack moves and the turn. Assumes every transfer before the move is placed (as in a clean
job). Prints the symmetric cases; a run of the case confirms (some slots may also be hidden at the look, which can
make more cases ambiguous).
"""
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "sim"), str(ROOT / "controller"), str(ROOT / "supervisor"), str(ROOT / "tools")]

import numpy as np  # noqa: E402

import cell  # noqa: E402
import cell_config as cfg  # noqa: E402
import t008_study as st  # noqa: E402


class _Names:
    def __init__(self):
        _, info = cell.build_cell()
        self.tube_body = {t["name"]: k for k, t in enumerate(info["tubes"])}


def contents_at_move(seed_base, index, names):
    rng = st.rng_for(seed_base, "moved", index)
    rng.uniform(-st.RACK_JITTER_M, st.RACK_JITTER_M, 2 * len(cfg.RACKS))      # Conditions draws, in order
    for _ in names.tube_body:
        rng.uniform(-st.TUBE_PLAY_M, st.TUBE_PLAY_M, 2)
    for _ in names.tube_body:
        rng.choice([0.0, 0.5, 1.0])
    rng.uniform(*st.FRICTION_SCALE)
    variant = st.MOVED_MIX[index % len(st.MOVED_MIX)]
    if variant == "source":
        rack = ("r15_src", "r50_src")[(index // len(st.MOVED_MIX)) % 2]
        src = rack
    else:
        rack = variant
        src = {v: k for k, v in st.PAIRS.items()}[rack]
    rt = cfg.RACKS[src][0]
    slots = [(i, j) for i in range(rt.nx) for j in range(rt.ny)]
    order = [slots[k] for k in rng.permutation(len(slots))]
    n = len(order)
    after = int(rng.integers(n // 2 - st.MOVED_HALF_SPAN, n // 2 + st.MOVED_HALF_SPAN + 1))
    yaw_nom = float(rng.choice(st.MOVED_YAWS_DEG))
    held = set(order[after:]) if rack == src else set(order[:after])
    flip = {(rt.nx - 1 - i, rt.ny - 1 - j) for i, j in held}
    return {"index": index, "rack": rack, "source": src, "move_after": after, "yaw_nominal_deg": yaw_nom,
            "held": len(held), "symmetric": flip == held}


def main():
    args = sys.argv[1:]
    seed_base = int(args[args.index("--seed-base") + 1])
    a, b = (int(x) for x in args[args.index("--range") + 1].split("-"))
    names = _Names()
    hits = []
    for i in range(a, b + 1):
        r = contents_at_move(seed_base, i, names)
        if r["symmetric"]:
            hits.append(r)
            print(r)
    print(f"{len(hits)} symmetric of {b - a + 1}")


if __name__ == "__main__":
    main()
