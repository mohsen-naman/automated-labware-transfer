"""T035 shared pieces of the check tools (tools/t035_check.py, tools/t035_browser.py, tools/t035_criteria.py):
the seed base rules and the run record written into every summary.json.

Seed bases: the development base is DEV_SEED_BASE. A registered study's seed base is never used by these tools,
and with --official the development base is refused too, so an official run uses cases no development check saw.
The registered bases are read from the protocols in benchmark/protocols/ (every number on a line that speaks of a
seed, and every number in a table whose header names a seed base), except T035's own protocol, which registers the
official run's base.
"""
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PROTOCOLS = ROOT / "benchmark" / "protocols"
DEV_SEED_BASE = 3503500                # T035 development only
OWN_PROTOCOL = "T035"                  # its seed base is the official run's


def _numbers(line):
    """Whole numbers of 4 or more digits in a line; '24 700 000' counts as 24700000; 'A to B' / 'A–B' ranges of
    up to 1000 numbers are expanded."""
    line = re.sub(r"(?<=\d) (?=\d{3}\b)", "", line)
    out = set()
    for a, b in re.findall(r"\b(\d{4,})\s*(?:to|–|-)\s*(\d{4,})\b", line):
        a, b = int(a), int(b)
        if 0 < b - a <= 1000:
            out.update(range(a, b + 1))
    out.update(int(x) for x in re.findall(r"\b\d{4,}\b", line))
    return out


def registered_seed_bases(own=(OWN_PROTOCOL,)):
    """{seed: [protocol files]} for every seed named in the registered protocols, except the run's own (`own`:
    protocol name prefixes; T035 by default, T049 for the layout check's official run)."""
    found = {}
    for p in sorted(PROTOCOLS.glob("*.md")):
        if p.name.startswith(tuple(own)):
            continue
        in_seed_table = False
        for line in p.read_text(encoding="utf-8").splitlines():
            if line.startswith("|"):
                if re.search(r"seed", line, re.I) and not re.search(r"\d{4,}", line):
                    in_seed_table = True                      # a table header naming a seed column
                    continue
            else:
                in_seed_table = False
            if in_seed_table or re.search(r"seed", line, re.I):
                for n in _numbers(line):
                    if 1000 <= n:
                        found.setdefault(n, []).append(p.name)
    return found


def check_seed_base(base, official, own=(OWN_PROTOCOL,)):
    """Exit with a reason when the seed base may not be used (registered by a protocol other than the run's own)."""
    reg = registered_seed_bases(own)
    if base in reg:
        sys.exit(f"seed base {base} is registered by {sorted(set(reg[base]))}: refused")
    if official and base == DEV_SEED_BASE:
        sys.exit(f"seed base {base} is the development base: refused with --official")


def git(*args):
    try:
        return subprocess.run(["git", *args], cwd=ROOT, capture_output=True, text=True, check=True).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return None


def run_record(seed_base, official):
    """The command, the commit, whether tracked files differ from it, and the seed base."""
    dirty = git("status", "--porcelain", "--untracked-files=no")
    return {"command": " ".join([Path(sys.executable).name, *sys.argv]), "cwd": str(Path.cwd()),
            "commit": git("rev-parse", "HEAD"), "dirty": None if dirty is None else bool(dirty),
            "dirty_files": dirty.splitlines()[:20] if dirty else [], "seed_base": seed_base, "official": official}


def take_option(args, name, cast=str, default=None):
    """Remove `name value` from args and return the value (or default)."""
    if name in args:
        k = args.index(name)
        v = cast(args[k + 1])
        del args[k:k + 2]
        return v
    return default


def take_flag(args, name):
    if name in args:
        args.remove(name)
        return True
    return False
