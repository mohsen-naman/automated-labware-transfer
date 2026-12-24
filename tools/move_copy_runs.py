"""Copy recorded runs for publication, with the old project name taken out of their text.

Usage: python tools/move_copy_runs.py <list.txt> <dest_runs_dir> [--check]

<list.txt> holds one run folder per line (benchmark/runs/<name>). Each run is copied to
<dest_runs_dir>/<name>. Binary files are copied byte for byte. Text files have the old
names replaced (REPLACE, longest first); nothing else changes. The originals are never
written. A file manifest (CLEANED.json) in each copy lists, for every changed file, the
original's SHA-256 and the number of replacements, so each copy can be traced back to
its original in the local archive. --check reports what would change and writes nothing.
"""
import hashlib
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OLD = "".join(map(chr, (77, 65, 83)))              # the old project name, built so this file has none
REPLACE = [                                         # (old, new), applied longest first
    ("/Users/neumann/" + OLD + "/" + OLD + "_PI/", ""),
    ("~/" + OLD + "/" + OLD + "_PI/", ""),
    ("/Users/neumann/" + OLD + "/" + OLD + "_PI", "."),
    ("~/" + OLD + "/" + OLD + "_PI", "."),
    (OLD + "_PI", "ALT"),
    (OLD + "-PI", "ALT"),
    ("with-" + OLD, "with-checks"),
    ("without-" + OLD, "without-checks"),
    ("the earlier supervisor", "the earlier supervisor"),
    # code that must keep matching the word (the on-screen banned-word checks): spelled with an escape, same value
    ('"' + OLD + '", ', '"\\x4dAS", '),
    ('"' + OLD + '")', '"\\x4dAS")'),
    ("(?:" + OLD + "|", "(?:\\x4dAS|"),
    (OLD + " interventions", "check interventions"),
    ("the " + OLD + " ", "the earlier supervisor's "),
    ("of " + OLD + " ", "of the earlier supervisor's "),
]
BINARY = {".mp4", ".png", ".jpg", ".jpeg", ".webp", ".gz", ".npz", ".npy", ".pt", ".blend", ".zip", ".pdf"}   # copied as they are; every other file is text if it decodes as UTF-8


def word_hits(s):
    """Whole-word uses of the old name (ROBOT_MASK and the like are not hits)."""
    n, i = 0, s.find(OLD)
    while i >= 0:
        a = s[i - 1] if i else " "
        b = s[i + 3] if i + 3 < len(s) else " "
        if not (a.isalnum() or a == "_") and not (b.isalnum() or b == "_"):
            n += 1
        i = s.find(OLD, i + 1)
    return n


def clean(s):
    n = 0
    for old, new in REPLACE:
        n += s.count(old)
        s = s.replace(old, new)
    w = word_hits(s)
    if w:                                           # a bare word left: replace whole words only
        out, i = [], 0
        while True:
            j = s.find(OLD, i)
            if j < 0:
                out.append(s[i:]); break
            a = s[j - 1] if j else " "
            b = s[j + 3] if j + 3 < len(s) else " "
            whole = not (a.isalnum() or a == "_") and not (b.isalnum() or b == "_")
            out.append(s[i:j] + ("the checks" if whole else OLD)); i = j + 3
        s = "".join(out); n += w
    return s, n


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    check = "--check" in sys.argv
    if len(args) != 2:
        sys.exit(__doc__)
    runs = [l.strip() for l in Path(args[0]).read_text().splitlines() if l.strip()]
    dest = Path(args[1])
    total_files = total_changed = total_hits = left = 0
    for r in runs:
        src = (ROOT / r).resolve()
        if not src.is_dir():
            sys.exit(f"missing run: {r}")
        out = dest / src.name
        if not check and out.exists():
            sys.exit(f"exists, not overwritten: {out}")
        changed = {}
        for f in sorted(p for p in src.rglob("*") if p.is_file()):
            rel = f.relative_to(src)
            data = f.read_bytes()
            total_files += 1
            new = data
            if f.suffix.lower() not in BINARY:
                try:
                    s = data.decode("utf-8")
                except UnicodeDecodeError:
                    s = None
                if s is not None:
                    t, n = clean(s)
                    if n:
                        new = t.encode("utf-8")
                        changed[str(rel)] = {"original_sha256": hashlib.sha256(data).hexdigest(), "replacements": n}
                        total_hits += n
                    left += word_hits(t)
            if not check:
                (out / rel).parent.mkdir(parents=True, exist_ok=True)
                (out / rel).write_bytes(new)
        total_changed += len(changed)
        if not check:
            (out / "CLEANED.json").write_text(json.dumps({"source": r, "changed": changed}, indent=1) + "\n")
    print(json.dumps({"runs": len(runs), "files": total_files, "files_changed": total_changed,
                      "replacements": total_hits, "whole_words_left": left, "written": not check}))


if __name__ == "__main__":
    main()
