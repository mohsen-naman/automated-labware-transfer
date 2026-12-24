"""Build the static replay of the operator interface (T035 step 6, D76) from two recordings (operator_ui/record.py).

  .venv/bin/python operator_ui/replay/build.py <recordings dir> <out dir>

<recordings dir> holds 15/ and 50/, as record.py writes them. The out dir must be new. It gets a self-contained
static folder, with relative paths only and nothing loaded from outside, that works from file:// and from any static
host:

  index.html, replay.js                   operator_ui/replay/
  app.js, app.css                         operator_ui/app/ (the same screens as the server's)
  style.css                               operator_ui/mockups/style.css (the base style)
  data-15.js, data-50.js                  each recording's timeline, check and report, as scripts (file:// cannot fetch)
  rec15/, rec50/                          live.mp4, report.html, the CSV and report.json, copied unchanged
  player-manifest.json                    every file's size and SHA-256, the total, and the recordings' manifests

The build refuses a recording whose files do not match its manifest's SHA-256, a recording that is not a normal job,
a page file that names an outside address, and a total over TOTAL_LIMIT_MB.
"""
import hashlib
import json
import re
import shutil
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
UI = HERE.parent
TOTAL_LIMIT_MB = 20.0
PAGE_FILES = {"index.html": HERE / "index.html", "replay.js": HERE / "replay.js", "app.js": UI / "app" / "app.js",
              "app.css": UI / "app" / "app.css", "style.css": UI / "mockups" / "style.css"}
COPIED = ("live.mp4", "report.html", "report.json")              # plus the job's CSV
OUTSIDE = re.compile(r"""(?:https?:)?//[A-Za-z0-9.-]+\.[A-Za-z]{2,}|url\(\s*['"]?(?:https?:)?//""")


def sha256(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def fail(msg):
    sys.exit(f"build refused: {msg}")


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    recs, out = Path(sys.argv[1]).resolve(), Path(sys.argv[2]).resolve()
    if out.exists() and any(out.iterdir()):
        fail(f"{out} is not empty")
    out.mkdir(parents=True, exist_ok=True)
    for name, src in PAGE_FILES.items():
        text = src.read_text(encoding="utf-8")
        if OUTSIDE.search(text):
            fail(f"{src} names an outside address: {OUTSIDE.search(text).group(0)}")
        shutil.copyfile(src, out / name)
    rec_manifests = {}
    for size in ("15", "50"):
        d = recs / size
        man = json.loads((d / "manifest.json").read_text())
        if not man.get("normal"):
            fail(f"the {size} mL recording is not a normal job: {man.get('problems')}")
        for n, f in man["files"].items():
            if sha256(d / n) != f["sha256"]:
                fail(f"{d / n} does not match its manifest")
        csv = man["job"]["job_id"] + ".csv"
        (out / f"rec{size}").mkdir()
        for n in COPIED + (csv,):
            shutil.copyfile(d / n, out / f"rec{size}" / n)
        data = {"size": int(size), "timeline": json.loads((d / "timeline.json").read_text()),
                "check": json.loads((d / "check.json").read_text()),
                "report": json.loads((d / "report.json").read_text()),
                "recording": {k: man[k] for k in ("seed", "fps", "frames", "duration_s")}}
        (out / f"data-{size}.js").write_text(
            "window.TT_RECORDINGS = window.TT_RECORDINGS || {};\n"
            f"window.TT_RECORDINGS[\"{size}\"] = {json.dumps(data, separators=(',', ':'))};\n", encoding="utf-8")
        rec_manifests[size] = {"manifest_sha256": sha256(d / "manifest.json"),
                               "commit": man["run"]["commit"], "seed": man["seed"],
                               "job_id": man["job"]["job_id"]}
    files = sorted(p for p in out.rglob("*") if p.is_file())
    total = sum(p.stat().st_size for p in files)
    manifest = {"format": "tube-transfer-replay/1", "recordings": rec_manifests, "total_bytes": total,
                "files": {str(p.relative_to(out)): {"bytes": p.stat().st_size, "sha256": sha256(p)} for p in files}}
    (out / "player-manifest.json").write_text(json.dumps(manifest, indent=1))
    mb = total / 1e6
    print(f"replay built in {out}: {len(files)} files, {mb:.2f} MB")
    if mb > TOTAL_LIMIT_MB:
        fail(f"{mb:.2f} MB is over {TOTAL_LIMIT_MB} MB")


if __name__ == "__main__":
    main()
