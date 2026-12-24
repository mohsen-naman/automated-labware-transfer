"""Filter a `git fast-export` stream: take the old project name out of the published history.

Usage: git fast-export --export-marks=old.marks main | python tools/move_clean_history.py <email> <name> \
         | git fast-import --export-marks=new.marks

- Text blobs (UTF-8, no NUL byte) and commit messages: the replacements of tools/move_copy_runs.py (clean()).
  Binary blobs (videos, images, archives) pass unchanged.
- Files under DROP (the development notes) are removed from every commit.
- Author and committer: <name> <email> (the owner's public GitHub address).
Commit marks are kept, so old.marks and new.marks together give the old -> new commit map.
"""
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from move_copy_runs import clean  # noqa: E402

DROP = ("docs/tasks/", "docs/reviews/", "benchmark/protocols/")
PERSON = re.compile(rb"^(author|committer|tagger) (.*) <[^>]*> (\d+ [+-]\d{4})$")


def main():
    email, name = sys.argv[1].encode(), sys.argv[2].encode()
    inp, out = sys.stdin.buffer, sys.stdout.buffer
    kind = None                                   # the command the next data block belongs to
    while True:
        line = inp.readline()
        if not line:
            break
        if line.startswith(b"blob"):
            kind = "blob"
        elif line.startswith(b"commit "):
            kind = "commit"
        elif line.startswith(b"tag "):
            kind = "commit"
        m = PERSON.match(line.rstrip(b"\n"))
        if m:
            out.write(m.group(1) + b" " + name + b" <" + email + b"> " + m.group(3) + b"\n")
            continue
        if line.startswith(b"data "):
            n = int(line[5:])
            data = inp.read(n)
            if b"\0" not in data:
                try:
                    s = data.decode("utf-8")
                    data = clean(s)[0].encode("utf-8")
                except UnicodeDecodeError:
                    pass
            out.write(b"data %d\n" % len(data))
            out.write(data)
            continue
        if line.startswith((b"M ", b"D ")) and kind == "commit":
            path = line.rstrip(b"\n").split(b" ", 3)[-1] if line.startswith(b"M ") else line[2:].rstrip(b"\n")
            p = path.decode("utf-8", "replace").strip('"')
            if p.startswith(DROP):
                continue
        out.write(line)
    out.flush()


if __name__ == "__main__":
    main()
