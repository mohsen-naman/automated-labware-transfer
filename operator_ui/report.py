"""Labware Transfer report files from the report JSON (docs/T035-design.md §3.3 to §3.5): the printable HTML page and
the spreadsheet (CSV). Both are made from the JSON and nothing else. Python standard library only."""
import csv
import datetime as dt
import html
import io
import json
import re
from pathlib import Path

RACK_NAMES = {"r15_src": "Source 15 mL", "r15_dst": "Destination 15 mL", "r15_aux": "Spare 15 mL",
              "r50_src": "Source 50 mL", "r50_dst": "Destination 50 mL", "r50_aux": "Spare 50 mL",
              # step 8 (D78): the item cell's holders (as operator_ui/runner.py)
              "c2_src": "Source vial rack", "c2_dst": "Destination vial rack",
              "b100_src": "Source 100 mL plate", "b100_dst": "Destination 100 mL plate",
              "b250_src": "Source 250 mL plate", "b250_dst": "Destination 250 mL plate"}
ROW_NAMED = ("c2_src", "c2_dst")      # SBS-format racks: letter = row (the second index), number = column
CSV_COLUMNS = ["Job", "Line", "Load", "Tube size (mL)", "From rack", "From slot", "To rack", "To slot",
               "Ended in rack", "Ended in slot", "Result", "Start (s)", "Time (s)", "Messages", "Notes",
               "Robot record"]
# Step 8: an item job's spreadsheet: the item type instead of the tube size, and the cell's look after each place
ITEM_CSV_COLUMNS = ["Job", "Line", "Load", "Item", "From rack", "From slot", "To rack", "To slot",
                    "Ended in rack", "Ended in slot", "Result", "Look after place", "Start (s)", "Time (s)", "Messages",
                    "Notes", "Robot record"]
LOOK_WORDS = {"seated": "seated", "not_seated": "not seated", "not_placed": "slot empty", "unclear": "not clear"}
ANSWER_WORDS = {"continue": "Continue", "stop": "Stop job", "skip": "Skip", "check_again": "Check again",
                "start_anyway": "Start anyway", "back": "Back", "tube_removed": "Tube removed", "resume": "Resume",
                "pause": "Pause", "start": "Start", None: "\u2013"}
GATE_WORDS = {"rack_moved": "rack moved", "pre_place": "destination check", "lower": "lowering", "tilt": "tilt",
              "release": "release", "wrong_tube": "wrong tube size", "source_empty": "source empty",
              "unclear": "not seen", "put_back": "put back", "carry_low": "low carry"}
RESULT_WORDS = {"moved": "moved", "not_moved": "not moved", "unconfirmed": "placed, not confirmed"}
LEVEL_WORDS = {"info": "Info", "notice": "Notice", "stop": "Stop", "attention": "Attention"}
REASON_WORDS = {"returned": "put back in its slot", "skipped": "source slot empty", "removed_by_operator":
                "taken out by the operator", "skipped_by_operator": "skipped by the operator", "not_attempted":
                "job stopped", "precheck": "left in place at start", "stopped": "job stopped here",
                "held": "still in the gripper", "on_table": "taken off the table by the operator"}


def rack_name(rack_id):
    return RACK_NAMES.get(rack_id, rack_id or "")


def outcome_words(outcome):
    """The robot's outcome record in plain words for the operator's files (the JSON keeps it as recorded)."""
    o = (outcome or "").replace("placed with correction", "placed, corrected")
    o = re.sub(r"\b(?:destination )?(r(?:15|50)_(?:src|dst|aux)) \[(\d+), (\d+)\]",
               lambda m: f"{rack_name(m.group(1))} {'ABCD'[int(m.group(2))]}{int(m.group(3)) + 1}", o)
    o = re.sub(r"\br(?:15|50)_(?:src|dst|aux)\b", lambda m: rack_name(m.group(0)), o)
    # step 8: the item cell's holders
    o = re.sub(r"\b(?:destination |target )?((?:c2|b100|b250)_(?:src|dst)) \[(\d+), (\d+)\]",
               lambda m: f"{rack_name(m.group(1))} {slot_words(m.group(1), int(m.group(2)), int(m.group(3)))}", o)
    o = re.sub(r"\b(?:c2|b100|b250)_(?:src|dst)\b", lambda m: rack_name(m.group(0)), o)
    for k, v in GATE_WORDS.items():
        o = re.sub(r"\b" + k + r"\b", v, o)
    return o.replace("_", " ")


def slot_words(rack, i, j):
    return f"{'ABCD'[j]}{i + 1}" if rack in ROW_NAMED else f"{'ABCD'[i]}{j + 1}"


def item_of(rep):
    """Step 8: an item job's type and words (report "item"), or None for a tube job."""
    return rep.get("item")


def look_after(t):
    """Step 8: the item cell's look after the place, from the tube row's attempts (the last one that looked)."""
    looks = [a.get("after_place") for a in t["attempts"] if a.get("after_place")]
    if not looks:
        return "\u2013"
    st = looks[-1]
    n = sum(x.get("looks") or 1 for x in looks)
    return LOOK_WORDS.get(st.get("state"), str(st.get("state")).replace("_", " ")) + (f" ({n} looks)" if n > 1 else "")


def words(text, it):
    """A tube text in the item's words (as runner.itemize)."""
    if not it or it.get("word") == "tube":
        return text
    for a, b in (("tubes", it["words"]), ("tube", it["word"]), ("racks", it["holder"] + "s"), ("rack", it["holder"])):
        text = re.sub(r"\b" + a + r"\b", b, text)
        text = re.sub(r"\b" + a.capitalize() + r"\b", b.capitalize(), text)
    return text


def check_name(name, it):
    """A check's name in the report's words (step 8: the item's holder and item words)."""
    n = name.replace("_", " ")
    if it and it.get("word") != "tube":
        n = words(n, it).replace("items to move", f"{it['words']} to move")
    return n


def answer_words(a):
    return ANSWER_WORDS.get(a, str(a).replace("_", " ").capitalize())


def operator_words(m):
    """The operator's answer to a message, as the printed report's Operator column shows it."""
    ans = answer_words(m.get("answer"))
    if m["level"] == "notice" and m.get("answer") == "continue":
        ans = "Seen"
    if m.get("answered_wall") and m["level"] in ("stop", "attention"):
        ans += f", {m['answered_wall']}"
    return ans


def clock_parts(rep):
    """Started, Finished, working and waiting time as the printed report shows them, in whole seconds that add up:
    Finished = Started + working + waiting (the JSON holds the exact values)."""
    s = rep["summary"]
    if not rep.get("started") or s.get("job_s") is None:
        return None
    start = dt.datetime.fromisoformat(rep["started"])
    total = int(round(s["job_s"]))
    work = min(total, int(round(s["working_s"])))
    return start, start + dt.timedelta(seconds=total), work, total - work


def csv_rows(rep):
    job = rep["job"]
    it = item_of(rep)
    if it:                                              # step 8: an item job
        for t in rep["tubes"]:
            fin = t.get("final") or {}
            yield dict(zip(ITEM_CSV_COLUMNS, [
                job["job_id"], t["line"], t["load"], it["label"], rack_name(t["from"]["rack"]), t["from"]["slot"],
                rack_name(t["to"]["rack"]), t["to"]["slot"], rack_name(fin.get("rack")), fin.get("slot", ""),
                RESULT_WORDS[t["result"]], look_after(t), f"{t['start_s']:.1f}", f"{t['cell_time_s']:.1f}",
                ", ".join(t["messages"]), t["note"],
                "; ".join(words(outcome_words(a["outcome"]), it) for a in t["attempts"])]))
        return
    for t in rep["tubes"]:
        fin = t.get("final") or {}
        yield dict(zip(CSV_COLUMNS, [
            job["job_id"], t["line"], t["load"], job["tube_size_ml"], rack_name(t["from"]["rack"]), t["from"]["slot"],
            rack_name(t["to"]["rack"]), t["to"]["slot"], rack_name(fin.get("rack")), fin.get("slot", ""),
            RESULT_WORDS[t["result"]], f"{t['start_s']:.1f}", f"{t['cell_time_s']:.1f}", ", ".join(t["messages"]),
            t["note"], "; ".join(outcome_words(a["outcome"]) for a in t["attempts"])]))


def to_csv(rep):
    buf = io.StringIO()
    w = csv.DictWriter(buf, fieldnames=ITEM_CSV_COLUMNS if item_of(rep) else CSV_COLUMNS, lineterminator="\r\n")
    w.writeheader()
    for r in csv_rows(rep):
        w.writerow(r)
    return "﻿" + buf.getvalue()


def fmt_time(s):
    s = int(round(s or 0))
    return f"{s // 60} min {s % 60:02d} s" if s >= 60 else f"{s} s"


CSS = """
@page { size: A4; margin: 14mm 14mm 16mm; @bottom-center { content: "JOBID \\00b7  page " counter(page) " of " counter(pages); font: 8pt -apple-system, "Segoe UI", Arial, sans-serif; color: #555; } }
* { box-sizing: border-box; }
body { margin: 0; font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, Arial, sans-serif; color: #111; font-size: 10pt; line-height: 1.35; }
h1 { font-size: 17pt; margin: 0; }
h2 { font-size: 10.5pt; margin: 14px 0 6px; text-transform: uppercase; letter-spacing: .06em; }
.top { display: flex; align-items: flex-end; justify-content: space-between; border-bottom: 2px solid #111; padding-bottom: 8px; }
.brand { font-weight: 700; font-size: 10pt; margin-bottom: 3px; }
.top .id { text-align: right; font-size: 9.5pt; }
.top .id b { font-size: 12pt; }
.info { display: grid; grid-template-columns: repeat(4, auto 1fr); gap: 3px 10px; margin: 10px 0 0; font-size: 9.5pt; }
.info dt { color: #555; white-space: nowrap; }
.info dd { margin: 0; font-weight: 600; white-space: nowrap; }
.sum { display: grid; grid-template-columns: repeat(6, 1fr); border: 1px solid #111; margin-top: 12px; }
.sum > div { padding: 6px 8px; border-left: 1px solid #999; }
.sum > div:first-child { border-left: 0; }
.sum .k { font-size: 8pt; text-transform: uppercase; letter-spacing: .05em; color: #444; }
.sum .v { font-size: 15pt; font-weight: 800; }
.sum .v small { font-size: 9pt; font-weight: 600; }
.sum .v.t { font-size: 12.5pt; padding-top: 3px; }
.pre { margin-top: 8px; font-size: 9.5pt; }
table { width: 100%; border-collapse: collapse; font-size: 9pt; }
th { text-align: left; font-size: 7.8pt; text-transform: uppercase; letter-spacing: .05em; border-bottom: 1.5px solid #111; padding: 3px 5px; }
td { padding: 2.6px 5px; border-bottom: .5px solid #bbb; vertical-align: top; }
td.nw, td.r { white-space: nowrap; }
td.r, th.r { text-align: right; }
tr.mark td { background: #f0f0f0; font-weight: 600; }
tr { break-inside: avoid; }
.lvl { font-weight: 800; white-space: nowrap; }
.sign { display: grid; grid-template-columns: 1fr 1fr 1fr; gap: 24px; margin-top: 22px; font-size: 9pt; color: #444; }
.sign div { border-top: 1px solid #111; padding-top: 3px; }
.foot { margin-top: 12px; font-size: 8pt; color: #555; }
@media screen { html { background: #6b747c; } .sheet { width: 210mm; min-height: 297mm; margin: 22px auto; background: #fff; padding: 14mm; box-shadow: 0 6px 24px rgba(0,0,0,.4); } }
@media print { .sheet { padding: 0; } }
"""


def to_html(rep):
    e = html.escape
    job, s = rep["job"], rep["summary"]
    by_id = {m["id"]: m for m in rep["messages"]}
    end_words = {"done": "Job done", "stopped": "Job stopped", "cancelled": "Job not started"}
    slots = "All" if job["tubes"] == "all" else f"{len(job['tubes'])} chosen"
    cp = clock_parts(rep)
    hms = (lambda x: x.strftime("%H:%M:%S"))
    it = item_of(rep)
    info = [("Item", it["label"]) if it else ("Tube size", f"{job['tube_size_ml']} mL"), ("From", rack_name(job["from_rack"])),
            ("To", rack_name(job["to_rack"])), ("Slots", f"{slots}, loads {job.get('loads', 1)}"),
            ("Started", hms(cp[0]) if cp else "\u2013"), ("Finished", hms(cp[1]) if cp else "\u2013"),
            ("Operator", job.get("operator") or "–"), ("Result", end_words.get(rep["end"], rep["end"] or ""))]
    out = ["<!DOCTYPE html>", '<html lang="en"><head><meta charset="utf-8">',
           f"<title>Labware Transfer · Job report {e(job['job_id'])}</title>",
           "<style>" + CSS.replace("JOBID", job["job_id"].replace('"', "")) + "</style></head><body><div class=sheet>",
           '<div class=top><div><div class=brand>Labware Transfer</div><h1>Job report</h1></div>',
           f"<div class=id><b>{e(job['job_id'])}</b><br>{e(rep.get('cell') or '')}<br>{e(job.get('created', '')[:10])}"
           "</div></div>", "<dl class=info>"]
    out += [f"<dt>{e(k)}</dt><dd>{e(str(v))}</dd>" for k, v in info]
    out.append("</dl><div class=sum>")
    tiles = [("Moved", f"{s['moved']}<small> of {s['planned']}</small>", ""), ("Not moved", str(s["not_moved"]), ""),
             ("Notices", str(s["notices"]), ""), ("Stops", str(s["stops"]), ""),
             ("Working time", fmt_time(cp[2]) if cp else "\u2013", " t"),
             ("Waited for operator", fmt_time(cp[3]) if cp else "\u2013", " t")]
    out += [f"<div><div class=k>{k}</div><div class=\"v{c}\">{v}</div></div>" for k, v, c in tiles]
    out.append("</div>")
    if s.get("unconfirmed"):
        out.append(f"<div class=pre><b>Placed, not confirmed by the camera:</b> {s['unconfirmed']}.</div>")
    for pc in rep.get("precheck", []):
        word = "passed" if pc["result"] == "pass" else "found something to fix"
        when = {"rest": "before start", "transfer": f"before line {pc.get('line')}"}.get(pc["phase"],
                                                                                    "from the look position")
        items = "; ".join(f"{check_name(x['name'], it)}: {x['detail']}" for x in pc["items"])
        extra = f" Started anyway; left in place: {', '.join(pc['started_anyway'])}." if pc.get("started_anyway") else ""
        out.append(f"<div class=pre><b>Check {when} {word}</b> at {e(pc['wall'])}: {e(items)}.{e(extra)}</div>")
    look_th = "<th>Look after place</th>" if it else ""
    out.append(f"<h2>Each {it['word'] if it else 'tube'}</h2><table><thead><tr><th>#</th><th>From</th><th>To</th>"
               f"<th>Ended in</th><th>Result</th>{look_th}"
               "<th class=r>Time</th><th>Message</th><th>Notes</th></tr></thead><tbody>")
    for t in rep["tubes"]:
        fin = t.get("final")
        ended = f"{rack_name(fin['rack']).replace(' 15 mL', '').replace(' 50 mL', '')} {fin['slot']}" if fin else "–"
        if it and fin:
            ended = f"{rack_name(fin['rack']).split(' ')[0]} {fin['slot']}"
        msgs = [by_id[i] for i in t["messages"] if i in by_id]
        mark = any(m["level"] in ("notice", "stop") for m in msgs) or t["result"] != "moved"
        res = RESULT_WORDS[t["result"]].capitalize()
        if t.get("reason"):
            res += f" ({REASON_WORDS.get(t['reason'], t['reason'])})"
        mtxt = ", ".join(m["id"] for m in msgs)
        out.append(f"<tr{' class=mark' if mark else ''}><td>{t['line']}</td><td>{e(t['from']['slot'])}</td>"
                   f"<td>{e(t['to']['slot'])}</td><td class=nw>{e(ended)}</td><td>{e(res)}</td>"
                   + (f"<td>{e(look_after(t))}</td>" if it else "") +
                   f"<td class=r>{t['cell_time_s']:.1f} s</td><td class=lvl>{e(mtxt)}</td><td>{e(t['note'])}</td></tr>")
    out.append("</tbody></table>")
    if rep["messages"]:
        out.append("<h2>Messages</h2><table><thead><tr><th>#</th><th>Time</th><th>Type</th><th>Where</th>"
                   "<th>What happened and what the robot did</th><th>Operator</th></tr></thead><tbody>")
        for m in rep["messages"]:
            where = f"{rack_name(m['where']['rack'])} {m['where']['slot']}" if m.get("where") else "–"
            ans = operator_words(m)
            out.append(f"<tr><td>{m['id']}</td><td class=nw>{e(m['wall'])}</td><td class=lvl>{LEVEL_WORDS[m['level']]}</td>"
                       f"<td class=nw>{e(where)}</td><td><b>{e(m['title'])}.</b> {e(m['robot_did'])}</td>"
                       f"<td>{e(str(ans))}</td></tr>")
        out.append("</tbody></table>")
    out.append("<div class=sign><div>Operator</div><div>Checked by</div><div>Date</div></div>")
    foot = ("Finished = Started + working time + time waited for the operator. The cell's clock "
            "stands still while it waits for the operator; the tube times are the robot's own working time for "
            "each tube. Result \u201cMoved\u201d: placed in its destination slot and seen seated by the camera. ")
    if it:
        foot = words(foot, it) + ("Look after place: the camera's look at each slot right after the place; a "
                                  f"{it['word']} not seen seated is picked up and placed again. ")
    out.append(f"<div class=foot>{foot}"
               f"Spreadsheet of this report: {e(job['job_id'])}.csv.</div></div></body></html>")
    return "\n".join(out)


def write_all(rep, out_dir):
    """report.json, report.html and <job_id>.csv in out_dir. Returns their paths."""
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    paths = {"json": out_dir / "report.json", "html": out_dir / "report.html",
             "csv": out_dir / f"{rep['job']['job_id']}.csv"}
    paths["json"].write_text(json.dumps(rep, indent=2, default=float))
    paths["html"].write_text(to_html(rep))
    paths["csv"].write_text(to_csv(rep), encoding="utf-8")
    return paths
