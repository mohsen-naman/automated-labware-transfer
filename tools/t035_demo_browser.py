"""T035 step 7b development check: the full interactive demo (operator_ui/demo/, D77) in headless Chrome, as a visitor,
every control tapped, from file:// and from a static web folder.

  .venv/bin/python tools/t035_demo_check.py browser <demo dir> <out dir>

Two sessions, one Chrome each, one after the other:

  file   file://<demo dir>/index.html, window 1440 x 900
           15 mL, Choose slots (6), 1 rack, the operator's name, Check and start, Back, Check and start, Start,
           Speed x4, Pause, Resume, Stop; the report, the printable report, the CSV; New job
           50 mL, all, 2 racks: Start, the rack swap, Continue, to the end; the report, the CSV; New job
  web    the folder served by a plain static web server (tools/t035_replay_check.py's, for this check only),
         window 390 x 844 (a phone)
           50 mL, Choose slots (4), 2 racks: Start, Speed x4, the rack swap, Stop; the report, the CSV; New job
           15 mL, all, 1 rack: Start, Speed x4, a drag on the 3D view; to the end; the report, the printable report

Checks (summary.json, pass or fail per session):
  ran, fit, taps, targets, words, local   as tools/t035_replay_check.py (words: every screen, the printable report and
                                          the CSV; local: nothing loaded from outside the folder)
  job_screen   every control of the Job screen works: both sizes, Choose slots and the slot taps, 1 or 2 racks, the
               operator's name (it reaches the job); no History
  check        the check screen shows the job's check (its items) with Start and Back; Back returns to the Job screen
  live         the 3D view is drawn (not blank) and the header clock is the job's clock
  view         a drag on the 3D view turns it
  pause        Pause stops the robot at the next tube boundary (the Paused dialog; the simulated time stands still);
               Resume goes on
  stop         Stop ends the job before the next tube (the report: Job stopped, the rest not moved)
  swap         2 racks: the swap dialog (Continue, Stop) after load 1, its small 3D view drawn; Continue goes on to
               load 2; Stop ends the job
  report       the report screen shows the job's report (Moved N of M as the engine's report)
  downloads    the CSV that arrives and the printable report are the engine's files for that report, byte for byte
  layout       (demo Layout, a demo with recorded layouts; owner, 17 Dec 2026) for every type (15, 50 mL tubes, cryovials,
               100, 250 mL bottles) the Layout screen lists exactly Standard layout, Random layout 1 and Random
               layout 2 (no refused example, no "Changed, not saved", no Save) with the line "On the real cell, you
               place the holders anywhere and the robot checks them."; each layout picked shows its own places and is
               checked for the type: "Checking" then the recorded answer (a pass), every recorded text on the screen
               word for word, Use for job only after a pass; a drag of a holder, a tap on a holder and on a spot move
               nothing; drawn layouts used for jobs with the standard layout's options (file: 15 mL on Random
               layout 1, 4 chosen slots, 2 racks; cryovials on Random layout 1, 3 chosen, 2 racks; 250 mL bottles on
               Random layout 2, all, 1 plate; web: 100 mL bottles on Random layout 1, all, 2 plates; 50 mL on Random
               layout 1 (T052j: the tubes keep one Random layout), 3 chosen, 1 rack; a development sample skips, and notes, a job its build has no library
               for, and may list fewer drawn layouts): every option on, the job runs from the layout's own library
               ("<type>@<slug>"), the 3D view draws that layout's scene and its holders stand on the layout's spots
               (within 10 mm), the swap with 2 loads; to the report, every chosen position moved in every load
"""
import json
import re
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import t035_common as tc  # noqa: E402
import t035_replay_check as rc  # noqa: E402

TOTAL_LIMIT_MB = 20.0
# A165: WCAG contrast of an element's text colour on the first opaque background at or above `bg`
CONTRAST_JS = ("(function () { function rgb(s) { var m = s.match(/[\\d.]+/g) || [0, 0, 0, 0];"
               " return m.map(Number).concat(m.length < 4 ? [1] : []); }"
               " function lum(c) { var a = c.slice(0, 3).map(function (v) { v /= 255;"
               " return v <= 0.03928 ? v / 12.92 : Math.pow((v + 0.055) / 1.055, 2.4); });"
               " return 0.2126 * a[0] + 0.7152 * a[1] + 0.0722 * a[2]; }"
               " function back(e) { while (e) { var c = rgb(getComputedStyle(e).backgroundColor);"
               " if (c[3] > 0.5) return c; e = e.parentElement; } return [255, 255, 255, 1]; }"
               " window.contrast = function (txt, bg) { var a = lum(rgb(getComputedStyle(txt).color)), b = lum(back(bg));"
               " return (Math.max(a, b) + 0.05) / (Math.min(a, b) + 0.05); }; })(), ")
# A165: every visible text on the screen against its first opaque background, in the light and the dark display
# (WCAG ratio; 3.0 needed, as the article's own scan; elements on a gradient or an image are skipped)
SCAN_JS = ("(function () { var out = [], seen = 0;"
           " Array.from(document.querySelectorAll('body *')).forEach(function (e) {"
           " if (!Array.from(e.childNodes).some(function (n) { return n.nodeType === 3 && n.textContent.trim(); })) return;"
           " var r = e.getBoundingClientRect(), cs = getComputedStyle(e);"
           " if (r.width < 1 || r.height < 1 || cs.visibility === 'hidden' || +cs.opacity === 0) return;"
           " var g = e, img = false; while (g) { var c = getComputedStyle(g);"
           " if (c.backgroundImage !== 'none') { img = true; break; }"
           " if ((c.backgroundColor.match(/[\\d.]+/g) || [0, 0, 0, 0]).length < 4 || +c.backgroundColor.match(/[\\d.]+/g)[3] > 0.5) break;"
           " g = g.parentElement; }"
           " if (img) return; seen++;"
           " var k = contrast(e, e); if (k < 3.0) out.push([Math.round(k * 100) / 100, e.className || e.tagName,"
           " e.textContent.trim().slice(0, 24)]); });"
           " out.sort(function (a, b) { return a[0] - b[0]; }); return {seen: seen, low: out.slice(0, 8)}; })()")
CHECKS = ("ran", "fit", "taps", "targets", "job_screen", "check", "live", "view", "pause", "stop", "swap", "report",
          "downloads", "local", "words", "items", "hook", "layout")      # hook: the article's ?item= and postMessage       # step 9: the item jobs (words, holders, the look after place)
TUBE_WORD = re.compile(r"\b[Tt]ubes?\b")
SESSIONS = {"file": (1440, 900), "web": (390, 844)}


class Visitor(rc.Replay):
    def __init__(self, name, demo, out):                 # noqa: D401  (no recordings: the page composes its jobs)
        self.name, self.player = name, Path(demo)
        self.out = Path(out) / name
        self.out.mkdir(parents=True)
        self.win = SESSIONS[name]
        self.problems, self.shots, self.k, self.taps, self.notes = [], [], 0, 0, {}

    def dbg(self):
        return self.js("TT_SOURCE.debug()")

    def until(self, expr, timeout, what):
        self.wait(lambda: self.js(expr), timeout, what)

    def painted(self, sel):
        """The canvas has a picture: its pixels are not all one colour."""
        return self.js(f"""(function(){{var c=document.querySelector({json.dumps(sel)});if(!c||!c.width)return false;
            var d=c.getContext('2d').getImageData(0,0,c.width,c.height).data,mn=255,mx=0;
            for(var i=0;i<d.length;i+=4*97){{var v=d[i]+d[i+1]+d[i+2];if(v<mn)mn=v;if(v>mx)mx=v;}}return mx-mn>60;}})()""")

    def type_name(self, name):
        self.tap("#operator")
        self.js("document.getElementById('operator').value=''")
        self.cdp.send("Input.insertText", text=name)

    HOOK = {"tube15": "15", "tube50": "50", "cryo2": "cryo2", "bottle100": "bottle100", "bottle250": "bottle250",
            "nonsense": "15", "": "15"}

    def item_hook(self):
        """The article's "Try it in the demo" buttons: ?item=... chooses that item on the Job screen (an unknown value
        keeps the default, 15 mL), and so does postMessage({item: ...}) from the holding page; then back to the plain
        page for the session's own steps."""
        if not self.has_items():
            return
        for v, want in self.HOOK.items():
            self.cdp.send("Page.navigate", url=self.base + "index.html" + (f"?item={v}" if v else ""))
            time.sleep(0.5)
            self.until("!!document.querySelector('[data-act=check_job]')", 30, f"the job screen for ?item={v}")
            on = self.js("(document.querySelector('.opt.on[data-size]')||{getAttribute:function(){return null}}).getAttribute('data-size')")
            if on != want:
                self.bad("hook", f"?item={v} chose {on!r}, not {want!r}")
        self.shot("hook-default", 0)
        for v, want in (("bottle100", "bottle100"), ("tube50", "50"), ("nonsense", "50")):
            self.js(f"window.postMessage({{item: {json.dumps(v)}}}, '*')")
            time.sleep(0.4)
            on = self.js("document.querySelector('.opt.on[data-size]').getAttribute('data-size')")
            if on != want:
                self.bad("hook", f"postMessage item {v} chose {on!r}, not {want!r}")
        self.cdp.send("Page.navigate", url=self.base + "index.html")
        time.sleep(0.5)
        self.until("!!document.querySelector('[data-act=check_job]')", 30, "the plain job screen")

    def has_layouts(self):
        return bool(self.js("!!(window.TT_DATA && window.TT_DATA.layouts && TT_SOURCE.layouts && TT_SOURCE.layouts())"))

    def list_tap(self, nm):
        """A saved layout in the list (it scrolls): scrolled into view as a visitor would, then tapped."""
        self.js(f"document.querySelector('[data-layname=' + {json.dumps(json.dumps(nm))} + ']').scrollIntoView({{block:'nearest'}})")
        time.sleep(0.2)
        self.tap(f"[data-layname={json.dumps(nm)}]")

    LAY_NAMES = ["Standard layout", "Random layout 1", "Random layout 2"]      # owner, 17 Dec 2026: every type
    LAY_REFUSED = ("Too close", "Out of reach", "Off the spots")              # not listed in the demo
    LAY_LINE = "On the real cell, you place the holders anywhere and the robot checks them."
    TYPES = (15, 50, "cryo2", "bottle100", "bottle250")

    def open_layout(self, size):
        self.tap(f"[data-size='{size}']")
        self.tap("[data-act=layout]")
        self.until("!!document.querySelector('.lay-list')", 20, "the Layout screen")

    def tiles(self):
        return self.js("Array.from(document.querySelectorAll('[data-holder]')).map(function(e){"
                       "return [e.getAttribute('data-holder'), e.style.left, e.style.top]})")

    def lay_check(self, nm, size):
        """Pick a listed layout, check it for the type: "Checking", then the recorded answer, word for word."""
        self.list_tap(nm)
        self.tap(f"[data-layfor='{size}']")
        self.tap("[data-act=laycheck]")
        self.until("!!document.querySelector('.lay-result.busy')", 5, f"Checking for {nm}")
        self.until("!!document.querySelector('.lay-result.pass, .lay-result.fail')", 15, f"the check of {nm}")
        got = self.js("document.querySelector('.lay-result').innerText")
        self.js("TT_SOURCE.status().then(function(s){window.__lc=s.layout_check});0")
        self.until("window.__lc!==undefined", 5, "the status")
        lc = self.js("window.__lc")
        self.js("window.__lc=undefined")
        if lc is None or lc.get("state") != "done":
            self.bad("layout", f"{size} {nm}: no recorded check in the status ({lc})")
            return None
        for t in [p_["text"] for p_ in (lc.get("problems") or [])]:
            if t not in got:
                self.bad("layout", f"{size} {nm}: the recorded text {t!r} is not on the screen")
        use_on = self.js("!document.querySelector('[data-act=layuse]').disabled")
        if use_on != (lc["result"] == "pass"):
            self.bad("layout", f"{size} {nm}: Use for job {'on' if use_on else 'off'} after a {lc['result']}")
        if lc["result"] != "pass":
            self.bad("layout", f"{size} {nm}: the recorded check is {lc['result']}, not pass")
        return lc

    def layout_walk(self, size):
        """Demo Layout (owner, 17 Dec 2026): for the type, the Layout screen lists exactly the Standard layout and
        Random layouts 1 and 2 (no refused example, no Save, the real-cell line); each picked layout is drawn and
        its recorded check passes; the holders cannot be dragged or moved by taps."""
        if not self.has_layouts():
            return
        self.open_layout(size)
        if self.js("!!document.getElementById('layname') || !!document.querySelector('[data-act=laysave]')"):
            self.bad("layout", f"{size}: the demo offers Save")
        listed = self.js("Array.from(document.querySelectorAll('[data-layname]')).map(function(e){return e.getAttribute('data-layname')})")
        # an official build: exactly the three; a development sample (build.py drops a drawn layout it has no
        # library for) may list fewer, in the same order
        want = self.lay_names(size) if self.official() else self.LAY_NAMES[:max(len(listed), 1)]
        if listed != want:
            self.bad("layout", f"{size}: the list is {listed}, not {want}")
        text = self.js("document.querySelector('#screen').innerText")
        if any(r in text for r in self.LAY_REFUSED) or "Changed, not saved" in text:
            self.bad("layout", f"{size}: a refused example or a changed layout is listed")
        if self.LAY_LINE not in text:
            self.bad("layout", f"{size}: the line {self.LAY_LINE!r} is not on the Layout screen")
        cell = "tubes" if isinstance(size, int) else "items"
        if cell == "items" and TUBE_WORD.search(text):
            self.bad("words", f"{size}: tube words on the item Layout screen: {TUBE_WORD.findall(text)[:3]}")
        self.notes.setdefault("layout_lists", {})[str(size)] = listed
        if str(size) in ("15", "cryo2"):           # one contrast scan per cell
            self.scan(f"layout-{cell}", "layout")
        seen = set()
        for nm in listed:
            self.lay_check(nm, size)
            placed = tuple(sorted(map(tuple, self.tiles())))
            if placed in seen:
                self.bad("layout", f"{size} {nm}: the table shows the same places as another layout")
            seen.add(placed)
            self.words(self.js("document.querySelector('#screen').innerText"), f"Layout screen, {size}, {nm}")
            self.shot(f"layout-{size}-" + re.sub(r"[^a-z0-9]+", "-", nm.lower())[:30])
        # the holders stay: a drag of a tile across the table, then a tap on a tile and on a spot
        before, chk = self.tiles(), self.js("document.querySelector('.lay-result').className")
        h = before[0][0]
        b = self.js(f"(function(){{var r=document.querySelector('[data-holder={h}]').getBoundingClientRect();"
                    f"return [r.x+r.width/2,r.y+r.height/2]}})()")
        for t, dx in (("mousePressed", 0), ("mouseMoved", 40), ("mouseMoved", 90), ("mouseReleased", 90)):
            self.cdp.send("Input.dispatchMouseEvent", type=t, x=b[0] + dx, y=b[1] + dx / 2, button="left", clickCount=1)
            time.sleep(0.05)
        time.sleep(0.3)
        self.tap(f"[data-holder='{h}']")
        if self.js("!!document.querySelector('.tile.picked, .spot.can, .tile.dragging')"):
            self.bad("layout", f"{size}: a tap on a holder chose it for a move")
        spot = self.js("(function(){var s=document.querySelector('.spot');return s?s.getAttribute('data-spot'):null})()")
        if spot:
            self.js(f"document.querySelector('[data-spot={json.dumps(spot)}]').click()")
            time.sleep(0.2)
        if self.tiles() != before or self.js("document.querySelector('.lay-result').className") != chk:
            self.bad("layout", f"{size}: the holders moved or the check was lost ({before} -> {self.tiles()})")
        listed2 = self.js("Array.from(document.querySelectorAll('[data-layname]')).map(function(e){return e.getAttribute('data-layname')})")
        if listed2 != listed:
            self.bad("layout", f"{size}: the list changed after a drag: {listed2}")
        self.tap("[data-act=tojob]")
        self.until("!!document.querySelector('[data-act=check_job]')", 10, "the Job screen")

    def lay_names(self, size):
        """The layouts an official build lists for the type: the Standard layout and its cell's Random layouts, as
        the manifest records them (T052j, owner 19 Dec: tubes keep one Random layout, items two)."""
        cell = "tubes" if isinstance(size, int) else "items"
        man = json.loads((self.player / "demo-manifest.json").read_text())
        rec = [r for r in (man.get("layouts") or []) if r["cell"] == cell]
        return ["Standard layout"] + (rec[0]["names"] if rec else [])

    def official(self):
        try:
            return bool(json.loads((self.player / "demo-manifest.json").read_text())["run"].get("official"))
        except (OSError, ValueError, KeyError):
            return True

    def layout_job(self, size, nm, slots, loads):
        """A drawn layout used for the job (owner, 17 Dec 2026): the Job screen offers every option of the standard
        layout (Choose slots, 2 racks); the job (the given slots and loads) runs from the layout's own library
        ("<type>@<slug>"), the 3D view draws that layout's scene and its holders stand on the layout's spots (within
        10 mm); with 2 loads the swap, Continue; to the report, every chosen position moved in every load."""
        if not self.has_layouts():
            return
        self.open_layout(size)
        self.js("TT_SOURCE.get('/api/layouts').then(function(d){window.__lay=d});0")
        self.until("!!window.__lay", 10, "the layouts")
        cell = "tubes" if isinstance(size, int) else "items"
        places = self.js(f"""(function(){{var d=window.__lay.saved.filter(function(x){{return x.name==={json.dumps(nm)}
            &&x.cell==={json.dumps(cell)}}})[0];return d?d.holders:null}})()""")
        have = self.js(f"""(function(){{var d=window.__lay.saved.filter(function(x){{return x.name==={json.dumps(nm)}
            &&x.cell==={json.dumps(cell)}}})[0];return !!(d&&d.slug&&window.TT_DATA[{json.dumps(str(size))}+'@'+d.slug])}})()""")
        if places is None or not have:
            if self.official():
                self.bad("layout", f"{size}: no saved layout {nm!r} with a library")
            else:                                   # a development sample: not recorded for this type
                self.notes.setdefault("layout_jobs_skipped", []).append(f"{size} {nm}")
            self.tap("[data-act=tojob]")
            self.until("!!document.querySelector('[data-act=check_job]')", 10, "the Job screen")
            return
        lc = self.lay_check(nm, size)
        if not lc or lc["result"] != "pass":
            return
        self.tap("[data-act=layuse]")
        self.until("!!document.querySelector('[data-act=check_job]')", 10, "the Job screen with the layout")
        btn_text = self.js("document.querySelector('[data-act=layout]').innerText")
        if nm not in btn_text:
            self.bad("layout", f"the Layout button shows {btn_text!r}, not {nm!r}")
        self.job_screen(size, slots, loads, None)      # every control on (job_screen fails an option that is off)
        if self.js("!!document.querySelector('.lay-hint')"):
            self.bad("layout", f"the job screen with a drawn layout ({size}) still limits the job")
        if nm not in self.js("document.querySelector('[data-act=layout]').innerText"):
            self.bad("layout", f"the Layout button lost {nm!r} after the job's options")
        self.shot(f"job-with-layout-{size}")
        self.check_screen(back_first=False)
        key = self.js("TT_VIEW.key()")
        if "@" not in key or not key.startswith(str(size) + "@"):
            self.bad("layout", f"the 3D view draws {key!r}, not the layout's scene")
        racks = self.js("TT_VIEW.racks ? TT_VIEW.racks() : null")
        if racks:
            spots = {s_["id"]: s_["xy"] for s_ in self.js("window.__lay.spots")}
            for h, sid in places.items():
                if isinstance(sid, str) and sid in spots and h in racks:
                    d = ((racks[h][0] - spots[sid][0]) ** 2 + (racks[h][1] - spots[sid][1]) ** 2) ** 0.5
                    if d > 0.010:
                        self.bad("layout", f"{h} drawn {d * 1000:.1f} mm from its spot {sid}")
        else:
            self.bad("layout", "the 3D view gives no holder poses")
        self.live_check()
        self.speed4()
        if loads == 2:
            self.swap("continue")
        self.until("TT_SOURCE.debug().phase==='report'", 900, "the layout job's report")
        rep = self.js("TT_SOURCE.job().report()")
        per_load = len(slots) if slots != "all" else None
        if (rep["summary"]["moved"] != rep["summary"]["planned"] or rep["end"] != "done"
                or (per_load is not None and rep["summary"]["planned"] != per_load * loads)):
            self.bad("layout", f"the layout job: {rep['end']}, moved {rep['summary']['moved']} of "
                               f"{rep['summary']['planned']} (chosen {slots}, {loads} loads)")
        self.report(printable=False)
        self.notes.setdefault("layout_jobs", []).append({"layout": nm, "type": str(size), "key": key, "slots": slots,
                                                         "loads": loads, "moved": rep["summary"]["moved"]})
        # back to the Standard layout for the session's later jobs of this cell
        self.open_layout(size)
        self.list_tap("Standard layout")
        self.tap("[data-act=layuse]")
        self.until("!!document.querySelector('[data-act=check_job]')", 10, "the Job screen")

    def has_items(self):
        return bool(self.js("!!(window.TT_DATA && window.TT_DATA.cryo2)"))

    def scan(self, screen, check):
        """A165: the contrast scan of the screen now shown, light and dark; `check` names the check a low text fails."""
        for scheme in ("light", "dark"):
            self.cdp.send("Emulation.setEmulatedMedia", features=[{"name": "prefers-color-scheme", "value": scheme}])
            r = self.js(CONTRAST_JS + SCAN_JS)
            self.notes.setdefault("contrast_scan", []).append({"screen": screen, "scheme": scheme, "texts": r["seen"],
                                                               "low": r["low"]})
            if r["low"]:
                self.bad(check, f"{screen}, {scheme} display: text below contrast 3.0: {r['low'][:3]}")
        self.cdp.send("Emulation.setEmulatedMedia", features=[])

    def job_screen(self, size, slots, loads, operator):
        self.tap(f"[data-size='{size}']")
        offs = self.js("Array.from(document.querySelectorAll('.opt.off')).map(function(e){return e.textContent})")
        if offs:
            self.bad("job_screen", f"controls not available: {offs}")
        if self.js("document.getElementById('operator').disabled"):
            self.bad("job_screen", "the operator's name cannot be typed")
        if slots != "all":
            self.tap("[data-all='0']")
            for s in slots:
                self.tap(f".pick [data-slot='{s}']")
        else:
            self.tap("[data-all='1']")
        self.tap(f"[data-loads='{loads}']")
        if operator:
            self.type_name(operator)
        self.shot(f"job-{size}")
        self.scan("job", "job_screen")

    def item_live(self):
        """Step 9: an item job's Run screen shows the cell's look after the place, at the recorded moment."""
        self.until("!!(TT_SOURCE.job() && TT_SOURCE.job().activity)", 120, "the look after the place")
        try:                                              # the screen draws it on its next frame
            self.until("((document.querySelector('#activity')||{}).innerText||'').indexOf(TT_SOURCE.job().activity.text)>=0",
                       5, "the look after the place on the screen")
        except Exception:  # noqa: BLE001  reported below
            pass
        text = self.js("(document.querySelector('#activity')||{}).innerText||''")
        want = self.js("TT_SOURCE.job().activity.text")
        if not text or want not in text:
            self.bad("items", f"the Run screen shows {text!r}, the job's line is {want!r}")
        screen = self.js("document.querySelector('#screen').innerText")      # the footer too
        if TUBE_WORD.search(screen):
            self.bad("items", f"the word tube on the Run screen: {TUBE_WORD.findall(screen)[:3]}")
        self.shot("live-look-after-place")

    def check_screen(self, back_first):
        self.tap("[data-act=check_job]")
        self.until("!!document.querySelector('#foot [data-act=start]')", 20, "the check's Start")
        n_items = self.js("document.querySelectorAll('ul.checks li').length")
        job_items = self.js("TT_SOURCE.job().prechecks[0].items.length")
        if n_items != job_items or not self.js("!!document.querySelector('#foot [data-act=back]')"):
            self.bad("check", f"the check screen shows {n_items} items, the job's check {job_items}; Back shown "
                              f"{self.js('!!document.querySelector(\"#foot [data-act=back]\")')}")
        self.shot("check")
        self.scan("check", "check")
        if back_first:
            self.tap("#foot [data-act=back]")
            self.until("!!document.querySelector('[data-act=check_job]')", 10, "the Job screen after Back")
            if self.dbg()["phase"] != "idle":
                self.bad("check", "Back did not return to the Job screen")
            self.tap("[data-act=check_job]")
            self.until("!!document.querySelector('#foot [data-act=start]')", 20, "the check's Start")
        self.tap("#foot [data-act=start]")
        self.until("!!document.querySelector('canvas#camimg')", 30, "the Run screen")

    def live_check(self):
        time.sleep(1.0)
        if not self.painted("canvas#camimg"):
            self.bad("live", "the 3D view is blank")
        clk = self.js("[document.querySelector('#head .clock').textContent, TT_SOURCE.job().clock()]")
        if clk[0] != clk[1] and clk[0] and clk[1] and abs(int(clk[0][-2:]) - int(clk[1][-2:])) > 1:
            self.bad("live", f"the header clock {clk[0]} is not the job's {clk[1]}")
        self.shot("live")
        self.scan("live", "live")

    def speed4(self):
        if self.dbg()["speed"] != 4:                     # the speed stays as the visitor left it
            self.tap("[data-act=speed]")
        if self.dbg()["speed"] != 4:
            self.bad("live", "Speed x4 did not take")

    def pause_resume(self):
        self.until("TT_SOURCE.job().tubes.filter(function(t){return t.end}).length>=1", 60, "a tube done")
        self.tap("[data-act=pause]")
        self.until("TT_SOURCE.debug().question==='paused'", 60, "the Paused dialog")
        time.sleep(0.5)
        s0 = self.dbg()["sim"]
        dlg = self.js("!!document.querySelector('.dialog[data-kind=paused] [data-act=resume]') && "
                      "!!document.querySelector('.dialog[data-kind=paused] [data-act=stop]')")
        self.shot("paused")
        self.scan("paused", "pause")
        for scheme in ("light", "dark"):                   # A165: the dialog readable in both displays
            self.cdp.send("Emulation.setEmulatedMedia", features=[{"name": "prefers-color-scheme", "value": scheme}])
            c = self.js(CONTRAST_JS + "Array.from(document.querySelectorAll('.dialog[data-kind=paused] p, "
                        ".dialog[data-kind=paused] .dialog-body, .dialog[data-kind=paused] h2')).map(function (e) {"
                        " return contrast(e, e); }).reduce(function (a, b) { return Math.min(a, b); }, 99)")
            self.notes.setdefault("dialog_contrast", []).append({"scheme": scheme, "min": round(c, 2)})
            if c < 4.5:
                self.bad("pause", f"the Paused dialog's text has contrast {c:.2f} in the {scheme} display (4.5 needed)")
        self.cdp.send("Emulation.setEmulatedMedia", features=[])
        if self.js("!!TT_SOURCE.job().order.item"):          # step 9: the item's words in the dialog
            txt = self.js("document.querySelector('#screen').innerText")
            if TUBE_WORD.search(txt):
                self.bad("items", f"the word tube with the Paused dialog: {TUBE_WORD.findall(txt)[:3]}")
        time.sleep(1.0)
        s1 = self.dbg()["sim"]
        last = self.js("(function(){var j=TT_SOURCE.job(),b=j.marks.filter(function(m){return m.kind==='boundary'});"
                       "return [b.length?b[b.length-1].sim:null,j.sim];})()")
        if not dlg or abs(s1 - s0) > 1e-9 or abs(last[0] - last[1]) > 1e-9:
            self.bad("pause", f"dialog {dlg}, simulated time {s0} -> {s1}, at the boundary {last}")
        self.tap(".dialog [data-act=resume]")
        time.sleep(1.0)
        if self.dbg()["sim"] <= s1:
            self.bad("pause", "Resume did not go on")

    def stop_now(self):
        n0 = self.js("TT_SOURCE.job().tubes.filter(function(t){return t.end}).length")
        self.tap("[data-act=stopjob]")
        self.until("TT_SOURCE.debug().phase==='report'", 90, "the report after Stop")
        rep = self.js("TT_SOURCE.job().report()")
        planned, moved = rep["summary"]["planned"], rep["summary"]["moved"]
        if rep["end"] != "stopped" or moved >= planned or moved < n0:
            self.bad("stop", f"end {rep['end']}, moved {moved} of {planned} (done before Stop {n0})")

    def swap(self, answer):
        self.until("TT_SOURCE.debug().question==='swap'", 240, "the swap dialog")
        time.sleep(0.8)
        ok = self.js("!!document.querySelector('.dialog[data-kind=swap] [data-act=continue]') && "
                     "!!document.querySelector('.dialog[data-kind=swap] [data-act=stop]')")
        if not ok or not self.painted(".dialog .minicam canvas"):
            self.bad("swap", f"buttons shown {ok}; small view drawn {self.painted('.dialog .minicam canvas')}")
        self.shot("swap")
        self.tap(f".dialog [data-act={answer}]")
        if answer == "continue":
            self.until("TT_SOURCE.job().loads.length===2", 30, "load 2")
        else:
            self.until("TT_SOURCE.debug().phase==='report'", 30, "the report after Stop at the swap")
            if self.js("TT_SOURCE.job().report().end") != "stopped":
                self.bad("swap", "Stop at the swap did not end the job")

    def drag(self):
        a0 = self.js("TT_VIEW.state().azimuth")
        b = self.js("(function(){var r=document.getElementById('camimg').getBoundingClientRect();return [r.x+r.width/2,r.y+r.height/2]})()")
        for t, dx in (("mousePressed", 0), ("mouseMoved", 30), ("mouseMoved", 60), ("mouseReleased", 60)):
            self.cdp.send("Input.dispatchMouseEvent", type=t, x=b[0] + dx, y=b[1], button="left", clickCount=1)
            time.sleep(0.05)
        a1 = self.js("TT_VIEW.state().azimuth")
        if abs(a1 - a0) < 5:
            self.bad("view", f"a drag did not turn the view ({a0} -> {a1})")
        time.sleep(0.3)
        self.shot("view-turned")
        self.js("TT_VIEW.resetView()")

    def report(self, printable, operator=None):
        self.until("TT_SOURCE.debug().phase==='report'", 300, "the report")
        self.until("!!document.querySelector('[data-act=csv]')", 10, "the report screen")
        rep = self.js("TT_SOURCE.job().report()")
        s = rep["summary"]
        shown = self.js("document.querySelector('.tiles .tile .big').textContent")
        if shown.replace(" ", "") != f"{s['moved']}of{s['planned']}":
            self.bad("report", f"the screen shows Moved {shown}, the report {s['moved']} of {s['planned']}")
        # A165: the summary tiles must sit in one row, apart, above the table (a Layout-screen rule once stacked them)
        boxes = self.js("Array.from(document.querySelectorAll('.tiles .tile')).map(function (e) {"
                        " var r = e.getBoundingClientRect(); return [r.left, r.top, r.right, r.bottom]; })")
        tbl = self.js("(function () { var t = document.querySelector('#main table');"
                      " return t ? t.getBoundingClientRect().top : null; })()")
        lefts = sorted(round(b[0]) for b in boxes)
        if (len(boxes) < 2 or len(set(lefts)) != len(boxes)
                or any(b2[0] < b1[2] - 1 for b1, b2 in zip(sorted(boxes), sorted(boxes)[1:]))
                or (tbl is not None and max(b[3] for b in boxes) > tbl + 1)):
            self.bad("report", f"the summary tiles overlap or cover the table: {[[round(x) for x in b] for b in boxes]}, table top {tbl}")
        # A165: the tiles' numbers readable in the light and the dark display (the page's frame follows a dark scheme)
        for scheme in ("light", "dark"):
            self.cdp.send("Emulation.setEmulatedMedia", features=[{"name": "prefers-color-scheme", "value": scheme}])
            worst = self.js(CONTRAST_JS + "(Array.from(document.querySelectorAll('.tiles .tile')).map(function (t) {"
                            " var b = t.querySelector('.big'); return b ? contrast(b, t) : 99; })"
                            ".concat(Array.from(document.querySelectorAll('.dialog')).map(function (d) {"
                            " return contrast(d, d); })).reduce(function (a, b) { return Math.min(a, b); }, 99))")
            self.notes.setdefault("report_contrast", []).append({"scheme": scheme, "min": round(worst, 2)})
            if worst < 4.5:
                self.bad("report", f"the report's tile numbers have contrast {worst:.2f} in the {scheme} display (4.5 needed)")
        self.cdp.send("Emulation.setEmulatedMedia", features=[])
        if operator is not None and rep["job"]["operator"] != operator:
            self.bad("job_screen", f"the operator's name {rep['job']['operator']!r} is not {operator!r}")
        kind = rep["job"].get("item") or rep["job"]["tube_size_ml"]
        self.shot(f"report-{kind}")
        self.scan("report", "report")
        if rep["job"].get("item"):            # step 9: the item's words everywhere, the look after each place
            if not rep.get("item") or any(a.get("after_place") is None for t in rep["tubes"] for a in t["attempts"]):
                self.bad("items", "the report has no item or an attempt without the look after the place")
            screen = self.js("document.querySelector('#main').innerText")
            if "look after place" not in screen.lower():
                self.bad("items", "the report screen has no Look after place column")
            if TUBE_WORD.search(screen):
                self.bad("items", f"the word tube on the report screen: {TUBE_WORD.findall(screen)[:3]}")
        job_id = rep["job"]["job_id"]
        self.tap("[data-act=csv]")
        f = self.downloads / f"{job_id}.csv"
        t0 = time.time()
        while not f.exists() and time.time() - t0 < 15:
            time.sleep(0.2)
        want = self.js("TT_ENGINE.toCSV(TT_SOURCE.job().report())")
        if not f.exists() or f.read_bytes() != want.encode("utf-8"):
            self.bad("downloads", f"the CSV {f.name} {'differs' if f.exists() else 'did not arrive'}")
        else:
            self.words(f.read_text(encoding="utf-8"), f.name)
            if rep["job"].get("item") and TUBE_WORD.search(f.read_text(encoding="utf-8")):
                self.bad("items", f"the word tube in {f.name}")
        if printable:
            href = self.js("document.querySelector('[data-act=print]').href")
            got = self.fetch_text(href)
            want = self.js("TT_ENGINE.toHTML(TT_SOURCE.job().report(), window.TT_REPORT_CSS)")
            if got != want:
                self.bad("downloads", "the printable report differs from the engine's")
            text = self.js(f"(function(){{var d=new DOMParser().parseFromString({json.dumps(got)},'text/html');"
                           f"return d.body.innerText||d.body.textContent}})()")
            self.words(text, "printable report")
            if rep["job"].get("item") and TUBE_WORD.search(text):
                self.bad("items", "the word tube in the printable report")
            self.tap("[data-act=print]")                   # a real tap: the page opens it in a new tab
            time.sleep(0.8)
            self.cdp.send("Page.bringToFront")             # back to the demo's tab
        self.tap("[data-act=new]")
        self.until("!!document.querySelector('[data-act=check_job]')", 10, "the Job screen after New job")

    def fetch_text(self, href):
        self.js(f"window.__t=null;fetch({json.dumps(href)}).then(function(r){{return r.text()}}).then(function(t){{window.__t=t}})")
        self.until("window.__t!==null", 10, "the printable report")
        return self.js("window.__t")

    def local(self):
        res = self.js("""(function(){var out=[];performance.getEntriesByType('resource').forEach(function(e){out.push(e.name)});
            document.querySelectorAll('script[src],link[href],img[src],video[src],a[href]').forEach(function(e){out.push(e.src||e.href)});
            return out;})()""")
        bad = [u for u in res if not (u.startswith(self.base) or u.startswith("blob:") or u.endswith("#"))]
        self.notes["resources"] = len(res)
        if bad:
            self.bad("local", f"outside the folder: {bad[:5]}")

    def start(self):
        """A164: the demo must start without the browser's DecompressionStream (a busy browser stalled it at
        "Starting the cell"); the page is loaded again with that API removed before any of its scripts run."""
        super().start()
        self.cdp.send("Page.addScriptToEvaluateOnNewDocument",
                      source="try { delete window.DecompressionStream; } catch (e) {} window.DecompressionStream = undefined;")
        self.cdp.send("Page.navigate", url=self.base + "index.html")
        time.sleep(0.3)
        self.wait(lambda: self.js("!!document.querySelector('[data-act=check_job]')"), 30,
                  "the job screen without DecompressionStream")
        if self.js("typeof window.DecompressionStream") != "undefined":
            self.bad("ran", "DecompressionStream could not be removed for the start check")
        self.notes["started_without_stream"] = True

    def run(self):
        try:
            self.start()
            self.item_hook()
            if self.name == "file":
                self.job_screen(15, ["A1", "A2", "B3", "B5", "C2", "D4"], 1, "Ana")
                self.check_screen(back_first=True)
                self.live_check()
                self.speed4()
                self.pause_resume()
                self.stop_now()
                self.report(printable=True, operator="Ana")
                self.job_screen(50, "all", 2, None)
                self.check_screen(back_first=False)
                self.speed4()
                self.swap("continue")
                self.live_check()
                self.report(printable=False)
                if self.has_items():                  # step 9: the item types
                    self.job_screen("cryo2", ["A1", "A3", "C2", "C5"], 1, "Ana")
                    self.check_screen(back_first=False)
                    self.live_check()
                    self.item_live()
                    self.pause_resume()
                    self.speed4()
                    self.report(printable=True, operator="Ana")
                    self.job_screen("bottle250", "all", 2, None)
                    self.check_screen(back_first=False)
                    self.speed4()
                    self.swap("continue")
                    self.report(printable=False)
                    for z in self.TYPES:                  # demo Layout: every type's three layouts
                        self.layout_walk(z)
                    self.layout_job(15, "Random layout 1", ["A1", "B3", "C2", "D4"], 2)
                    self.layout_job("cryo2", "Random layout 1", ["A2", "A5", "C3"], 2)
                    self.layout_job("bottle250", "Random layout 2", "all", 1)
            else:
                self.job_screen(50, ["A2", "B1", "B4", "C3"], 2, "Ben")
                self.check_screen(back_first=False)
                self.speed4()
                self.swap("stop")
                self.report(printable=False, operator="Ben")
                self.job_screen(15, "all", 1, None)
                self.check_screen(back_first=False)
                self.live_check()
                self.speed4()
                self.drag()
                self.report(printable=True)
                if self.has_items():                  # step 9: the item types
                    self.job_screen("bottle100", "all", 1, "Ben")
                    self.check_screen(back_first=False)
                    self.item_live()
                    self.stop_now()
                    self.report(printable=True, operator="Ben")
                    for z in self.TYPES:                  # demo Layout: every type's three layouts
                        self.layout_walk(z)
                    self.layout_job("bottle100", "Random layout 1", "all", 2)
                    self.layout_job(50, "Random layout 1", ["A2", "B1", "C3"], 1)   # T052j: tubes have one
            self.local()
        except Exception as e:  # noqa: BLE001  a session that cannot go on is recorded as such
            self.bad("ran", f"{type(e).__name__}: {e}")
            try:
                self.shot("stopped-here", 0)
            except Exception:  # noqa: BLE001
                pass
        finally:
            self.stop()
        res = {c: ("fail" if any(p[0] == c for p in self.problems) else "pass") for c in CHECKS}
        return {"window": list(self.win), "base": "file" if self.name == "file" else "static web folder",
                "checks": res, "problems": self.problems, "taps": self.taps, "screenshots": self.shots, "notes": self.notes}


def size_check(demo):
    demo = Path(demo)
    files = [p for p in demo.rglob("*") if p.is_file()]
    total = sum(p.stat().st_size for p in files)
    man = json.loads((demo / "demo-manifest.json").read_text())
    bad = [n for n, f in man["files"].items() if rc.sha((demo / n).read_bytes()) != f["sha256"]]
    extra = [str(p.relative_to(demo)) for p in files if str(p.relative_to(demo)) not in man["files"]
             and p.name != "demo-manifest.json"]
    return {"total_bytes": total, "total_mb": round(total / 1e6, 2), "under_limit": total / 1e6 < TOTAL_LIMIT_MB,
            "manifest_ok": not bad and not extra, "mismatch": bad, "unlisted": extra,
            "by_file": {str(p.relative_to(demo)): p.stat().st_size for p in sorted(files)}}


def main(args):
    if len(args) != 2:
        sys.exit(__doc__)
    demo, out = (Path(a).resolve() for a in args)
    if out.exists() and any(out.iterdir()):
        sys.exit(f"{out} is not empty: use a new directory")
    out.mkdir(parents=True, exist_ok=True)
    t0 = time.time()
    summary = {"run": tc.run_record(None, False), "demo": str(demo), "size": size_check(demo), "sessions": {}}
    for name in SESSIONS:
        r = Visitor(name, demo, out).run()
        summary["sessions"][name] = r
        print(f"{name}: " + " ".join(f"{c} {v}" for c, v in r["checks"].items()), flush=True)
        for p in r["problems"]:
            print("   ", p, flush=True)
    summary["wall_s_indicative"] = round(time.time() - t0, 1)
    ok = summary["size"]["under_limit"] and summary["size"]["manifest_ok"] and all(
        v == "pass" for s in summary["sessions"].values() for v in s["checks"].values())
    summary["all_pass"] = ok
    (out / "summary.json").write_text(json.dumps(summary, indent=1))
    print(f"size {summary['size']['total_mb']} MB (limit {TOTAL_LIMIT_MB}), manifest "
          f"{'ok' if summary['size']['manifest_ok'] else 'MISMATCH'}; all pass: {ok}")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main(sys.argv[1:])
