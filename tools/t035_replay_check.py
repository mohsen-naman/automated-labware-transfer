"""T035 step 6 development check: the static replay of the operator interface (operator_ui/replay/, D76), driven in
headless Chrome with real taps, from file:// and from a static web folder.

  .venv/bin/python tools/t035_replay_check.py <player dir> <recordings dir> <out dir>

<player dir> is what operator_ui/replay/build.py wrote; <recordings dir> holds the recordings it was built from
(15/ and 50/, operator_ui/record.py). Two sessions, one Chrome each, one after the other:

  file   the player opened as file://<player dir>/index.html, window 1440 x 900: the 15 mL job, then the 50 mL job
  web    the player served by a plain static web server (Python's http.server with byte ranges, as a static
         host serves files; for this check only),
         window 390 x 844 (a phone): the 50 mL job, then the 15 mL job

Each job, as a visitor: choose the size, Check and start, the recorded check, Start, Speed x4 (first job), Pause,
Resume, the report, the printable report (a real tap: it opens in a new tab) and the CSV download (a real tap: the
file arrives in the session's download folder), then New job. Screenshots of every screen.

Checks (summary.json, pass or fail per session):
  fit          the 1280 x 800 screen scaled uniformly and centred in the window, nothing outside the window
  taps         every tap lands on its target (the element under the tap point)
  targets      every tap target at least 48 px high on the 1280 x 800 design
  job_screen   the size choice works; Tubes fixed to all, with the note "The demo moves all tubes."; no History
  check        the check screen shows the recording's check (the status equals check.json) and its Start button
  live         at samples during the run the video is in step with the replay's clock (within IN_STEP_S), the status
               shown is the recording's status at the video's time (within IN_STEP_S and the poll interval), the
               header clock shows the recorded clock, the video is 640 x 400 and plays
  speed        Speed x4 sets the video's rate to 4; the clock still shows the recorded times (live)
  pause        Pause stops the video at the next tube boundary of the recording (the first recorded boundary at or
               after the tap: the moment before a tube, where the real Pause takes effect), the screen shows the
               status recorded there and the Paused dialog; the video stays still while paused; Resume plays on
               from the boundary
  report       the report screen shows the recorded report (the status's report equals report.json, Moved N of N)
  downloads    the printable report and the CSV are the recording's files, byte for byte
  local        every resource the page loaded, and every script, style, picture and video it names, is inside the
               player folder (nothing from outside; Chrome lists no resource timing for file://, so the names count)
  words        no banned word and no code word on any screen, the printable report or the CSV
Plus, once: the player's total size (under 20 MB) and its manifest (every file's SHA-256).
"""
import base64
import hashlib
import http.server
import json
import re
import subprocess
import sys
import tempfile
import threading
import time
import urllib.request
from functools import partial
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import t035_browser as tb  # noqa: E402
import t035_common as tc  # noqa: E402

TOTAL_LIMIT_MB = 20.0
CHECKS = ("ran", "fit", "taps", "targets", "job_screen", "check", "live", "speed", "pause", "report", "downloads",
          "local", "words")
SESSIONS = {"file": {"window": (1440, 900), "jobs": (15, 50)}, "web": {"window": (390, 844), "jobs": (50, 15)}}
TOTAL = {15: 24, 50: 12}
IN_STEP_S = 0.5            # the video and the status in step within this much (the player resyncs at 0.3 s)


def sha(b):
    return hashlib.sha256(b).hexdigest()


def expand(timeline):
    """The full status at every timeline entry (each entry holds only the fields that changed)."""
    cur, out = {}, []
    for e in timeline["entries"]:
        cur = {**cur, **e["set"]}
        for k in e["set"].get("_drop", []):
            cur.pop(k, None)
        cur.pop("_drop", None)
        out.append(cur)
    return out, [e["t"] for e in timeline["entries"]], timeline["bounds"]


def plain(st):
    return {k: v for k, v in (st or {}).items() if k not in ("version", "question")}


class Quiet(http.server.SimpleHTTPRequestHandler):
    """A plain static web server, as a static host answers: whole files, and byte ranges (a video seeks by range)."""

    def log_message(self, *a):
        pass

    def send_head(self):
        rng = self.headers.get("Range")
        m = re.fullmatch(r"bytes=(\d*)-(\d*)", rng or "")
        path = Path(self.translate_path(self.path))
        if not m or not path.is_file():
            return super().send_head()
        size = path.stat().st_size
        a = int(m.group(1)) if m.group(1) else max(0, size - int(m.group(2) or 0))
        b = int(m.group(2)) if m.group(1) and m.group(2) else size - 1
        b = min(b, size - 1)
        if a > b:
            self.send_error(416)
            return None
        f = open(path, "rb")
        f.seek(a)
        self.send_response(206)
        self.send_header("Content-Type", self.guess_type(str(path)))
        self.send_header("Content-Range", f"bytes {a}-{b}/{size}")
        self.send_header("Content-Length", str(b - a + 1))
        self.send_header("Accept-Ranges", "bytes")
        self.end_headers()
        return _Limited(f, b - a + 1)


class QuietServer(http.server.ThreadingHTTPServer):
    def handle_error(self, request, client_address):        # the browser drops a video request it no longer needs
        if not isinstance(sys.exc_info()[1], (BrokenPipeError, ConnectionResetError)):
            super().handle_error(request, client_address)


class _Limited:
    """The byte range of an open file, for copyfile."""

    def __init__(self, f, n):
        self.f, self.n = f, n

    def read(self, k=-1):
        k = self.n if k < 0 else min(k, self.n)
        data = self.f.read(k)
        self.n -= len(data)
        return data

    def close(self):
        self.f.close()


class Replay:
    def __init__(self, name, player, recs, out):
        self.name, self.player, self.recs = name, Path(player), Path(recs)
        self.out = Path(out) / name
        self.out.mkdir(parents=True)
        self.win = SESSIONS[name]["window"]
        self.problems, self.shots, self.k, self.taps, self.notes = [], [], 0, 0, {}
        self.rec = {}
        for z in (15, 50):
            d = self.recs / str(z)
            man = json.loads((d / "manifest.json").read_text())
            tl = json.loads((d / "timeline.json").read_text())
            states, times, bounds = expand(tl)
            self.rec[z] = {"dir": d, "man": man, "tl": tl, "states": states, "times": times, "bounds": bounds,
                           "check": json.loads((d / "check.json").read_text()),
                           "report": json.loads((d / "report.json").read_text())}

    # ---- browser -------------------------------------------------------------------------------------------
    def start(self):
        if self.name == "web":
            handler = partial(Quiet, directory=str(self.player))
            self.httpd = QuietServer(("127.0.0.1", 0), handler)
            threading.Thread(target=self.httpd.serve_forever, daemon=True).start()
            self.base = f"http://127.0.0.1:{self.httpd.server_address[1]}/"
        else:
            self.httpd = None
            self.base = self.player.resolve().as_uri() + "/"
        cport = 9335 if self.name == "file" else 9336
        self.prof = tempfile.mkdtemp(prefix="t035replay")
        self.downloads = self.out / "downloads"
        self.downloads.mkdir()
        self.chrome = subprocess.Popen([tb.CHROME, "--headless=new", f"--remote-debugging-port={cport}",
                                        f"--user-data-dir={self.prof}", f"--window-size={self.win[0]},{self.win[1]}",
                                        "--hide-scrollbars", "--no-first-run", "--no-default-browser-check",
                                        "--disable-extensions", "--autoplay-policy=no-user-gesture-required",
                                        "about:blank"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self.cport = cport
        page = None
        for _ in range(100):
            try:
                tabs = json.load(urllib.request.urlopen(f"http://127.0.0.1:{cport}/json/list", timeout=2))
                page = [t for t in tabs if t.get("type") == "page"][0]
                break
            except Exception:  # noqa: BLE001  Chrome is starting
                time.sleep(0.3)
        self.page_id = page["id"]
        self.cdp = tb.CDP(page["webSocketDebuggerUrl"])
        self.cdp.send("Emulation.setDeviceMetricsOverride", width=self.win[0], height=self.win[1],
                      deviceScaleFactor=1, mobile=False)
        self.cdp.send("Browser.setDownloadBehavior", behavior="allow", downloadPath=str(self.downloads))
        self.cdp.send("Page.enable")
        self.cdp.send("Page.navigate", url=self.base + "index.html")
        self.wait(lambda: self.js("!!document.querySelector('[data-act=check_job]')"), 30, "the job screen")
        self.check_fit()

    def stop(self):
        if getattr(self, "chrome", None):
            self.chrome.terminate()
            try:
                self.chrome.wait(10)
            except subprocess.TimeoutExpired:
                self.chrome.kill()
        if getattr(self, "httpd", None):
            self.httpd.shutdown()

    def js(self, expr):
        return self.cdp.eval(expr)

    def bad(self, check, text):
        self.problems.append((check, text))

    def wait(self, cond, timeout, what):
        t0 = time.time()
        while time.time() - t0 < timeout:
            if cond():
                return True
            time.sleep(0.1)
        raise TimeoutError(f"{self.name}: waited {timeout} s for {what}")

    def words(self, text, where):
        hits = [w for w in tb.BANNED if re.search((re.escape(w) if " " in w else r"\b" + re.escape(w) + r"\b"), text,
                                                  re.I if (" " in w or w in ("With", "Without")) else 0)]
        codes = sorted(set(re.findall(r"\b\w+_\w+\b", text)))
        if hits or codes:
            self.bad("words", f"{where}: banned {hits}, code words {codes[:6]}")

    def check_fit(self):
        w, h = self.win
        g = self.js("""(function(){var e=document.getElementById('screen'),b=e.getBoundingClientRect();
            return {x:b.x,y:b.y,w:b.width,h:b.height,s:TT.scale(),sw:document.documentElement.scrollWidth,
            sh:document.documentElement.scrollHeight};})()""")
        s = min(w / 1280, h / 800)
        ok = (abs(g["s"] - s) < 1e-6 and abs(g["w"] - 1280 * s) < 0.6 and abs(g["h"] - 800 * s) < 0.6
              and abs(g["x"] - (w - g["w"]) / 2) <= 1 and abs(g["y"] - (h - g["h"]) / 2) <= 1
              and g["sw"] <= w and g["sh"] <= h)
        self.notes["fit"] = {**g, "ok": ok}
        if not ok:
            self.bad("fit", f"the screen does not fit the {w} x {h} window: {g}")

    def tap(self, sel):
        r = self.js(f"(function(){{var e=document.querySelector({json.dumps(sel)});if(!e)return null;"
                    f"var b=e.getBoundingClientRect(),x=b.x+b.width/2,y=b.y+b.height/2,"
                    f"h=document.elementFromPoint(x,y);return [x,y,e.disabled===true,!!h&&(h===e||e.contains(h))]}})()")
        if r is None:
            raise RuntimeError(f"{self.name}: nothing to tap at {sel}")
        x, y, disabled, hits = r
        if disabled or not (0 <= x <= self.win[0] and 0 <= y <= self.win[1]):
            raise RuntimeError(f"{self.name}: {sel} not tappable ({r})")
        if not hits:
            self.bad("taps", f"tap on {sel} at ({x:.0f}, {y:.0f}) lands on another element")
        for t in ("mousePressed", "mouseReleased"):
            self.cdp.send("Input.dispatchMouseEvent", type=t, x=x, y=y, button="left", clickCount=1)
        self.taps += 1
        time.sleep(0.2)

    def shot(self, label, settle=0.4):
        time.sleep(settle)
        self.k += 1
        p = self.out / f"{self.k:02d}-{label}.png"
        p.write_bytes(base64.b64decode(self.cdp.send("Page.captureScreenshot", format="png")["data"]))
        bad = self.js("""(function(){var out=[],k=TT.scale(),S=document.getElementById('screen').getBoundingClientRect();
            document.querySelectorAll('button,a.btn,.opt,input').forEach(function(e){
            var b=e.getBoundingClientRect();if(b.width===0)return;
            if(b.height/k<47.5||b.top<S.top-0.5||b.bottom>S.bottom+0.5||b.left<S.left-0.5||b.right>S.right+0.5)
            out.push('T '+(e.getAttribute('data-act')||e.className)+' '+Math.round(b.height/k)+'px');});
            var d=document.documentElement;if(d.scrollWidth>innerWidth||d.scrollHeight>innerHeight)out.push('F page larger than the window');
            return out;})()""")
        for x in bad:
            self.bad({"T": "targets", "F": "fit"}[x[0]], f"{p.name}: {x[2:]}")
        self.words(self.js("document.getElementById('screen').innerText"), p.name)
        if self.js("!!document.querySelector('[data-act=history]')"):
            self.bad("job_screen", f"{p.name}: the History button is shown")
        self.shots.append(str(p))

    def state(self):
        return self.js("(function(){var v=document.getElementById('camimg');v=v&&v.tagName==='VIDEO'?v:null;"
                       "return {st:TT.state(),vt:v?v.currentTime:null,vp:v?v.paused:null,rate:v?v.playbackRate:null,"
                       "vw:v?v.videoWidth:null,vh:v?v.videoHeight:null,dbg:TT_SOURCE.debug(),"
                       "clock:(document.querySelector('#head .clock')||{}).textContent,"
                       "text:document.getElementById('screen').innerText}})()")

    # ---- a job -------------------------------------------------------------------------------------------------
    def job(self, size, first):
        R = self.rec[size]
        self.wait(lambda: self.js("!!document.querySelector('[data-act=check_job]')"), 10, "the job screen")
        self.tap(f"[data-size='{size}']")
        txt = self.js("document.getElementById('screen').innerText")
        fixed = self.js("(function(){var o=document.querySelectorAll('[data-all]');return o.length===1&&"
                        "o[0].getAttribute('data-all')==='1'&&o[0].classList.contains('on')})()")
        if f"All {TOTAL[size]}" not in txt or "The demo moves all tubes." not in txt or not fixed:
            self.bad("job_screen", f"{size} mL: Tubes is not fixed to all {TOTAL[size]} with the demo's note")
        if self.js("TT.form.size") != size:
            self.bad("job_screen", f"the size choice did not take {size} mL")
        self.shot(f"job-{size}")
        self.tap("[data-act=check_job]")
        self.wait(lambda: (self.js("TT.state()") or {}).get("question") is not None, 15, "the recorded check")
        s = self.state()
        if plain(s["st"]) != plain(R["check"]) or s["st"]["question"]["check"] != R["check"]["question"]["check"]:
            self.bad("check", f"{size} mL: the check shown is not the recorded check")
        if "Ready to start" not in s["text"] or not self.js("!!document.querySelector('[data-act=start]')"):
            self.bad("check", f"{size} mL: the check screen does not offer Start")
        self.shot(f"check-{size}")
        self.tap("[data-act=start]")
        self.wait(lambda: self.js("!!document.querySelector('#camimg')"), 60, "the live view")
        self.wait(lambda: (self.state()["vw"] or 0) > 0, 20, "the video")
        s = self.state()
        if (s["vw"], s["vh"]) != (640, 400):
            self.bad("live", f"the video is {s['vw']} x {s['vh']}")
        self.shot(f"live-{size}", 0.8)
        if first:
            self.tap("[data-act=speed]")
            time.sleep(0.4)
            s = self.state()
            if s["rate"] != 4 or "×4" not in s["text"]:
                self.bad("speed", f"Speed x4: rate {s['rate']}")
            self.notes["speed"] = s["rate"]
        samples = []
        for _ in range(4):
            samples.append(self.sample(R))
            time.sleep(1.0)
        # Pause, at the next tube boundary
        s = self.state()
        t_tap = s["dbg"]["t"]
        self.tap("[data-act=pause]")
        self.wait(lambda: (self.js("TT.state()") or {}).get("state") == "paused", 40, "the pause")
        try:
            self.wait(lambda: abs((self.state()["vt"] or -9) - self.state()["dbg"]["boundary"]) < 0.05, 5, "the seek")
        except TimeoutError:
            pass
        s = self.state()
        exp = next((b for b in R["bounds"] if b["t"] >= t_tap - 0.05), None) or {}
        b = s["dbg"]["boundary"]
        rec_st = {**exp.get("status", {}), "state": "paused", "left": None}
        pause = {"tap_s": t_tap, "boundary_s": b, "expected_s": exp.get("t"), "before_tube": exp.get("line"),
                 "video_s": s["vt"], "done": s["st"]["progress"]["done"],
                 "recorded_done": exp.get("status", {}).get("progress", {}).get("done")}
        if b != exp.get("t") or abs((s["vt"] or 0) - b) > 0.05 or not s["vp"] or plain(s["st"]) != plain(rec_st):
            self.bad("pause", f"{size} mL: pause not at the next tube boundary or not the recorded status: {pause}")
        if "The robot is paused" not in s["text"]:
            self.bad("pause", f"{size} mL: no Paused dialog")
        self.shot(f"paused-{size}")
        time.sleep(1.5)
        if abs((self.state()["vt"] or 0) - b) > 0.05:
            self.bad("pause", f"{size} mL: the video moved while paused")
        self.tap("[data-act=resume]")
        time.sleep(1.0)
        s = self.state()
        if s["vp"] or s["vt"] <= b or s["st"]["state"] == "paused":
            self.bad("pause", f"{size} mL: Resume did not play on: {s['vt']} {s['vp']}")
        samples.append(self.sample(R))
        self.shot(f"resumed-{size}")
        self.notes[f"job_{size}"] = {"pause": pause, "samples": samples}
        dur = R["tl"]["duration_s"]
        self.wait(lambda: (self.js("TT.state()") or {}).get("phase") == "report", dur / 1 + 60, "the report")
        s = self.state()
        if s["st"].get("report") != R["report"]:
            self.bad("report", f"{size} mL: the report shown is not the recorded report")
        if not re.search(rf"Moved\s*{TOTAL[size]}\s*of\s*{TOTAL[size]}", s["text"], re.I):
            self.bad("report", f"{size} mL: the report screen does not read Moved {TOTAL[size]} of {TOTAL[size]}")
        self.shot(f"report-{size}")
        self.downloads_check(size, R)
        self.tap("[data-act=new]")

    def sample(self, R):
        """The status on the screen is the recording's status at the video's time (within the poll interval)."""
        s = self.state()
        vt, st = s["vt"], plain(s["st"])
        if s["dbg"]["mode"] != "run":
            return {"skipped": s["dbg"]["mode"]}
        if vt is None:
            self.bad("live", "the run shows no video")
            return {"video_s": None, "ok": False}
        rate = s["rate"] or 1
        lo, hi = vt - 0.1 * rate - IN_STEP_S - 0.2, vt + IN_STEP_S
        cands = [i for i, t in enumerate(R["times"]) if lo <= t <= hi]
        ok = any(plain(R["states"][i]) == st for i in cands)
        if not ok:
            self.bad("live", f"at video {vt:.2f} s the status shown is not the recording's (entries {cands[:3]}...)")
        if abs(s["dbg"]["t"] - vt) > IN_STEP_S:
            ok = False
            self.bad("live", f"the video ({vt:.2f} s) is not in step with the replay's clock ({s['dbg']['t']:.2f} s)")
        if st.get("clock") and st["clock"] not in (s["clock"] or ""):
            self.bad("live", f"the header clock {s['clock']} is not the recorded {st['clock']}")
        return {"video_s": round(vt, 2), "clock_s": round(s["dbg"]["t"], 2), "done": (st.get("progress") or {}).get("done"), "clock": s["clock"], "ok": ok}

    def downloads_check(self, size, R):
        d, job_id = R["dir"], R["man"]["job"]["job_id"]
        csv_name = f"{job_id}.csv"
        hrefs = self.js("(function(){var o={};document.querySelectorAll('#foot a[data-act]').forEach(function(a){"
                        "o[a.getAttribute('data-act')]=a.href});return o})()")
        # the printable report: a real tap opens it in a new tab
        before = {t["id"] for t in json.load(urllib.request.urlopen(f"http://127.0.0.1:{self.cport}/json/list"))}
        self.tap("[data-act=print]")
        tab = None
        for _ in range(50):
            tabs = json.load(urllib.request.urlopen(f"http://127.0.0.1:{self.cport}/json/list"))
            new = [t for t in tabs if t["id"] not in before and t.get("type") == "page"]
            if new:
                tab = new[0]
                break
            time.sleep(0.2)
        if tab is None:
            self.bad("downloads", f"{size} mL: the printable report did not open")
        else:
            c = tb.CDP(tab["webSocketDebuggerUrl"])
            c.send("Emulation.setDeviceMetricsOverride", width=self.win[0], height=self.win[1], deviceScaleFactor=1,
                   mobile=False)
            for _ in range(50):
                if c.eval("document.readyState") == "complete" and c.eval("location.href") != "about:blank":
                    break
                time.sleep(0.2)
            url, text = c.eval("location.href"), c.eval("document.body.innerText")
            self.k += 1
            p = self.out / f"{self.k:02d}-printable-{size}.png"
            p.write_bytes(base64.b64decode(c.send("Page.captureScreenshot", format="png")["data"]))
            self.shots.append(str(p))
            self.words(text, p.name)
            if not url.startswith(self.base) or not url.endswith(f"rec{size}/report.html"):
                self.bad("downloads", f"{size} mL: the printable report opened {url}")
            urllib.request.urlopen(f"http://127.0.0.1:{self.cport}/json/close/{tab['id']}")
        # the bytes behind the links: the recording's files
        for act, name in (("print", "report.html"), ("csv", csv_name), ("json", "report.json")):
            href = hrefs.get(act, "")
            if self.name == "web":
                with urllib.request.urlopen(href) as r:
                    got = r.read()
                    ctype = r.headers.get("Content-Type", "")
                want_type = {"print": "text/html", "csv": "text/csv", "json": "application/json"}[act]
                if want_type not in ctype:
                    self.bad("downloads", f"{name}: served as {ctype}")
            else:
                got = Path(urllib.request.url2pathname(href[len("file://"):])).read_bytes()
            if sha(got) != R["man"]["files"][name]["sha256"]:
                self.bad("downloads", f"{size} mL: {name} behind the link is not the recording's file")
        # the CSV: a real tap downloads it
        self.tap("[data-act=csv]")
        f = self.downloads / csv_name
        try:
            self.wait(f.exists, 15, "the CSV download")
            time.sleep(0.3)
            if sha(f.read_bytes()) != R["man"]["files"][csv_name]["sha256"]:
                self.bad("downloads", f"{size} mL: the downloaded CSV differs from the recording's")
            self.words(f.read_text(), f"{csv_name}")
        except TimeoutError:
            self.bad("downloads", f"{size} mL: the CSV did not download")

    def local(self):
        res = self.js("performance.getEntriesByType('resource').map(function(e){return e.name})"
                      ".concat([location.href]).concat(Array.prototype.map.call(document.querySelectorAll("
                      "'script[src],link[href],img[src],video[src],source[src],iframe[src]'),function(e){"
                      "return e.src||e.href}))")
        out = [u for u in res if not u.startswith(self.base)]
        if out:
            self.bad("local", f"loaded from outside the player folder: {out[:5]}")
        self.notes["resources"] = len(res)

    def run(self):
        try:
            self.start()
            for k, size in enumerate(SESSIONS[self.name]["jobs"]):
                self.job(size, k == 0)
            self.wait(lambda: self.js("!!document.querySelector('[data-act=check_job]')"), 10, "the job screen")
            self.local()
        except Exception as e:  # noqa: BLE001  a session that cannot go on is recorded as such
            self.bad("ran", f"{type(e).__name__}: {e}")
        finally:
            self.stop()
        res = {c: ("fail" if any(p[0] == c for p in self.problems) else "pass") for c in CHECKS}
        return {"window": list(self.win), "base": "file" if self.name == "file" else "static web folder",
                "checks": res, "problems": self.problems, "taps": self.taps, "screenshots": self.shots,
                "notes": self.notes}


def size_check(player):
    player = Path(player)
    files = [p for p in player.rglob("*") if p.is_file()]
    total = sum(p.stat().st_size for p in files)
    man = json.loads((player / "player-manifest.json").read_text())
    bad = [n for n, f in man["files"].items() if sha((player / n).read_bytes()) != f["sha256"]]
    extra = [str(p.relative_to(player)) for p in files
             if str(p.relative_to(player)) not in man["files"] and p.name != "player-manifest.json"]
    return {"total_bytes": total, "total_mb": round(total / 1e6, 2), "under_limit": total / 1e6 < TOTAL_LIMIT_MB,
            "manifest_ok": not bad and not extra, "mismatch": bad, "unlisted": extra,
            "by_file": {str(p.relative_to(player)): p.stat().st_size for p in sorted(files)}}


def main():
    args = sys.argv[1:]
    if len(args) != 3:
        sys.exit(__doc__)
    player, recs, out = (Path(a).resolve() for a in args)
    if out.exists() and any(out.iterdir()):
        sys.exit(f"{out} is not empty: use a new directory")
    out.mkdir(parents=True, exist_ok=True)
    t0 = time.time()
    summary = {"run": tc.run_record(None, False), "player": str(player), "recordings": str(recs),
               "size": size_check(player), "sessions": {}}
    for name in SESSIONS:
        r = Replay(name, player, recs, out).run()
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
    main()
