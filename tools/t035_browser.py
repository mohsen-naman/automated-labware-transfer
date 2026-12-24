"""T035 steps 3 and 4 development check: a scripted browser session (headless Chrome) per scenario, driving the
operator interface (operator_ui/server.py) as an operator would, with screenshots.

  .venv/bin/python tools/t035_browser.py <out dir> [--only S1,S4] [--compare <t035_check out dir>]
                                           [--seed-base N] [--official]

For each scenario the tool starts the server in development mode (--scenario: the scenario's development seed and
the simulated person's scripted changes to the cell, tools/t035_check.py) and a headless Chrome window of the
scenario's size (WINDOWS: 1280 x 800, 1920 x 1080, 2560 x 1440 and a narrow 1000 x 700; the app scales its 1280 x 800
screen to fit), then taps through the screens with real mouse events at the buttons' places on the scaled screen: the
job (size, slots, loads), the check before start, Start, the live screen and its full-screen view, a message in full,
every message (Pause and Resume, the notice's Seen, Tube removed, Area clear, Continue, Stop job, the rack swap), the
report, the three downloads, the History screen and the job's report opened from it, and the printable page. All
sessions write to one reports folder, each with its own server process, so the History of a later session lists the
jobs of the earlier ones (the history survives a restart). One scenario at a time: the server and Chrome (Chrome runs
its own helper processes).

Checks: the screen is scaled uniformly, centred, and at exactly 1280 x 800 has no transform; every tap lands on its
target (the element under the tap point is the target); every tap target on every screenshot is at least 48 px high
on the 1280 x 800 design (its height on the window divided by the scale) and inside the screen; every dialog fits the
screen without scrolling; a dialog that waits for the operator shows the live picture; the time left reads "About N
min left" and "Finish about HH:MM" while the robot runs and a dash while it is paused; the downloads answer 200 with the
right type and the report's size; with --compare, the robot's outcomes, actions, placements and cycle times of the
session equal those of tools/t035_check.py's run of the same scenario (same seed, same scripted changes): the screens
add nothing to what the robot does; no banned word and no code word on any screen, the printable report or the CSV.
At tube 1, before the first tube is done, the time left must use the size's nominal time per tube.

Seed base: as tools/t035_check.py (--seed-base, --official; the server gets it as --seed). summary.json records the
command, the commit, whether the tree was dirty, the seed base, the --compare directory and per session every check
(CHECKS) with pass or fail; tools/t035_criteria.py reads it.
"""
import base64
import json
import os
import re
import socket
import struct
import subprocess
import sys
import tempfile
import time
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import t035_common as tc  # noqa: E402

SEED_BASE, OFFICIAL = tc.DEV_SEED_BASE, False      # set by --seed-base and --official
NOMINAL_CYCLE_S = {15: 5.3, 50: 6.5}               # as operator_ui/server.py: the estimate before the first tube
BANNED = ("\x4dAS", "Supervisor", "With", "Without", "checks off", "full system", "Blender",
          "Tube Transfer")                    # step 8b (D80): the brand is Labware Transfer
# The checks of every session (summary.json): pass or fail, and the problems
CHECKS = ("ran", "fit", "taps", "targets", "dialogs_fit", "dialog_live", "time_left", "big_view", "message_in_full",
          "history", "downloads", "same_as_check", "words")
REQUIRED = {"S1": ("big_view", "time_left_paused"), "S2": ("big_view", "history_from_job"), "S3": ("message_in_full",),
            "S4": ("big_view", "message_in_full", "dialog_live"), "S5": ("dialog_live",), "S6": ("dialog_live",),
            "S6b": ("dialog_live",)}                  # what each session must have shown
PY = sys.executable
CHROME = "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome"
SCENARIOS = ("S1", "S2", "S3", "S4", "S5", "S6", "S6b")
JOBS = {   # what the scripted operator chooses on the job screen (as tools/t035_check.py ORDERS)
    "S1": {"size": 15, "slots": None, "loads": 1}, "S2": {"size": 50, "slots": None, "loads": 1},
    "S3": {"size": 15, "slots": [f"{r}{c}" for r in "AB" for c in range(1, 7)], "loads": 1},
    "S4": {"size": 15, "slots": ["A1", "A2", "A3", "A4", "A5", "A6", "B1", "B2"], "loads": 1},
    "S5": {"size": 15, "slots": ["A1", "A2", "A3", "A4", "A5", "A6", "B1", "B2"], "loads": 1},
    "S6": {"size": 50, "slots": None, "loads": 2}, "S6b": {"size": 50, "slots": None, "loads": 2},
}
WINDOWS = {"S1": (1280, 800), "S2": (1920, 1080), "S3": (2560, 1440), "S4": (1000, 700), "S5": (1280, 800),
           "S6": (1920, 1080), "S6b": (1280, 800)}
DIALOG_LIVE = ("held", "area_clear", "stop", "swap", "attention")      # the dialogs that show the live picture


# ---- a minimal Chrome DevTools Protocol client (standard library only) ------------------------------------------

class CDP:
    def __init__(self, ws_url):
        host, rest = ws_url[len("ws://"):].split("/", 1)
        h, p = host.split(":")
        self.sock = socket.create_connection((h, int(p)), timeout=60)
        key = base64.b64encode(os.urandom(16)).decode()
        req = (f"GET /{rest} HTTP/1.1\r\nHost: {host}\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
               f"Sec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n\r\n")
        self.sock.sendall(req.encode())
        resp = b""
        while b"\r\n\r\n" not in resp:
            resp += self.sock.recv(4096)
        if b" 101 " not in resp.split(b"\r\n")[0]:
            raise RuntimeError(resp[:200])
        self.buf = resp.split(b"\r\n\r\n", 1)[1]
        self.n = 0

    def _recv_exact(self, n):
        while len(self.buf) < n:
            chunk = self.sock.recv(1 << 20)
            if not chunk:
                raise ConnectionError("closed")
            self.buf += chunk
        out, self.buf = self.buf[:n], self.buf[n:]
        return out

    def _frame(self):
        b0, b1 = self._recv_exact(2)
        ln = b1 & 0x7F
        if ln == 126:
            ln = struct.unpack(">H", self._recv_exact(2))[0]
        elif ln == 127:
            ln = struct.unpack(">Q", self._recv_exact(8))[0]
        if b1 & 0x80:
            mask = self._recv_exact(4)
            data = bytes(c ^ mask[i % 4] for i, c in enumerate(self._recv_exact(ln)))
        else:
            data = self._recv_exact(ln)
        return b0 & 0x80, b0 & 0x0F, data

    def _message(self):
        parts = []
        while True:
            fin, op, data = self._frame()
            if op == 9:                                    # ping
                continue
            parts.append(data)
            if fin:
                return b"".join(parts)

    def send(self, method, **params):
        self.n += 1
        payload = json.dumps({"id": self.n, "method": method, "params": params}).encode()
        hdr = bytearray([0x81])
        ln = len(payload)
        if ln < 126:
            hdr.append(0x80 | ln)
        elif ln < 65536:
            hdr += bytes([0x80 | 126]) + struct.pack(">H", ln)
        else:
            hdr += bytes([0x80 | 127]) + struct.pack(">Q", ln)
        mask = os.urandom(4)
        self.sock.sendall(bytes(hdr) + mask + bytes(c ^ mask[i % 4] for i, c in enumerate(payload)))
        while True:
            msg = json.loads(self._message())
            if msg.get("id") == self.n:
                if "error" in msg:
                    raise RuntimeError(msg["error"])
                return msg.get("result", {})

    def eval(self, expr):
        r = self.send("Runtime.evaluate", expression=expr, returnByValue=True, awaitPromise=True)
        if "exceptionDetails" in r:
            raise RuntimeError(r["exceptionDetails"])
        return r["result"].get("value")


class Session:
    def __init__(self, name, out, port, compare=None):
        self.name, self.out, self.port, self.compare = name, Path(out) / name, port, compare
        self.reports = Path(out) / "reports"                  # one folder for every session (the history)
        self.out.mkdir(parents=True, exist_ok=True)
        self.shots, self.problems, self.k = [], [], 0
        self.done = set()                                 # what the session showed (REQUIRED)
        self.base = f"http://127.0.0.1:{port}"
        self.win = WINDOWS[name]
        self.taps, self.notes = 0, {}

    def start(self):
        self.srv = subprocess.Popen([PY, str(ROOT / "operator_ui" / "server.py"), "--port", str(self.port), "--reports",
                                     str(self.reports), "--scenario", self.name, "--seed", str(SEED_BASE)],
                                    stdout=open(self.out / "server.log", "w"), stderr=subprocess.STDOUT)
        cport = self.port + 1000
        self.prof = tempfile.mkdtemp(prefix="t035chrome")
        self.chrome = subprocess.Popen([CHROME, "--headless=new", f"--remote-debugging-port={cport}",
                                        f"--user-data-dir={self.prof}", f"--window-size={self.win[0]},{self.win[1]}", "--hide-scrollbars",
                                        "--no-first-run", "--no-default-browser-check", "--disable-extensions",
                                        "about:blank"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        for _ in range(100):
            try:
                tabs = json.load(urllib.request.urlopen(f"http://127.0.0.1:{cport}/json/list", timeout=2))
                page = [t for t in tabs if t.get("type") == "page"][0]
                break
            except Exception:  # noqa: BLE001  Chrome is starting
                time.sleep(0.3)
        self.cdp = CDP(page["webSocketDebuggerUrl"])
        self.cdp.send("Emulation.setDeviceMetricsOverride", width=self.win[0], height=self.win[1], deviceScaleFactor=1,
                      mobile=False)
        self.cdp.send("Page.enable")
        self.wait(lambda: self.status().get("phase") == "idle", 180, "the cell is ready")
        self.cdp.send("Page.navigate", url=self.base + "/")
        self.wait(lambda: self.cdp.eval("!!document.querySelector('[data-act=check_job]')"), 30, "the job screen")
        self.check_fit()

    def bad(self, check, text):
        self.problems.append((check, text))

    def words(self, text, where):
        """No banned word ("with" and "without" in any case) and no code word (a word with an underscore)."""
        hits = [w for w in BANNED if re.search((re.escape(w) if " " in w else r"\b" + re.escape(w) + r"\b"), text,
                                               re.I if (" " in w or w in ("With", "Without")) else 0)]
        codes = sorted(set(re.findall(r"\b\w+_\w+\b", text)))
        if hits or codes:
            self.bad("words", f"{where}: banned {hits}, code words {codes[:6]}")

    def check_fit(self):
        """The 1280 x 800 screen scaled uniformly to the window, centred; no transform at exactly 1280 x 800."""
        w, h = self.win
        g = self.cdp.eval("""(function(){var e=document.getElementById('screen'),b=e.getBoundingClientRect();
            return {x:b.x,y:b.y,w:b.width,h:b.height,t:getComputedStyle(e).transform,s:TT.scale(),
            iw:innerWidth,ih:innerHeight,sw:document.documentElement.scrollWidth,sh:document.documentElement.scrollHeight};})()""")
        s = min(w / 1280, h / 800)
        ok = (abs(g["s"] - s) < 1e-6 and abs(g["w"] - 1280 * s) < 0.6 and abs(g["h"] - 800 * s) < 0.6
              and abs(g["x"] - (w - g["w"]) / 2) <= 1 and abs(g["y"] - (h - g["h"]) / 2) <= 1
              and g["sw"] <= w and g["sh"] <= h and (g["t"] == "none") == ((w, h) == (1280, 800)))
        self.scale = g["s"]
        self.notes["fit"] = {**g, "ok": ok}
        if not ok:
            self.bad("fit", f"the screen does not fit the {w} x {h} window: {g}")

    def stop(self):
        for p in (getattr(self, "chrome", None), getattr(self, "srv", None)):
            if p is not None:
                p.terminate()
                try:
                    p.wait(10)
                except subprocess.TimeoutExpired:
                    p.kill()

    def status(self):
        try:
            return json.load(urllib.request.urlopen(self.base + "/api/status", timeout=5))
        except Exception:  # noqa: BLE001  the server is starting
            return {}

    def wait(self, cond, timeout, what):
        t0 = time.time()
        while time.time() - t0 < timeout:
            if cond():
                return True
            time.sleep(0.25)
        raise TimeoutError(f"{self.name}: waited {timeout} s for {what}")

    def tap(self, sel, at=None):
        """A real mouse tap at the middle of the element (or at `at`, fractions of its box), on the scaled screen.
        The element under the tap point must be the target or inside it: the tap lands where the operator aims."""
        fx, fy = at or (0.5, 0.5)
        r = self.cdp.eval(f"(function(){{var e=document.querySelector({json.dumps(sel)});if(!e)return null;"
                          f"var b=e.getBoundingClientRect(),x=b.x+b.width*{fx},y=b.y+b.height*{fy},"
                          f"h=document.elementFromPoint(x,y);return [x,y,b.width,b.height,e.disabled===true,"
                          f"!!h&&(h===e||e.contains(h))]}})()")
        if r is None:
            raise RuntimeError(f"{self.name}: nothing to tap at {sel}")
        x, y, w, h, disabled, hits = r
        if not (0 <= x <= self.win[0] and 0 <= y <= self.win[1]) or disabled:
            raise RuntimeError(f"{self.name}: {sel} not tappable ({r})")
        if not hits:
            self.bad("taps", f"tap on {sel} at ({x:.0f}, {y:.0f}) lands on another element")
        for t in ("mousePressed", "mouseReleased"):
            self.cdp.send("Input.dispatchMouseEvent", type=t, x=x, y=y, button="left", clickCount=1)
        self.taps += 1
        time.sleep(0.15)

    def shot(self, label):
        time.sleep(0.6)                                   # the page's next poll and frame
        self.k += 1
        p = self.out / f"{self.k:02d}-{label}.png"
        data = self.cdp.send("Page.captureScreenshot", format="png")["data"]
        p.write_bytes(base64.b64decode(data))
        bad = self.cdp.eval("""(function(){var out=[],k=TT.scale(),S=document.getElementById('screen').getBoundingClientRect();
            document.querySelectorAll('button,a.btn,.opt,.pick .slot,input,.cam.tap,.feed .item,tr[data-past]').forEach(function(e){
            var b=e.getBoundingClientRect();if(b.width===0)return;
            if(b.height/k<47.5||b.top<S.top-0.5||b.bottom>S.bottom+0.5||b.left<S.left-0.5||b.right>S.right+0.5)
            out.push('T '+(e.getAttribute('data-act')||e.className)+' '+Math.round(b.height/k)+'px at '+Math.round((b.top-S.top)/k));});
            document.querySelectorAll('.dialog').forEach(function(e){var b=e.getBoundingClientRect();
            if(b.bottom>S.bottom+0.5||b.top<S.top-0.5||e.scrollHeight>e.clientHeight+1)
            out.push('D dialog '+e.getAttribute('data-kind')+' does not fit: bottom '+Math.round((b.bottom-S.top)/k)+
            ', content '+e.scrollHeight+' in '+e.clientHeight);});
            var d=document.documentElement;if(d.scrollWidth>innerWidth||d.scrollHeight>innerHeight)out.push('F page larger than the window');
            return out;})()""")
        for x in bad:
            self.bad({"T": "targets", "D": "dialogs_fit", "F": "fit"}[x[0]], f"{p.name}: {x[2:]}")
        self.words(self.js("document.getElementById('screen').innerText"), p.name)
        self.shots.append(str(p))

    def js(self, expr):
        return self.cdp.eval(expr)

    def has(self, sel):
        return self.js(f"!!document.querySelector({json.dumps(sel)})")

    def time_left(self):
        return self.js("(function(){var e=document.getElementById('timeleft');return e?e.textContent:null})()")

    def nominal_estimate(self):
        """At tube 1, before the first tube is done: the time left from the size's nominal time per tube."""
        self.shot("live-tube-1")
        g = self.js("(function(){var e=document.getElementById('timeleft'),S=TT.state();"
                    "return {text:e?e.textContent:null,left:S&&S.left,done:S&&S.progress&&S.progress.done}})()")
        L, size = g.get("left") or {}, JOBS[self.name]["size"]
        self.notes["time_left_nominal"] = g
        if g.get("done") != 0:
            self.bad("time_left", f"tube 1 was already done when the screen was taken: {g}")
        elif not (L.get("from") == "nominal" and L.get("mean_s") == NOMINAL_CYCLE_S[size]
                  and re.search(rf"About {L.get('min')} min left.*Finish about {L.get('finish')}", g.get("text") or "")):
            self.bad("time_left", f"at tube 1 the time left is not the nominal estimate: {g}")
        self.done.add("time_left_nominal")

    def big_view(self, close_by):
        """Open the live view full screen, wait for the large frame, close it by `close_by` (button or picture)."""
        self.tap("[data-act=bigview]")
        self.wait(lambda: self.js("(function(){var i=document.querySelector('#bigview img');"
                                  "return !!i&&!document.getElementById('bigview').hidden&&i.naturalWidth===1152})()"),
                  20, "the full-screen live view")
        self.shot("live-full-screen")
        self.tap("#bigview [data-act=closeview]" if close_by == "button" else "#bigview img")
        self.wait(lambda: self.js("document.getElementById('bigview').hidden"), 10, "the full-screen view to close")
        self.notes["big_view"] = f"opened, large frame 1152 x 720, closed by the {close_by}"
        self.done.add("big_view")

    def message_detail(self):
        """Tap the newest message in the list; it opens in full; Close returns."""
        mid = self.js("(function(){var e=document.querySelector('.feed .item');return e?e.getAttribute('data-msg'):null})()")
        self.tap(".feed .item")
        self.wait(lambda: self.has("[data-kind=detail]"), 10, "the message in full")
        txt = self.js("document.querySelector('[data-kind=detail]').innerText")
        need = ["TIME", "TYPE", "WHAT HAPPENED", "WHAT THE ROBOT DID", "OPERATOR'S ANSWER"]
        miss = [k for k in need if k not in txt.upper()]
        if miss:
            self.bad("message_in_full", f"message {mid} in full lacks {miss}")
        one_line = self.js("Array.prototype.every.call(document.querySelectorAll('.feed .item'),function(e){"
                           "return e.getBoundingClientRect().height/TT.scale()<60})")
        if not one_line:
            self.bad("message_in_full", "the message list is not one line per message")
        self.shot("message-in-full")
        self.tap(".dialog [data-act=closemsg]")
        self.wait(lambda: not self.has("[data-kind=detail]"), 10, "the message to close")
        self.notes["message_in_full"] = {"id": mid, "text": txt}
        self.done.add("message_in_full")

    def history(self, from_job=False):
        """The History screen and a past job's report from it, with its downloads."""
        if from_job:
            self.tap("#foot [data-act=history]")
        else:
            self.tap("#head [data-act=history]")
        self.wait(lambda: self.has("tr[data-past]") or self.has(".empty-note"), 20, "the history")
        rows = self.js("Array.prototype.map.call(document.querySelectorAll('tr[data-past]'),function(r){"
                       "return Array.prototype.map.call(r.cells,function(c){return c.textContent.trim()}).slice(0,7)})")
        self.shot("history-from-job" if from_job else "history")
        self.notes.setdefault("history", []).append(rows)
        if from_job:
            self.done.add("history_from_job")
            self.tap("[data-act=tojob]")
            self.wait(lambda: self.has("[data-act=check_job]"), 10, "the job screen")
            return rows
        mine = f"J-UI-{self.name}"
        if not rows or rows[0][0] != mine:
            self.bad("history", f"the history does not list {mine} first: {rows[:2]}")
        self.tap(f"tr[data-past='{mine}']")
        self.wait(lambda: self.has("[data-act=tohistory]") and self.has("[data-act=print]"), 20, "the past job's report")
        self.shot("history-report")
        self.downloads("history_downloads")
        self.tap("[data-act=tohistory]")
        self.wait(lambda: self.has("tr[data-past]"), 20, "the history")
        self.tap("[data-act=tojob]")
        self.wait(lambda: self.has("[data-act=new]"), 20, "the job's report")
        return rows

    def dialog_live(self, kind):
        ok = False
        for _ in range(12):                               # up to 3 s for the picture to load
            ok = self.js("(function(){var i=document.querySelector('.dialog img[data-live]');"
                         "return !!i&&i.complete&&i.naturalWidth>0})()")
            if ok:
                break
            time.sleep(0.25)
        fs = self.js("(function(){var m=99;document.querySelectorAll('.dialog h2,.dialog dd,.dialog dt,.dialog .waitnote')"
                     ".forEach(function(e){m=Math.min(m,parseFloat(getComputedStyle(e).fontSize))});return m})()")
        self.notes.setdefault("dialogs", []).append({"kind": kind, "live_picture": ok, "smallest_text_px": fs})
        if not ok:
            self.bad("dialog_live", f"the {kind} dialog shows no live picture")
        self.done.add("dialog_live")

    def run(self):
        job = JOBS[self.name]
        if self.name == "S2":
            self.history(from_job=True)        # the jobs of the earlier sessions, from another server process
        if job["size"] == 50:
            self.tap("[data-size='50']")
        if job["loads"] == 2:
            self.tap("[data-loads='2']")
        if job["slots"]:
            self.tap("[data-all='0']")
            for n in job["slots"]:
                self.tap(f".pick [data-slot='{n}']")
        self.cdp.eval("document.getElementById('operator').value='Operator 0142';"
                      "document.getElementById('operator').dispatchEvent(new Event('input',{bubbles:true}));"
                      f"TT.form.job_id='J-UI-{self.name}';")
        self.shot("job")
        self.tap("[data-act=check_job]")
        self.wait(lambda: (self.status().get("question") or {}).get("kind") == "ready", 120, "the check before start")
        self.shot("check")
        self.tap("[data-act=start]")
        paused = live = detail = nominal = False
        seen, held = set(), 0
        t0 = time.time()
        while True:
            if time.time() - t0 > 1500:
                raise TimeoutError(f"{self.name}: the job did not end")
            st = self.status()
            if st.get("phase") == "report":
                break
            q, cur = st.get("question"), st.get("current") or {}
            if (not nominal and not q and cur.get("line") == 1 and cur.get("step") in ("look", "grasp")
                    and st.get("state") == "running" and (st.get("progress") or {}).get("done") == 0):
                nominal = True
                self.nominal_estimate()
                continue
            if not live and cur.get("line") == 2 and cur.get("step") in ("carry", "place"):
                live = True
                self.shot("live")
                tl = self.time_left()
                self.notes["time_left_running"] = {"text": tl, "estimate": st.get("left")}
                if not re.search(r"About \d+ min left.*Finish about \d\d:\d\d", tl or ""):
                    self.bad("time_left", f"time left while running reads {tl!r}")
                self.done.add("time_left_running")
                if self.name in ("S1", "S2", "S4"):
                    self.big_view("button" if self.name != "S2" else "picture")
                continue
            if (not detail and not q and live and self.has(".feed .item") and not self.has("[data-act=seen]")
                    and st.get("state") == "running"):
                detail = True
                self.message_detail()
                continue
            if self.name == "S1" and not paused and cur.get("line") == 5 and not q:
                if self.cdp.eval("!!document.querySelector('[data-act=pause]:not([disabled])')"):
                    self.tap("[data-act=pause]")
                    paused = True
            nid = self.cdp.eval("(function(){var e=document.querySelector('[data-act=seen]');"
                                "return e?e.getAttribute('data-id'):null})()")
            if nid and nid not in seen and not q:
                seen.add(nid)
                self.shot("notice")
                self.tap("[data-act=seen]")
                continue
            if not q:
                time.sleep(0.3)
                continue
            if not self.cdp.eval(f"!!document.querySelector('[data-kind={q['kind']}]')"):
                time.sleep(0.2)                           # the page has not shown it yet
                continue
            kind = q["kind"]
            if kind in DIALOG_LIVE:
                time.sleep(0.5)                           # the picture's next frame
                self.dialog_live(kind)
            if kind == "paused":
                self.shot("paused")
                tl = self.time_left()
                self.notes["time_left_paused"] = tl
                if "\u2014" not in (tl or ""):
                    self.bad("time_left", f"time left while paused reads {tl!r}")
                self.done.add("time_left_paused")
                self.tap("[data-act=resume]")
            elif kind == "held":
                held += 1
                self.shot("held" if held == 1 else "gripper-not-empty")
                self.tap("[data-act=tube_removed]")
            elif kind == "area_clear":
                self.shot("area-clear")
                self.tap("[data-act=continue]")
            elif kind == "stop":
                self.shot("stop")
                self.tap("[data-act=stop]")
            elif kind == "swap":
                self.shot("swap")
                self.tap("[data-act=continue]")
            elif kind == "attention":
                self.shot("rack-not-found")
                self.tap("[data-act=check_again]")
            else:
                raise RuntimeError(f"{self.name}: unexpected question {kind}")
            self.wait(lambda: (self.status().get("question") or {}).get("id") != q["id"], 600, "the answer")
        self.wait(lambda: self.cdp.eval("!!document.querySelector('[data-act=print]')"), 30, "the report screen")
        self.shot("report")
        self.downloads()
        self.history()
        href = self.cdp.eval("document.querySelector('[data-act=print]').getAttribute('href')")
        self.cdp.send("Page.navigate", url=self.base + href)
        time.sleep(1.0)
        self.k += 1
        p = self.out / f"{self.k:02d}-printable-report.png"
        self.cdp.send("Emulation.setDeviceMetricsOverride", width=1000, height=1400, deviceScaleFactor=1, mobile=False)
        p.write_bytes(base64.b64decode(self.cdp.send("Page.captureScreenshot", format="png")["data"]))
        self.shots.append(str(p))

    def downloads(self, key="download_check"):
        """The three download links answer with the right type and the report's content (fetched in the page)."""
        res = self.cdp.eval("""Promise.all(['print','csv','json'].map(function(k){
            var a=document.querySelector('[data-act='+k+']');return fetch(a.getAttribute('href')).then(function(r){
            return r.text().then(function(t){return {k:k,href:a.getAttribute('href'),status:r.status,
            type:r.headers.get('content-type'),disp:r.headers.get('content-disposition'),n:t.length,
            download:a.hasAttribute('download'),head:t.slice(0,60),text:k==='json'?'':t};});});}))""")
        for r in res:
            t = r.pop("text", "")
            if r["k"] == "print":
                t = re.sub(r"<[^>]+>", " ", re.sub(r"<style>.*?</style>", " ", t, flags=re.S))
            if t:
                self.words(t, f"{key} {r['k']}")
        setattr(self, key, res)
        want = {"print": "text/html", "csv": "text/csv", "json": "application/json"}
        for r in res:
            if r["status"] != 200 or not (r["type"] or "").startswith(want[r["k"]]) or r["n"] < 200:
                self.bad("downloads", f"download {r['k']}: {r}")
            if r["k"] in ("csv", "json") and not (r["download"] and "attachment" in (r["disp"] or "")):
                self.bad("downloads", f"download {r['k']} is not offered as a file: {r}")

    def compare_runs(self):
        """The session's robot record against tools/t035_check.py's run of the same scenario."""
        rep = json.loads((self.reports / f"J-UI-{self.name}" / "report.json").read_text())
        self.report = rep
        if not self.compare:
            return None
        ref = json.loads((Path(self.compare) / self.name / "report.json").read_text())

        def rec(r):
            return [[t["line"], [(a["outcome"], a["actions"], a["placed_at"], a["robot_cycle_s"]) for a in t["attempts"]],
                     t["result"], t["reason"], t["final"]] for t in r["tubes"]]
        same = rec(rep) == rec(ref)
        if not same:
            self.bad("same_as_check", "the session's robot record differs from the scripted check's")
        return same


def main():
    global SEED_BASE, OFFICIAL
    args = sys.argv[1:]
    SEED_BASE = tc.take_option(args, "--seed-base", int, tc.DEV_SEED_BASE)
    OFFICIAL = tc.take_flag(args, "--official")
    tc.check_seed_base(SEED_BASE, OFFICIAL)
    only = compare = None
    if "--only" in args:
        k = args.index("--only")
        only = args[k + 1].split(",")
        del args[k:k + 2]
    if "--compare" in args:
        k = args.index("--compare")
        compare = args[k + 1]
        del args[k:k + 2]
    out = Path(args[0]).resolve()
    if (out / "summary.json").exists():
        sys.exit(f"{out} already holds a run: use a new directory")
    out.mkdir(parents=True, exist_ok=True)
    names = [n for n in SCENARIOS if only is None or n in only]
    summary = {"tool": "t035_browser", "run": tc.run_record(SEED_BASE, OFFICIAL), "seed_base": SEED_BASE,
               "official": OFFICIAL, "compare": str(Path(compare).resolve()) if compare else None,
               "sessions_run": names, "sessions": {}}
    if compare:
        ref = json.loads((Path(compare) / "summary.json").read_text()) if (Path(compare) / "summary.json").exists() else {}
        if ref.get("seed_base") != SEED_BASE:
            sys.exit(f"--compare {compare} has seed base {ref.get('seed_base')}, this run {SEED_BASE}")
    for i, name in enumerate(names):
        s = Session(name, out, 8350 + i, compare)
        w0 = time.time()
        err = None
        try:
            s.start()
            s.run()
            same = s.compare_runs()
        except Exception as exc:  # noqa: BLE001  recorded
            import traceback
            err = f"{type(exc).__name__}: {exc}"
            traceback.print_exc()
            same = None
            try:
                s.shot("error")
            except Exception:  # noqa: BLE001
                pass
        finally:
            s.stop()
        rep = getattr(s, "report", None)
        if err:
            s.bad("ran", err)
        if not compare:
            s.bad("same_as_check", "no --compare: the session was not compared with the scripted check")
        for need in REQUIRED.get(name, ()) + ("time_left_running", "time_left_nominal"):
            if need not in s.done:
                s.bad(need.split("_from")[0] if need.startswith("history") else
                      ("time_left" if need.startswith("time_left") else need), f"the session did not show {need}")
        checks = {c: {"pass": not [x for k, x in s.problems if k == c], "problems": [x for k, x in s.problems if k == c]}
                  for c in CHECKS}
        summary["sessions"][name] = {
                         "ok": all(c["pass"] for c in checks.values()), "error": err, "checks": checks,
                         "shown": sorted(s.done),
                         "same_as_check": same, "screenshots": s.shots, "downloads": getattr(s, "download_check", None),
                         "history_downloads": getattr(s, "history_downloads", None), "window": list(s.win),
                         "scale": getattr(s, "scale", None), "taps": s.taps, "notes": s.notes,
                         "summary": rep and rep["summary"], "end": rep and rep["end"],
                         "messages": rep and [(m["id"], m["level"], m["code"], m.get("answer")) for m in rep["messages"]],
                         "wall_s_indicative": round(time.time() - w0, 1)}
        ses = summary["sessions"][name]
        print(f"{name}: ok {ses['ok']} same {same} window {s.win} taps {s.taps} {err or ''} "
              f"{[f'{k}: {x}' for k, x in s.problems] or ''} ({ses['wall_s_indicative']} s)", flush=True)
        (out / "summary.json").write_text(json.dumps(summary, indent=2, default=str))


if __name__ == "__main__":
    main()
