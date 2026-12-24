"""T035 step 8 (D78) development check: the item screens in a scripted browser session (headless Chrome), as an
operator would use them, with screenshots.

  .venv/bin/python tools/t035_items_browser.py <out dir> [--only I-cryo2-missing,...] [--compare <items check dir>]
                                                 [--seed-base N]

For each session the tool starts the server with both cells (operator_ui/server.py --cells tubes,items, in development
mode: --scenario, the item scenario's seed and the simulated person of tools/t035_items_check.py) and a headless Chrome
window, then taps through the screens with real mouse events (tools/t035_browser.py Session: the tap must land on its
target, every target at least 48 px on the 1280 x 800 design, every dialog fits, no banned or code word on any screen):
  job       the five choices (15 mL, 50 mL, 2 mL cryovial, 100 mL bottle, 250 mL bottle); the item chooses the holders,
            drawn from their parameters: the SBS rack with rows A and C used and rows B and D drawn unused (no slot of
            B or D can be chosen), the bottles' plates with square pockets; chosen slots tapped; the item's words
  check     the check before start in the item's words (Item type, Vials to move ...)
  run       the live screen with the item's words and the cell's look after the place (the activity line); notices
            (Seen) and stops answered as the scenario's scripted person answers them
  report    the item's words, the Look after place column, the three downloads, the History and the printable page
With --compare, the session's robot record (outcomes, actions, placements, working times, the looks after the place)
equals tools/t035_items_check.py's run of the same scenario: the screens add nothing to what the robot does.
The word "tube" may appear only on the job screen's choice of what to move.

Evidence type: development check (D36). Not evidence; development seed base only. One session at a time (the server
runs two cell processes, Chrome its helpers).
"""
import json
import re
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import t035_common as tc  # noqa: E402
import t035_browser as B  # noqa: E402

SESSIONS = ("I-cryo2-missing", "I-bottle250-blocked", "I-bottle100-normal")
WINDOWS = {"I-cryo2-missing": (1280, 800), "I-bottle250-blocked": (1920, 1080), "I-bottle100-normal": (1000, 700)}
CHOSEN = {"I-cryo2-missing": ["A1", "A2", "A3", "A4", "A5", "A6"], "I-bottle250-blocked": ["A1", "A2", "A3", "B1"],
          "I-bottle100-normal": None}
WORD = {"cryo2": ("vial", "Vials"), "bottle100": ("bottle", "Bottles"), "bottle250": ("bottle", "Bottles")}
CHECKS = ("ran", "fit", "taps", "targets", "dialogs_fit", "dialog_live", "holders", "item_words", "after_place_look",
          "downloads", "history", "same_as_check", "words")
B.WINDOWS.update(WINDOWS)


class ItemSession(B.Session):
    def start(self):
        import subprocess
        import tempfile
        import urllib.request
        self.srv = subprocess.Popen([B.PY, str(ROOT / "operator_ui" / "server.py"), "--port", str(self.port),
                                     "--reports", str(self.reports), "--scenario", self.name, "--seed",
                                     str(B.SEED_BASE), "--cells", "tubes,items"],
                                    stdout=open(self.out / "server.log", "w"), stderr=subprocess.STDOUT)
        cport = self.port + 1000
        self.prof = tempfile.mkdtemp(prefix="t035chrome")
        self.chrome = subprocess.Popen([B.CHROME, "--headless=new", f"--remote-debugging-port={cport}",
                                        f"--user-data-dir={self.prof}", f"--window-size={self.win[0]},{self.win[1]}",
                                        "--hide-scrollbars", "--no-first-run", "--no-default-browser-check",
                                        "--disable-extensions", "about:blank"],
                                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        for _ in range(100):
            try:
                tabs = json.load(urllib.request.urlopen(f"http://127.0.0.1:{cport}/json/list", timeout=2))
                page = [t for t in tabs if t.get("type") == "page"][0]
                break
            except Exception:  # noqa: BLE001  Chrome is starting
                time.sleep(0.3)
        self.cdp = B.CDP(page["webSocketDebuggerUrl"])
        self.cdp.send("Emulation.setDeviceMetricsOverride", width=self.win[0], height=self.win[1], deviceScaleFactor=1,
                      mobile=False)
        self.cdp.send("Page.enable")
        self.cdp.send("Page.navigate", url=self.base + "/")
        self.wait(lambda: self.status().get("phase") == "idle", 300, "the tube cell is ready")
        self.wait(lambda: self.cdp.eval("!!document.querySelector('[data-act=check_job]')"), 30, "the job screen")
        self.shot("job-first")                           # the tube sizes only while the item cell starts
        self.wait(lambda: (self.status().get("cells") or {}).get("items") == "ready", 300, "the item cell is ready")
        self.wait(lambda: self.has("[data-size=cryo2]"), 30, "the item choices")
        self.check_fit()

    def no_tube(self, label, allow_types=False):
        """The item's words: no "tube" on the screen (the job screen's choice of what to move excepted)."""
        txt = self.js("(function(){var s=document.getElementById('screen').cloneNode(true);"
                      + ("s.querySelectorAll('.types').forEach(function(e){e.remove()});" if allow_types else "")
                      + "return s.innerText})()")
        hits = re.findall(r"[^\n]{0,30}\b[Tt]ubes?\b[^\n]{0,30}", txt.replace("Labware Transfer", ""))   # the brand
        if hits:
            self.bad("item_words", f"{label}: the word tube on the screen: {hits[:3]}")

    def holders(self, item):
        g = self.js("""(function(){var out=[];document.querySelectorAll('#main .holder').forEach(function(h){
            out.push({plate:h.classList.contains('plate'),unused:h.querySelectorAll('.slot.unused').length,
            used:h.querySelectorAll('.slot[data-slot]').length,
            names:Array.prototype.map.call(h.querySelectorAll('.slot[data-slot]'),function(e){return e.getAttribute('data-slot')}),
            rows:Array.prototype.map.call(h.querySelectorAll('.rowh'),function(e){return e.textContent}),
            cols:Array.prototype.map.call(h.querySelectorAll('.colh'),function(e){return e.textContent})});});return out})()""")
        self.notes.setdefault("holders", []).append({"item": item, "drawn": g})
        if len(g) != 2:
            self.bad("holders", f"{item}: {len(g)} holders drawn, 2 expected")
            return
        for h in g:
            if item == "cryo2":
                ok = (not h["plate"] and h["unused"] == 12 and h["used"] == 12 and h["rows"] == ["D", "C", "B", "A"]
                      and h["cols"] == ["1", "2", "3", "4", "5", "6"]
                      and all(n[0] in "AC" for n in h["names"]))
            else:
                ok = h["plate"] and h["unused"] == 0 and h["used"] == 6 and h["cols"] == ["A", "B"]
            if not ok:
                self.bad("holders", f"{item}: holder drawn as {h}")
        if item == "cryo2" and self.has(".pick [data-slot='B1']"):
            self.bad("holders", "an unused SBS slot (B1) can be chosen")

    def run(self):
        name = self.name
        item = name.split("-")[1]
        word, Words = WORD[item]
        self.shot("job-five-choices")
        for z in ("cryo2", "bottle100", "bottle250"):     # each item shows its own holders
            self.tap(f"[data-size='{z}']")
            self.holders(z)
            self.shot(f"job-{z}")
            self.no_tube(f"job {z}", allow_types=True)
        self.tap(f"[data-size='{item}']")
        lab = self.js("document.querySelector('#main .label:nth-of-type(1)') && "
                      "Array.prototype.map.call(document.querySelectorAll('#main .label'),function(e){return e.textContent})")
        if Words not in (lab or []):
            self.bad("item_words", f"the job screen does not ask for {Words}: {lab}")
        if CHOSEN[name]:
            self.tap("[data-all='0']")
            for n in CHOSEN[name]:
                self.tap(f".pick [data-slot='{n}']")
        self.cdp.eval("document.getElementById('operator').value='Operator 0142';"
                      "document.getElementById('operator').dispatchEvent(new Event('input',{bubbles:true}));"
                      f"TT.form.job_id='J-UI-{name}';")
        self.shot("job")
        self.tap("[data-act=check_job]")
        self.wait(lambda: (self.status().get("question") or {}).get("kind") == "ready", 300, "the check before start")
        self.shot("check")
        self.no_tube("check")
        txt = self.js("document.getElementById('main').innerText")
        for need in ("Item type", f"{Words} to move"):
            if need not in txt:
                self.bad("item_words", f"the check does not show {need!r}")
        self.tap("[data-act=start]")
        live = look = False
        seen = set()
        t0 = time.time()
        while True:
            if time.time() - t0 > 1800:
                raise TimeoutError(f"{name}: the job did not end")
            st = self.status()
            if st.get("phase") == "report":
                break
            q, cur = st.get("question"), st.get("current") or {}
            if not live and cur.get("line") == 2 and cur.get("step") in ("carry", "place") and not q:
                live = True
                self.shot("live")
                self.no_tube("live")
                continue
            if not look and not q and (st.get("activity") or {}).get("look") and self.has("#activity"):
                a = self.js("document.getElementById('activity').innerText")
                if "Look after place" in a and (st.get("progress") or {}).get("done", 0) >= 1:
                    look = True
                    self.notes["activity"] = a
                    self.shot("live-look-after-place")
                    self.done.add("after_place_look")
                    continue
            nid = self.cdp.eval("(function(){var e=document.querySelector('[data-act=seen]');"
                                "return e?e.getAttribute('data-id'):null})()")
            if nid and nid not in seen and not q:
                seen.add(nid)
                self.shot("notice")
                self.no_tube("notice")
                self.tap("[data-act=seen]")
                continue
            if not q:
                time.sleep(0.3)
                continue
            if not self.cdp.eval(f"!!document.querySelector('[data-kind={q['kind']}]')"):
                time.sleep(0.2)
                continue
            kind = q["kind"]
            if kind in B.DIALOG_LIVE:
                time.sleep(0.5)
                self.dialog_live(kind)
            self.shot(kind)
            self.no_tube(kind)
            code = (q.get("message") or {}).get("code")
            if kind == "held":
                self.tap("[data-act=tube_removed]")
            elif kind == "area_clear":
                self.tap("[data-act=continue]")
            elif kind == "stop":
                self.tap("[data-act=continue]" if code in ("returned_unconfirmed", "placement_unconfirmed")
                         else "[data-act=stop]")
            else:
                raise RuntimeError(f"{name}: unexpected question {kind}")
            self.wait(lambda: (self.status().get("question") or {}).get("id") != q["id"], 600, "the answer")
        self.wait(lambda: self.cdp.eval("!!document.querySelector('[data-act=print]')"), 30, "the report screen")
        self.shot("report")
        self.no_tube("report")
        th = self.js("Array.prototype.map.call(document.querySelectorAll('#main th'),function(e){return e.textContent})")
        if "Look after place" not in th:
            self.bad("after_place_look", f"the report has no Look after place column: {th}")
        if not look:
            self.bad("after_place_look", "the live screen never showed the look after the place")
        self.downloads()
        self.history()
        self.no_tube("history-report")
        href = self.cdp.eval("document.querySelector('[data-act=print]').getAttribute('href')")
        self.cdp.send("Page.navigate", url=self.base + href)
        time.sleep(1.0)
        text = self.cdp.eval("document.body.innerText")
        if re.search(r"\b[Tt]ubes?\b", text.replace("Labware Transfer", "")):
            self.bad("item_words", "the printable report says tube")
        self.k += 1
        p = self.out / f"{self.k:02d}-printable-report.png"
        self.cdp.send("Emulation.setDeviceMetricsOverride", width=1000, height=1400, deviceScaleFactor=1, mobile=False)
        import base64
        p.write_bytes(base64.b64decode(self.cdp.send("Page.captureScreenshot", format="png")["data"]))
        self.shots.append(str(p))

    def compare_runs(self):
        rep = json.loads((self.reports / f"J-UI-{self.name}" / "report.json").read_text())
        self.report = rep
        if not self.compare:
            return None
        ref = json.loads((Path(self.compare) / self.name / "report.json").read_text())

        def rec(r):
            return [[t["line"], [(a["outcome"], a["actions"], a["placed_at"], a["robot_cycle_s"], a.get("after_place"))
                                 for a in t["attempts"]], t["result"], t["reason"], t["final"]] for t in r["tubes"]]
        same = rec(rep) == rec(ref)
        if not same:
            self.bad("same_as_check", "the session's robot record differs from the scripted check's")
        return same


def main():
    args = sys.argv[1:]
    B.SEED_BASE = tc.take_option(args, "--seed-base", int, tc.DEV_SEED_BASE)
    tc.check_seed_base(B.SEED_BASE, False)
    only = tc.take_option(args, "--only", str, None)
    compare = tc.take_option(args, "--compare", str, None)
    out = Path(args[0]).resolve()
    if (out / "summary.json").exists():
        sys.exit(f"{out} already holds a run: use a new directory")
    out.mkdir(parents=True, exist_ok=True)
    names = [n for n in SESSIONS if only is None or n in only.split(",")]
    summary = {"tool": "t035_items_browser", "run": tc.run_record(B.SEED_BASE, False), "seed_base": B.SEED_BASE,
               "compare": str(Path(compare).resolve()) if compare else None, "sessions_run": names, "sessions": {}}
    for i, name in enumerate(names):
        s = ItemSession(name, out, 8450 + i, compare)
        w0, err, same = time.time(), None, None
        try:
            s.start()
            s.run()
            same = s.compare_runs()
        except Exception as exc:  # noqa: BLE001  recorded
            import traceback
            err = f"{type(exc).__name__}: {exc}"
            traceback.print_exc()
            try:
                s.shot("error")
            except Exception:  # noqa: BLE001
                pass
        finally:
            s.stop()
        if err:
            s.bad("ran", err)
        if not compare:
            s.bad("same_as_check", "no --compare: the session was not compared with the scripted check")
        rep = getattr(s, "report", None)
        checks = {c: {"pass": not [x for k, x in s.problems if k == c], "problems": [x for k, x in s.problems if k == c]}
                  for c in CHECKS}
        summary["sessions"][name] = {"ok": all(c["pass"] for c in checks.values()), "error": err, "checks": checks,
                                     "same_as_check": same, "screenshots": s.shots, "window": list(s.win),
                                     "downloads": getattr(s, "download_check", None), "taps": s.taps,
                                     "notes": s.notes, "summary": rep and rep["summary"], "end": rep and rep["end"],
                                     "messages": rep and [(m["id"], m["level"], m["code"], m.get("answer"))
                                                          for m in rep["messages"]],
                                     "wall_s_indicative": round(time.time() - w0, 1)}
        ses = summary["sessions"][name]
        print(f"{name}: ok {ses['ok']} same {same} window {s.win} taps {s.taps} {err or ''} "
              f"{[f'{k}: {x}' for k, x in s.problems] or ''} ({ses['wall_s_indicative']} s)", flush=True)
        (out / "summary.json").write_text(json.dumps(summary, indent=2, default=str))


if __name__ == "__main__":
    main()
