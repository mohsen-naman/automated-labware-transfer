"""T035 step L1 (D106) development check: the Layout screen in a headless Chrome, with screenshots (light and dark).

  .venv/bin/python tools/t035_layout_browser.py <out dir> [--port 8136] [--width 1440] [--height 900]

Starts the server (operator_ui/server.py, both cells), opens the job screen, opens the Layout screen with the Layout
button, taps it (only the free spots no other holder covers are drawn), drags the destination 100 mL plate onto the far
spot behind its source plate (too close: refused at once),
then onto spot 3 (left, near; the cell checks it: pass), saves it as "Bottles left" and uses it for the job. At each
step a screenshot in the light and the dark display (prefers-color-scheme), and the checks: every tap target and tile
touch area at least 48 px on the 1280 x 800 design, no code word on the screen. Development only, not evidence.
"""
import base64
import json
import os
import re
import subprocess
import sys
import tempfile
import time
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from t035_browser import CDP, CHROME  # noqa: E402

PY = sys.executable


def main():
    args = sys.argv[1:]

    def opt(flag, default, cast=str):
        if flag in args:
            k = args.index(flag)
            v = cast(args[k + 1])
            del args[k:k + 2]
            return v
        return default
    port, W, H = opt("--port", 8136, int), opt("--width", 1440, int), opt("--height", 900, int)
    out = Path(args[0]).resolve()
    out.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ, PYTHONDONTWRITEBYTECODE="1", OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1",
               VECLIB_MAXIMUM_THREADS="1")
    srv = subprocess.Popen(["nice", "-n", "10", PY, str(ROOT / "operator_ui" / "server.py"), "--port", str(port),
                            "--reports", str(out / "reports"), "--layouts", str(out / "layouts")],
                           stdout=open(out / "server.log", "w"), stderr=subprocess.STDOUT, env=env,
                           start_new_session=True)
    base = f"http://127.0.0.1:{port}"
    prof = tempfile.mkdtemp(prefix="t035lay")
    chrome = None
    shots, problems = [], []

    def status():
        try:
            return json.load(urllib.request.urlopen(base + "/api/status", timeout=5))
        except OSError:
            return {}

    def wait(cond, timeout, what):
        t0 = time.time()
        while time.time() - t0 < timeout:
            if cond():
                return
            time.sleep(0.5)
        raise RuntimeError("timeout: " + what)
    try:
        wait(lambda: (status().get("cells") or {}).get("items") == "ready" and status().get("phase") == "idle", 600,
             "cells")
        cport = port + 1000
        chrome = subprocess.Popen(["nice", "-n", "10", CHROME, "--headless=new", f"--remote-debugging-port={cport}",
                                   f"--user-data-dir={prof}", f"--window-size={W},{H}", "--hide-scrollbars",
                                   "--no-first-run", "--no-default-browser-check", "--disable-extensions",
                                   "about:blank"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        page = None
        for _ in range(100):
            try:
                tabs = json.load(urllib.request.urlopen(f"http://127.0.0.1:{cport}/json/list", timeout=2))
                page = [t for t in tabs if t.get("type") == "page"][0]
                break
            except Exception:  # noqa: BLE001
                time.sleep(0.3)
        cdp = CDP(page["webSocketDebuggerUrl"])
        cdp.send("Emulation.setDeviceMetricsOverride", width=W, height=H, deviceScaleFactor=1, mobile=False)
        cdp.send("Page.enable")
        cdp.send("Page.navigate", url=base + "/")
        wait(lambda: cdp.eval("!!document.querySelector('[data-act=check_job]')"), 30, "job screen")
        scale = cdp.eval("window.TT.scale()")

        def centre(sel):
            r = cdp.eval(f"(function(){{var e=document.querySelector({json.dumps(sel)});if(!e)return null;"
                         "var b=e.getBoundingClientRect();return [b.left+b.width/2,b.top+b.height/2];})()")
            if r is None:
                raise RuntimeError("not found: " + sel)
            return r

        def tap(sel):
            x, y = centre(sel)
            for t in ("mousePressed", "mouseReleased"):
                cdp.send("Input.dispatchMouseEvent", type=t, x=x, y=y, button="left", clickCount=1)
            time.sleep(0.4)

        def drag(sel, to_sel):
            (x0, y0), (x1, y1) = centre(sel), centre(to_sel)
            cdp.send("Input.dispatchMouseEvent", type="mousePressed", x=x0, y=y0, button="left", clickCount=1)
            for k in range(1, 13):
                cdp.send("Input.dispatchMouseEvent", type="mouseMoved", x=x0 + (x1 - x0) * k / 12,
                         y=y0 + (y1 - y0) * k / 12, button="left", buttons=1)
                time.sleep(0.03)
            cdp.send("Input.dispatchMouseEvent", type="mouseReleased", x=x1, y=y1, button="left", clickCount=1)
            time.sleep(0.4)

        def checks(name):
            small = cdp.eval("""(function(s){var o=[];document.querySelectorAll('button,.opt,.spot,.tile,input').forEach(function(e){
              var b=e.getBoundingClientRect(); if(!b.width) return; var h=b.height/s, w=b.width/s;
              if(e.classList.contains('tile')){h+=20; w+=20;}
              if(h<47.5||w<47.5) o.push((e.className||e.tagName)+' '+Math.round(w)+'x'+Math.round(h));});return o;})(%s)""" % scale)
            if small:
                problems.append(f"{name}: under 48 px: {small[:6]}")
            if cdp.eval("!!document.getElementById('tabletop')"):
                over = cdp.eval("""(function(s){var o=[];
                  document.querySelectorAll('.tile').forEach(function(t){var b=t.getBoundingClientRect();
                    t.querySelectorAll('span').forEach(function(x){var r=x.getBoundingClientRect();
                      if(r.left<b.left-0.5||r.right>b.right+0.5||r.top<b.top-0.5||r.bottom>b.bottom+0.5) o.push('label outside '+t.getAttribute('data-holder')+': '+x.innerText);});});
                  var c=[];document.querySelectorAll('.spot span').forEach(function(x){var r=x.getBoundingClientRect();
                    c.push([x.parentNode.getAttribute('data-spot'),(r.left+r.right)/2/s,(r.top+r.bottom)/2/s,r.width/s]);});
                  for(var i=0;i<c.length;i++)for(var j=i+1;j<c.length;j++){var d=Math.hypot(c[i][1]-c[j][1],c[i][2]-c[j][2]);
                    if(d<(c[i][3]+c[j][3])/2+1) o.push('spots overlap '+c[i][0]+' '+c[j][0]+' '+d.toFixed(1));}
                  return o;})(%s)""" % scale)
                if over:
                    problems.append(f"{name}: {over[:6]}")
            text = cdp.eval("document.getElementById('screen').innerText")
            codes = sorted(set(re.findall(r"\b\w+_\w+\b", text)) | set(re.findall(r"\b(?:\x4dAS|Supervisor)\b", text)))
            if codes:
                problems.append(f"{name}: code words {codes}")

        def shot(name):
            checks(name)
            for mode in ("light", "dark"):
                cdp.send("Emulation.setEmulatedMedia", features=[{"name": "prefers-color-scheme", "value": mode}])
                time.sleep(0.3)
                data = cdp.send("Page.captureScreenshot", format="png")["data"]
                p = out / f"{name}-{mode}-{W}.png"
                p.write_bytes(base64.b64decode(data))
                shots.append(str(p))
            cdp.send("Emulation.setEmulatedMedia", features=[])

        tap("[data-size=bottle100]")
        shot("01-job")
        tap("[data-act=layout]")
        wait(lambda: cdp.eval("!!document.getElementById('tabletop')"), 30, "layout screen")
        shot("02-layout-standard")
        tap("[data-holder=b100_dst]")
        n_spots = cdp.eval("document.querySelectorAll('.spot').length")
        bad_spots = cdp.eval("""(function(){var o=[];var tiles=Array.from(document.querySelectorAll('.tile')).filter(function(t){
            return !t.classList.contains('picked');}).map(function(t){return t.getBoundingClientRect();});
          document.querySelectorAll('.spot span').forEach(function(x){var r=x.getBoundingClientRect();
            tiles.forEach(function(b){if(r.right>b.left&&r.left<b.right&&r.bottom>b.top&&r.top<b.bottom)o.push(x.innerText);});});
          return o;})()""")
        if bad_spots or not n_spots:                    # a holder chosen: only free spots, none over another tile
            problems.append(f"a holder chosen: {n_spots} spots drawn, over other tiles: {bad_spots}")
        shot("03-layout-selected")
        tap("[data-holder=b100_dst]")                   # chosen again: no longer chosen (every spot drawn)
        drag("[data-holder=b100_dst]", "[data-spot=FL-far]")   # dragged behind its own source plate: too close
        marked = cdp.eval("Array.from(document.querySelectorAll('.lay-list .opt.on')).map(function(e){return e.innerText;})")
        if marked != ["Changed, not saved"]:
            problems.append(f"after a move the saved layouts mark {marked}, not only 'Changed, not saved'")
        tap("[data-act=laycheck]")
        wait(lambda: cdp.eval("!!document.querySelector('.lay-result.fail')"), 30, "refusal")
        shot("04-layout-too-close")
        drag("[data-holder=b100_dst]", "[data-spot=L-near]")
        tap("[data-act=laycheck]")
        wait(lambda: cdp.eval("!!document.querySelector('.lay-result.busy')"), 30, "checking")
        shot("05-layout-checking")
        wait(lambda: cdp.eval("!!document.querySelector('.lay-result.pass,.lay-result.fail')"), 900, "check result")
        shot("06-layout-checked")
        cdp.eval("(function(){var e=document.getElementById('layname');e.value='Bottles left';})()")
        tap("[data-act=layuse]")
        wait(lambda: cdp.eval("!!document.querySelector('[data-act=check_job]')"), 30, "back on the job screen")
        time.sleep(1.0)
        shot("07-job-with-layout")
        name = cdp.eval("document.querySelector('.lay-btn span').innerText")
        saved = json.load(urllib.request.urlopen(base + "/api/layouts", timeout=10))["saved"]
        result = {"shots": shots, "problems": problems, "job_layout_button": name,
                  "saved": [s["name"] for s in saved], "check": status().get("layout_check")}
    finally:
        if chrome is not None:
            chrome.terminate()
        import signal
        os.killpg(srv.pid, signal.SIGTERM)          # the server and its item cell process
    (out / "summary.json").write_text(json.dumps(result, indent=1))
    print(json.dumps(result, indent=1))


if __name__ == "__main__":
    main()
