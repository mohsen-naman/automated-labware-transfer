/* Labware Transfer: the connected screens (T035 steps 3 and 4). Plain JS, no libraries. The server (operator_ui/server.py)
   holds the job; this page polls its status, shows it, and posts the operator's answers. The 1280 x 800 screen is
   scaled uniformly to fit the window (fit()). The data source is the server's API, or a replacement in
   window.TT_SOURCE (operator_ui/replay/replay.js: the article's replay of recorded jobs, D76; operator_ui/demo/demo.js:
   the full interactive demo, D77). */
(function () {
  "use strict";

  /* ---------- Icons (from the step 1 mockups) ---------- */
  var P = {
    tube: '<path d="M9 2h6M10 2v3h4V2" fill="none" stroke="currentColor" stroke-width="2" stroke-linejoin="round"/><path d="M9.5 5h5v12.5a2.5 2.5 0 0 1-5 0z" fill="none" stroke="currentColor" stroke-width="2"/><path d="M9.5 12h5v5.5a2.5 2.5 0 0 1-5 0z" fill="currentColor"/>',
    check: '<path d="M5 12.5l4.5 4.5L19 7.5" fill="none" stroke="currentColor" stroke-width="3" stroke-linecap="round" stroke-linejoin="round"/>',
    checkCircle: '<path fill-rule="evenodd" fill="currentColor" d="M2 12a10 10 0 1 0 20 0a10 10 0 1 0-20 0zM6.6 12.2l1.8-1.8 2.2 2.2 5-5 1.8 1.8-6.8 6.8z"/>',
    notice: '<path fill-rule="evenodd" fill="currentColor" d="M12 2.5L22.5 21h-21zM10.8 8.5h2.4v6.5h-2.4zM10.7 16.6h2.6v2.6h-2.6z"/>',
    noticeLine: '<path d="M12 3L22 20.5H2z" fill="none" stroke="currentColor" stroke-width="2.2" stroke-linejoin="round"/><path d="M12 9.5v5" stroke="currentColor" stroke-width="2.4" stroke-linecap="round"/><circle cx="12" cy="17.6" r="1.4" fill="currentColor"/>',
    stop: '<path fill-rule="evenodd" fill="currentColor" d="M8 2h8l6 6v8l-6 6H8l-6-6V8zM6.5 10.5h11v3h-11z"/>',
    stopLine: '<path d="M8.2 2.5h7.6l5.7 5.7v7.6l-5.7 5.7H8.2l-5.7-5.7V8.2z" fill="none" stroke="currentColor" stroke-width="2.2"/><rect x="7.5" y="10.8" width="9" height="2.4" rx="1" fill="currentColor"/>',
    play: '<path d="M7 4.5v15l13-7.5z" fill="currentColor"/>',
    pause: '<rect x="6" y="4.5" width="4" height="15" rx="1" fill="currentColor"/><rect x="14" y="4.5" width="4" height="15" rx="1" fill="currentColor"/>',
    skip: '<path d="M4 5v14l10-7z" fill="currentColor"/><rect x="16" y="5" width="3.5" height="14" rx="1" fill="currentColor"/>',
    idle: '<circle cx="12" cy="12" r="9" fill="none" stroke="currentColor" stroke-width="2.4"/><path d="M8 12h8" stroke="currentColor" stroke-width="2.6" stroke-linecap="round"/>',
    scan: '<path d="M3 8V4h4M17 4h4v4M21 16v4h-4M7 20H3v-4" fill="none" stroke="currentColor" stroke-width="2.4" stroke-linecap="round" stroke-linejoin="round"/><circle cx="12" cy="12" r="3.5" fill="currentColor"/>',
    run: '<circle cx="12" cy="12" r="10" fill="none" stroke="currentColor" stroke-width="2.4"/><path d="M10 7.5v9l7-4.5z" fill="currentColor"/>',
    eye: '<path d="M1.5 12S5.5 5 12 5s10.5 7 10.5 7-4 7-10.5 7S1.5 12 1.5 12z" fill="none" stroke="currentColor" stroke-width="2"/><circle cx="12" cy="12" r="3.5" fill="currentColor"/>',
    grip: '<path d="M7 3v8M17 3v8M7 11h10M12 11v4" fill="none" stroke="currentColor" stroke-width="2.4" stroke-linecap="round"/><rect x="9" y="15" width="6" height="6.5" rx="1.5" fill="currentColor"/>',
    carry: '<path d="M3 12h15M13 6.5l6 5.5-6 5.5" fill="none" stroke="currentColor" stroke-width="2.6" stroke-linecap="round" stroke-linejoin="round"/>',
    place: '<path d="M12 3v12M6.5 10l5.5 5.5 5.5-5.5" fill="none" stroke="currentColor" stroke-width="2.6" stroke-linecap="round" stroke-linejoin="round"/><path d="M4 20.5h16" stroke="currentColor" stroke-width="2.6" stroke-linecap="round"/>',
    print: '<path d="M6 9V3h12v6M6 17H3v-8h18v8h-3" fill="none" stroke="currentColor" stroke-width="2" stroke-linejoin="round"/><path d="M6 14h12v7H6z" fill="none" stroke="currentColor" stroke-width="2" stroke-linejoin="round"/>',
    download: '<path d="M12 3v12M6.5 10l5.5 5.5 5.5-5.5" fill="none" stroke="currentColor" stroke-width="2.4" stroke-linecap="round" stroke-linejoin="round"/><path d="M4 20.5h16" stroke="currentColor" stroke-width="2.4" stroke-linecap="round"/>',
    info: '<circle cx="12" cy="12" r="10" fill="none" stroke="currentColor" stroke-width="2.2"/><path d="M12 11v6" stroke="currentColor" stroke-width="2.6" stroke-linecap="round"/><circle cx="12" cy="7.4" r="1.5" fill="currentColor"/>',
    refresh: '<path d="M20 11a8 8 0 1 0-2.3 5.7" fill="none" stroke="currentColor" stroke-width="2.4" stroke-linecap="round"/><path d="M20.5 4v7h-7" fill="none" stroke="currentColor" stroke-width="2.4" stroke-linecap="round" stroke-linejoin="round"/>',
    back: '<path d="M15 5l-7 7 7 7" fill="none" stroke="currentColor" stroke-width="2.6" stroke-linecap="round" stroke-linejoin="round"/>',
    plus: '<path d="M12 5v14M5 12h14" stroke="currentColor" stroke-width="2.6" stroke-linecap="round"/>',
    dash: '<path d="M6 12h12" stroke="currentColor" stroke-width="3" stroke-linecap="round"/>',
    expand: '<path d="M4 9V4h5M15 4h5v5M20 15v5h-5M9 20H4v-5" fill="none" stroke="currentColor" stroke-width="2.4" stroke-linecap="round" stroke-linejoin="round"/>',
    close: '<path d="M6 6l12 12M18 6L6 18" stroke="currentColor" stroke-width="2.8" stroke-linecap="round"/>',
    history: '<path d="M3.5 12a8.5 8.5 0 1 0 2.5-6" fill="none" stroke="currentColor" stroke-width="2.3" stroke-linecap="round"/><path d="M3 4v5h5" fill="none" stroke="currentColor" stroke-width="2.3" stroke-linecap="round" stroke-linejoin="round"/><path d="M12 7.5V12l3 2" fill="none" stroke="currentColor" stroke-width="2.3" stroke-linecap="round"/>',
    grid: '<rect x="3" y="3" width="7.5" height="7.5" rx="1.5" fill="none" stroke="currentColor" stroke-width="2"/><rect x="13.5" y="3" width="7.5" height="7.5" rx="1.5" fill="currentColor"/><rect x="3" y="13.5" width="7.5" height="7.5" rx="1.5" fill="currentColor"/><rect x="13.5" y="13.5" width="7.5" height="7.5" rx="1.5" fill="none" stroke="currentColor" stroke-width="2"/>',
    more: '<path d="M9 5l7 7-7 7" fill="none" stroke="currentColor" stroke-width="2.6" stroke-linecap="round" stroke-linejoin="round"/>'
  };
  function icon(n) { return '<svg class="icon" viewBox="0 0 24 24" aria-hidden="true">' + (P[n] || "") + "</svg>"; }
  function esc(s) { return String(s == null ? "" : s).replace(/[&<>"]/g, function (c) { return { "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]; }); }
  function $(id) { return document.getElementById(id); }
  /* A screen redrawn on every status change (the Check screen's waiting time ticks each poll) rebuilt its buttons
     several times a second, so a press whose mouse-down and mouse-up fell in different builds was lost ("Start does
     nothing"). Unchanged HTML is now left in place. */
  function setHTML(id, h) {
    var e = $(id);
    if (e.__h === h && e.__hn === e.innerHTML) return;
    e.innerHTML = h; e.__h = h; e.__hn = e.innerHTML;
  }

  var RACKS = {
    r15_src: { name: "Source 15 mL", letters: 4, numbers: 6 }, r15_dst: { name: "Destination 15 mL", letters: 4, numbers: 6 },
    r50_src: { name: "Source 50 mL", letters: 3, numbers: 4 }, r50_dst: { name: "Destination 50 mL", letters: 3, numbers: 4 }
  };
  var PAIR = { 15: ["r15_src", "r15_dst"], 50: ["r50_src", "r50_dst"] };
  /* Step 8 (D78): the item cell's holders and words, from the server (item_holders, item_types; a job's holders and
     item). KIND: the item type of the screen shown (null for tubes: every text as before). */
  var HOLD = {}, KIND = null;
  function info(rack) { return RACKS[rack] || HOLD[rack] || (S && S.holders && S.holders[rack]) || null; }
  function W(text) {                                   // a tube text in the item's words (as runner.itemize)
    if (!KIND || KIND.word === "tube" || text == null) return text;
    var pairs = [["tubes", KIND.words], ["tube", KIND.word], ["racks", KIND.holder + "s"], ["rack", KIND.holder]];
    pairs.forEach(function (p) {
      text = text.replace(new RegExp("\\b" + p[0] + "\\b", "g"), p[1])
        .replace(new RegExp("\\b" + p[0].charAt(0).toUpperCase() + p[0].slice(1) + "\\b", "g"), p[1].charAt(0).toUpperCase() + p[1].slice(1));
    });
    return text;
  }
  function itemTypes() { return (S && S.item_types && S.cells && S.cells.items === "ready") ? S.item_types : null; }
  var TYPE_ORDER = [15, 50, "cryo2", "bottle100", "bottle250"];
  var STATES = { idle: ["idle", "Idle"], checking: ["scan", "Checking"], running: ["run", "Running"],
    attention: ["notice", "Needs attention"], stopped: ["stop", "Stopped"], done: ["checkCircle", "Done"],
    paused: ["pause", "Paused"] };
  var BUTTON = {
    "continue": ["play", "Continue", "primary"], skip: ["skip", "Skip", ""], stop: ["stop", "Stop job", "stop"],
    tube_removed: ["check", "Tube removed", "primary"], check_again: ["refresh", "Check again", "primary"],
    start_anyway: ["play", "Start anyway", ""], back: ["back", "Back", ""], start: ["play", "Start", "primary"],
    resume: ["play", "Resume", "primary"], check_job: ["scan", "Check and start", "primary"],
    pause: ["pause", "Pause", ""], stopjob: ["stop", "Stop", "stop"], "new": ["plus", "New job", "primary"],
    history: ["history", "History", ""], closeview: ["close", "Close", ""], closemsg: ["close", "Close", "primary"],
    tojob: ["back", "Job", ""], tohistory: ["back", "History", ""]
  };

  /* ---------- Rack drawing, as the operator at the table sees it (docs/T035-design.md §3): A1, the marked corner,
     is front left; the letters run left to right along the front, the numbers from the front (bottom) to the back. */
  function rackHTML(rack, o) {
    if (!RACKS[rack]) return holderHTML(rack, o);
    var r = RACKS[rack], s = o.slot || 40, gap = o.gap || 6, st = o.states || {}, mk = o.marks || {};
    var h = '<div class="rack' + (o.pick ? " pick" : "") + '">';
    if (o.title !== false) h += '<div class="rack-title">' + esc(o.title || r.name) + (o.count ? '<span class="count">' + esc(o.count) + "</span>" : "") + "</div>";
    h += '<div class="rack-body" style="--s:' + s + "px;--gap:" + gap + "px;grid-template-columns:22px repeat(" + r.letters + "," + s + 'px)">';
    for (var j = r.numbers; j >= 1; j--) {
      h += '<span class="rowh">' + j + "</span>";
      for (var i = 0; i < r.letters; i++) {
        var n = "ABCD"[i] + j, c = st[n] || o.fill || "empty";
        var g = c === "placed" || c === "sel" ? icon("check") : (c === "foreign" ? "!" : (c === "empty-notice" ? icon("dash") : ""));
        h += '<span class="slot ' + c + (mk[n] ? " " + mk[n] : "") + (n === "A1" ? " a1" : "") + '" data-slot="' + n + '" title="' + n + '">' + g + "</span>";
      }
    }
    h += "<span></span>";
    for (i = 0; i < r.letters; i++) h += '<span class="colh">' + "ABCD"[i] + "</span>";
    return h + '</div><div class="rack-front">Front</div></div>';
  }
  /* Step 8: an item holder drawn from its parameters (server.py holder_drawing: the parameter export of the demo), to
     scale in o.box (px): the slots at their pitch and hole size, an SBS rack's unused rows B and D drawn unused, a
     bottle plate's square pockets. Named as the holder is: an SBS rack's letters are its rows (front to back). */
  function holderHTML(rack, o) {
    var d = info(rack), st = o.states || {}, mk = o.marks || {}, box = o.box || [300, 300];
    if (!d) return "";
    var k = Math.min(box[0] / (d.nx * d.pitch), box[1] / (d.ny * d.pitch));
    var s = Math.max(14, Math.round(d.hole * k)), gap = Math.max(3, Math.round((d.pitch - d.hole) * k));
    if (o.pick && s < 48) {                            // a slot to tap is at least 48 px (closer than to scale)
      s = 48; gap = Math.max(6, Math.round(24 * (d.pitch - d.hole) / d.hole));
    }
    var rows = d.naming === "rows", used = {};
    (d.used || []).forEach(function (n) { used[n] = true; });
    var h = '<div class="rack holder' + (o.pick ? " pick" : "") + (d.plate ? " plate" : "") + '">';
    if (o.title !== false) h += '<div class="rack-title">' + esc(o.title || d.name) + (o.count ? '<span class="count">' + esc(o.count) + "</span>" : "") + "</div>";
    h += '<div class="rack-body" style="--s:' + s + "px;--gap:" + gap + "px;grid-template-columns:22px repeat(" + d.nx + "," + s + 'px)">';
    for (var j = d.ny - 1; j >= 0; j--) {
      h += '<span class="rowh">' + (rows ? "ABCD"[j] : j + 1) + "</span>";
      for (var i = 0; i < d.nx; i++) {
        var n = rows ? "ABCD"[j] + (i + 1) : "ABCD"[i] + (j + 1);
        if (!used[n]) { h += '<span class="slot unused" title="' + n + ' (not used)"></span>'; continue; }
        var c = st[n] || o.fill || "empty";
        var g = c === "placed" || c === "sel" ? icon("check") : (c === "foreign" ? "!" : (c === "empty-notice" ? icon("dash") : ""));
        h += '<span class="slot ' + c + (mk[n] ? " " + mk[n] : "") + (n === "A1" ? " a1" : "") + '" data-slot="' + n + '" title="' + n + '">' + g + "</span>";
      }
    }
    h += "<span></span>";
    for (i = 0; i < d.nx; i++) h += '<span class="colh">' + (rows ? i + 1 : "ABCD"[i]) + "</span>";
    return h + '</div><div class="rack-front">Front</div></div>';
  }
  function legend(items) {
    var L = { full: ['<span class="slot full"></span>', "Tube"], sel: ['<span class="slot sel">' + icon("check") + "</span>", "Will move"],
      empty: ['<span class="slot"></span>', "Empty"], taken: ['<span class="slot taken"></span>', "Moved out"],
      placed: ['<span class="slot placed">' + icon("check") + "</span>", "Placed"], now: ['<span class="slot full now"></span>', "Now"],
      notice: ['<span class="slot full notice">!</span>', "Notice"], foreign: ['<span class="slot foreign">!</span>', "Other tube"],
      a1: ['<span class="slot a1"></span>', "Marked corner A1"], unused: ['<span class="slot unused"></span>', "Not used"] };
    return '<div class="legend">' + items.map(function (k) { return "<span>" + L[k][0] + W(L[k][1]) + "</span>"; }).join("") + "</div>";
  }
  function btn(act, opt) {
    var b = BUTTON[act] || ["", act, ""];
    opt = opt || {};
    return '<button class="btn ' + (opt.cls != null ? opt.cls : b[2]) + '" data-act="' + act + '"' + (opt.disabled ? " disabled" : "") + ">" +
      icon(b[0]) + esc(opt.label || W(b[1])) + "</button>";
  }

  /* ---------- State ---------- */
  var S = null, version = -1, seen = {}, form = { size: 15, all: true, picked: {}, loads: 1, operator: "" };
  var refusedSeen = null; // step L1: the refused job whose dialog was closed
  var view = null;        // null: the job's own screens; "history"; "layout" (step L1); or {report: <report.json>, folder: <id>} (a past job)
  var detail = null;      // the id of the message shown in full
  var big = false;        // the live view full screen
  var scale = 1, frameN = 0;

  /* ---------- Fit the 1280 x 800 screen to the window: one uniform scale, centred, dark surround ---------- */
  function fit() {
    var W = window.innerWidth, H = window.innerHeight, el = $("screen");
    scale = Math.min(W / 1280, H / 800);
    var x = Math.round((W - 1280 * scale) / 2), y = Math.round((H - 800 * scale) / 2);
    el.style.transform = (scale === 1 && x === 0 && y === 0) ? "none" : "translate(" + x + "px," + y + "px) scale(" + scale + ")";
  }
  window.addEventListener("resize", fit);

  /* ---------- Data source: the server (default) or a replay (window.TT_SOURCE) ---------- */
  var SRC = window.TT_SOURCE || {
    demo: false,                                         // a page without the server: no history
    allOnly: false,                                      // the replay: all tubes, 1 rack, operator "Demo", no Stop
    pollMs: 350,
    status: function () { return fetch("/api/status").then(function (r) { return r.json(); }); },
    post: function (path, body) {
      return fetch(path, { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body || {}) })
        .then(function (r) { return r.json(); });
    },
    reportBase: function (folder) { return "/reports/" + encodeURIComponent(folder) + "/"; }
  };
  // the demo's item hook (demo.js: ?item=... and postMessage), for the article's "Try it in the demo" buttons
  if (SRC.startItem !== undefined && SRC.startItem !== null) form.size = SRC.startItem;
  if ("onItem" in SRC) SRC.onItem = function (z) {
    form.size = z; form.picked = {};
    if (S && S.phase === "idle" && !view) jobScreen();
  };
  function post(path, body) { return SRC.post(path, body); }
  function answer(button) { if (S && S.question) post("/api/answer", { id: S.question.id, button: button }); }

  function poll() {
    SRC.status().then(function (st) {
      if (st.version !== version) { version = st.version; S = st; render(); }
    }).catch(function () {}).then(function () { setTimeout(poll, SRC.pollMs); });
  }
  function frameLoop() {
    if (SRC.liveHTML) return;                            // the page draws its own live view
    if (S && S.phase === "job") {
      frameN++;
      document.querySelectorAll("img[data-live]").forEach(function (img) {
        img.src = "/api/frame.jpg?n=" + frameN + (img.getAttribute("data-live") === "big" ? "&size=big" : "");
      });
    }
    setTimeout(frameLoop, 300);
  }

  function header(step) {
    var st = (S && S.state) || "idle", s = STATES[st] || STATES.idle;
    var names = ["Job", "Check", "Run", "Report"];
    var canHist = !SRC.demo && S && (S.phase === "idle" || S.phase === "report");      // not while a job runs
    $("head").innerHTML = '<div class="brand">' + icon("tube") + "<div>Labware Transfer<small>" + esc(SRC.label || "Cell 1") + "</small></div></div>" +
      '<ol class="stepper">' + names.map(function (n, k) {
        var c = k + 1 < step ? "done" : (k + 1 === step ? "now" : "");
        return '<li class="' + c + '"><b>' + (k + 1 < step ? "&#10003;" : k + 1) + "</b>" + n + "</li>";
      }).join("") + "</ol>" + '<div class="status">' + (canHist ? btn("history", { cls: "hist" + (view ? " on" : "") }) : "") +
      '<span class="state ' + st + '" id="statechip">' + icon(s[0]) + s[1] +
      '</span><span class="clock num">' + esc((S && S.clock) || "") + "</span></div>";
  }

  /* ---------- Screens ---------- */
  function render() {
    var ph = S.phase, q = S.question;
    if (S.item_holders) Object.keys(S.item_holders).forEach(function (k) { HOLD[k] = S.item_holders[k]; });
    if (S.holders) Object.keys(S.holders).forEach(function (k) { HOLD[k] = S.holders[k]; });
    KIND = ph === "job" ? (S.item || null) : ph === "report" && S.report ? (S.report.item || null) : null;
    // the dialog of a question stays as it is while the question is open (no rebuild: the live picture does not
    // flash and a pressed button stays pressed)
    var open = document.querySelector("#overlay .dialog[data-qid]");
    var keep = !!(q && open && open.getAttribute("data-qid") === String(q.id));
    if (!keep) $("overlay").innerHTML = "";
    if (ph !== "idle" && ph !== "report") view = null;          // a job runs: its own screens
    if (ph !== "job" || q) showBig(false);                     // a question closes the full-screen view
    if (ph === "starting") { header(1); $("main").innerHTML = '<div class="starting">Starting the cell&hellip;</div>'; $("foot").innerHTML = ""; return; }
    if (ph === "error") { header(1); $("main").innerHTML = '<div class="starting">The cell could not start: ' + esc(S.error) + "</div>"; $("foot").innerHTML = ""; return; }
    if (view === "layout") { if (LAY.drag) return; return layoutScreen(); }
    if (view === "history") return historyScreen();
    if (view && view.report) return reportScreen(view.report, view.folder);
    if (ph === "idle") return jobScreen();
    if (ph === "report") return reportScreen(S.report, S.report.job.job_id, true);
    if (!S.job || !S.racks) { header(2); $("main").innerHTML = '<div class="starting">' + (S.layout_setup ? "Setting up the layout&hellip;" : "Preparing the job&hellip;") + "</div>"; $("foot").innerHTML = ""; return; }
    var started = (S.prechecks || []).some(function (p) { return p.phase === "look"; }) || (S.progress && S.progress.done > 0);
    if (!started && (!q || q.kind === "ready" || q.kind === "precheck")) return checkScreen();
    liveScreen();
    if (q) { detail = null; if (!keep) dialog(q); }
    else if (detail) messageDetail(detail);
    else noticeDialog();
  }

  function jobScreen() {
    header(1);
    var types = itemTypes();
    if (!types || !types[form.size]) { if (typeof form.size !== "number") { form.size = 15; form.picked = {}; } }
    var it = typeof form.size === "number" ? null : types[form.size];
    KIND = it;
    var pr = it ? it.racks : PAIR[form.size], src = pr[0], dst = pr[1], n = 0, st = {}, tg = {};
    Object.keys(form.picked).forEach(function (k) { if (form.picked[k]) { n++; st[k] = "sel"; tg[k] = "target"; } });
    var total = it ? info(src).used.length : RACKS[src].letters * RACKS[src].numbers;
    var allOnly = SRC.allOnly;
    var h = '<div class="cols" style="grid-template-columns:' + (types ? 440 : 400) + 'px minmax(0,1fr)">';
    h += '<div class="panel panel-pad stack' + (types ? " job-items" : "") + '">';
    if (types) {                                       // step 8: what to move chooses the holders
      h += '<div><div class="label">What to move</div><div class="types">' + TYPE_ORDER.map(function (z) {
        var lab = typeof z === "number" ? [z + " mL", "tube"] : [types[z].label.replace(/ \S+$/, ""), types[z].label.replace(/^\S+ \S+ /, "")];
        return '<div class="opt' + (form.size === z ? " on" : "") + '" data-size="' + z + '"><span class="radio"></span><span>' + esc(lab[0]) +
          '<span class="sub">' + esc(lab[1]) + "</span></span></div>";
      }).join("") + "</div></div>";
    } else {
      h += '<div><div class="label">Tube size</div><div class="seg">' + [15, 50].map(function (z) {
        return '<div class="opt' + (form.size === z ? " on" : "") + '" data-size="' + z + '"><span class="radio"></span>' + z + " mL</div>";
      }).join("") + "</div></div>";
    }
    h += '<div><div class="label">From &rarr; To</div><div style="font-size:19px;font-weight:700;color:var(--ink)">' +
      info(src).name + " &rarr; " + info(dst).name + '</div><div class="muted" style="font-size:15px">' + W("Each tube goes to the same slot.") + "</div></div>";
    h += '<div><div class="label">' + W("Tubes") + '</div><div class="seg">' +
      '<div class="opt' + (form.all ? " on" : "") + '" data-all="1"><span class="radio"></span>All ' + total + "</div>" +
      '<div class="opt' + (form.all ? "" : " on") + (allOnly ? ' off"' : '" data-all="0"') + '><span class="radio"></span>Choose slots</div></div>' +
      (SRC.allOnly ? '<div class="muted" style="font-size:15px;margin-top:6px">The demo moves all tubes.</div>' : "") + "</div>";
    h += '<div><div class="label">Loads</div><div class="seg">' + [1, 2].map(function (z) {
      return '<div class="opt' + (form.loads === z ? " on" : "") + (allOnly && z === 2 ? ' off"' : '" data-loads="' + z + '"') + '><span class="radio"></span>' + z +
        W(z === 1 ? " rack" : " racks, swap between") + "</div>";
    }).join("") + "</div></div>";
    h += '<div><div class="label">Operator</div><input class="input" id="operator" value="' + esc(SRC.allOnly ? "Demo" : form.operator) + '"' +
      (SRC.allOnly ? " disabled" : "") + ' placeholder="Name or number"></div>';
    h += "</div>";
    h += '<div class="panel panel-pad stack"><div class="label">' + W(form.all ? "All tubes move" : "Tap the tubes to move (" + n + " chosen)") + "</div>";
    var unused = it && info(src).used.length < info(src).nx * info(src).ny;
    var box = it ? [290, 400] : null;
    h += '<div class="racks-row">' +
      rackHTML(src, { slot: form.size === 15 ? 50 : 58, gap: 6, box: box, pick: !form.all, fill: form.all ? "sel" : "full", states: form.all ? {} : st, title: "From: " + info(src).name }) +
      rackHTML(dst, { slot: form.size === 15 ? 50 : 58, gap: 6, box: it && !form.all ? [200, 300] : box, fill: "empty", states: form.all ? {} : tg, title: "To: " + info(dst).name }) + "</div>";
    h += legend((form.all ? ["sel", "empty", "a1"] : ["full", "sel", "a1"]).concat(unused ? ["unused"] : [])) + "</div></div>";
    $("main").innerHTML = h;
    var jr = S && S.job_refused;
    if (jr && refusedSeen !== jr.job_id) {
      $("overlay").innerHTML = '<div class="scrim"></div><section class="dialog notice" role="alertdialog" data-kind="refused">' +
        '<div class="dialog-head">' + icon("notice") + "Layout not usable for this job</div>" +
        '<div class="dialog-body one"><div><h2>' + esc(jr.layout) + ": nothing moved</h2><ul class=\"lay-probs\">" +
        jr.problems.map(function (p) { return "<li>" + esc(p.text) + "</li>"; }).join("") + "</ul></div></div>" +
        '<div class="dialog-foot">' + btn("layout", { label: "Open layout" }) + '<span class="spacer"></span>' + btn("closerefused", { cls: "primary", label: "Close" }) + "</div></section>";
    }
    $("foot").innerHTML = (SRC.demo ? "" : btn("history", { label: "Past jobs" })) + (SRC.demo && !(SRC.layouts && SRC.layouts()) ? "" :
      '<button class="btn lay-btn" data-act="layout">' + icon("grid") + '<span><small>Layout</small><b class="nm">' + esc(layName(cellOf(form.size))) + "</b></span></button>") +
      '<span class="hint">' + W("The camera checks the racks before anything moves.") + '</span><span class="spacer"></span>' +
      btn("check_job", { cls: "primary", label: "Check and start", disabled: !form.all && n === 0 });
  }

  function checkItems(check) {
    var names = { racks: W("Racks in place"), tube_size: "Tube size", tubes_to_move: "Tubes to move",
      destination_slots: "Destination slots", not_seen: "Not seen yet", gripper: "Gripper", arm: "Arm",
      item_type: "Item type", items_to_move: W("Tubes to move") };
    if (!check) return '<div class="muted">The camera is checking&hellip;</div>';
    return '<ul class="checks">' + check.items.map(function (it) {
      var ok = it.result === "pass", later = it.result === "later";
      return '<li><span class="mark ' + (ok ? "ok" : later ? "info" : "fix") + '">' + icon(ok ? "check" : later ? "eye" : "noticeLine") + "</span>" +
        '<div><div class="what">' + esc(names[it.name] || it.name) + '</div><div class="detail">' + esc(it.detail) + "</div></div>" +
        '<span class="verdict ' + (ok ? "ok" : "fix") + '">' + (ok ? "Pass" : later ? "Later" : "Fix") + "</span></li>";
    }).join("") + "</ul>";
  }

  function checkScreen() {
    header(2);
    var q = S.question, chk = q && q.check ? q.check : (S.prechecks || []).slice(-1)[0];
    var src = S.src, dst = S.dst, sel = {};
    (S.racks.chosen || []).forEach(function (n) { sel[n] = "sel"; });
    var h = '<div class="cols" style="grid-template-columns:minmax(0,1fr) 560px">';
    h += '<div class="panel panel-pad scroll"><div class="big-title">' +
      (!chk ? "Checking before start" : chk.result === "pass" ? "Ready to start" : "Something to fix before start") + "</div>" + checkItems(chk) + "</div>";
    h += '<div class="panel panel-pad stack"><div class="label">Job ' + esc(S.job.job_id) + "</div>" +
      '<div class="racks-row">' + rackHTML(src, { slot: 34, gap: 5, box: [200, 300], fill: "full", states: sel }) + rackHTML(dst, { slot: 34, gap: 5, box: [200, 300], fill: "empty" }) + "</div>" +
      legend(["full", "sel", "empty"].concat(S.item && info(src) && info(src).used && info(src).used.length < info(src).nx * info(src).ny ? ["unused"] : [])) + "</div></div>";
    setHTML("main", h);
    var f = '<span class="hint">The robot does not move during the check.</span><span class="spacer"></span>';
    if (q) {
      var order = ["back", "start_anyway", "check_again", "start"];
      f += q.buttons.slice().sort(function (a, b) { return order.indexOf(a) - order.indexOf(b); }).map(function (b) { return btn(b); }).join("");
    }
    setHTML("foot", f);
  }

  function liveScreen() {
    header(3);
    var p = S.progress, cur = S.current, rk = S.racks;
    var steps = [["look", "Look", "eye"], ["grasp", "Grasp", "grip"], ["carry", "Carry", "carry"], ["place", "Place", "place"]];
    if (!$("camimg")) {
      $("main").innerHTML = '<div class="cols" style="grid-template-columns:640px minmax(0,1fr)">' +
        (SRC.liveHTML ? '<div class="stack"><div class="cam" style="height:400px">' + SRC.liveHTML() :
          '<div class="stack"><div class="cam tap" style="height:400px" data-act="bigview"><img id="camimg" data-live="small" alt="Live view of the cell" src="/api/frame.jpg?n=' + frameN + '">') +
        '<div class="cam-tag"><span class="rec"></span>Live view, from the front of the table</div>' +
        (SRC.liveHTML ? "" : '<span class="cam-open">' + icon("expand") + "Full screen</span>") + "</div>" + '<div id="nowpanel"></div></div>' +
        '<div class="stack" style="min-width:0" id="rightpanel"></div></div>';
    }
    var h = "";
    h += '<div class="panel panel-pad" style="display:flex;align-items:center;gap:16px;padding:12px 16px">' +
      '<div style="min-width:118px"><div class="label" style="margin:0">Now</div><div style="font-size:24px;font-weight:800;color:var(--ink)" id="nowtube">' +
      (cur ? esc(cur.from) + " &rarr; " + esc(cur.to) : "&ndash;") + "</div></div>" +
      '<div class="steps4">' + steps.map(function (s) {
        return '<div class="' + (cur && cur.step === s[0] ? "cur" : "") + '">' + icon(s[2]) + s[1] + "</div>";
      }).join("") + "</div></div>";
    if (S.item) {                                     // step 8: the cell's look after each place, and its recoveries
      var a = S.activity;
      h += '<div class="panel activity' + (a && a.look && a.look !== "seated" ? " warn" : "") + '" id="activity">' + icon("eye") +
        "<span>" + (a ? '<span class="num muted">' + esc(a.wall || "") + "</span> " + esc(a.text) : "Look after place: none yet") + "</span></div>";
    }
    $("nowpanel").innerHTML = h;
    h = '<div class="panel panel-pad" style="padding:10px 18px"><div style="display:flex;align-items:baseline;gap:14px">' +
      '<span class="num" style="font-size:44px;font-weight:800;color:var(--ink);line-height:1" id="done">' + p.done +
      '<span style="font-size:26px;color:var(--muted)"> of ' + p.total + '</span></span><span style="font-size:18px;font-weight:600">' + W("tubes done") + "</span>" +
      '<span class="num muted" style="margin-left:auto;text-align:right;font-size:16px">Working <b style="color:var(--ink)">' + fmt(S.working_s) +
      "</b><br>Waited <b style=\"color:var(--ink)\">" + fmt(S.waited_s) + "</b></span></div>" +
      '<div class="bar"><div style="width:' + (p.total ? 100 * p.done / p.total : 0) + '%"></div></div>' +
      '<div style="display:flex;align-items:baseline"><span class="num muted" style="font-size:15px">' + p.moved + " moved &middot; " + (p.done - p.moved) + " not moved" +
      (p.loads > 1 ? " &middot; load " + p.load + " of " + p.loads : "") + "</span>" + timeLeft() + "</div></div>";
    h += '<div class="panel panel-pad" style="padding:14px 16px;flex:1;display:flex;flex-direction:column;justify-content:space-between">';
    var big = RACKS[S.src] ? RACKS[S.src].numbers === 6 : false, lb = [150, 200];
    h += '<div class="racks-row" style="justify-content:space-between;flex-wrap:nowrap">' +
      rackHTML(S.src, { slot: big ? 26 : 38, gap: big ? 3 : 4, box: lb, states: rk.src, marks: rk.marks.src, title: "From: " + info(S.src).name }) +
      rackHTML(S.dst, { slot: big ? 26 : 38, gap: big ? 3 : 4, box: lb, states: rk.dst, marks: rk.marks.dst, title: "To: " + info(S.dst).name }) +
      legend(["full", "taken", "placed", "now", "notice", "foreign"]).replace('class="legend"', 'class="legend col"') + "</div>";
    // the newest two messages, one line each; a tap shows one in full
    var ms = (S.messages || []).filter(function (m) { return m.level !== "attention"; }).slice(-2).reverse();
    h += '<div style="border-top:1px solid var(--line-soft);margin-top:8px;padding-top:8px"><div class="label" style="margin-bottom:4px">Messages</div><div class="feed">' +
      (ms.length ? ms.map(function (m) {
        var ic = m.level === "stop" ? "stopLine" : m.level === "notice" ? "noticeLine" : "info";
        return '<div class="item" data-msg="' + esc(m.id) + '"><span class="t num">' + esc(m.wall) + '</span><span class="tag ' + m.level + '">' + icon(ic) + esc(m.id) +
          '</span><span class="line1">' + esc(m.title) + '</span><span class="more">' + icon("more") + "</span></div>";
      }).join("") : '<div class="muted">None</div>') + "</div></div></div>";
    $("rightpanel").innerHTML = h;
    var f = "";
    if (S.state === "paused") f = '<span class="hint">Paused at a safe position.</span><span class="spacer"></span>';
    else if (SRC.demo) f = btn("pause", { cls: "", label: "Pause" }) + '<span class="hint">' + W((SRC.canStop ? "Pause or Stop take" : "Pause takes") +
      " effect before the next tube.") + '</span><span class="spacer"></span>' + (SRC.canStop ? btn("stopjob", { cls: "stop", label: "Stop" }) : "") +
      '<button class="btn" data-act="speed">' + icon("run") + "Speed &times;" + SRC.speed() + "</button>";
    else f = btn("pause", { cls: "", label: "Pause" }) + '<span class="hint">' + W("Pause or Stop take effect before the next tube.") + '</span><span class="spacer"></span>' +
      btn("stopjob", { cls: "stop", label: "Stop" });
    setHTML("foot", f);
  }

  /* Time remaining: the server's estimate (server.py time_left), a dash while the robot is paused or stopped. */
  function timeLeft() {
    var L = S.left;
    return '<span class="left" id="timeleft">' + (L ? "<span>About " + L.min + " min left</span><span class=\"muted\">&middot;</span><span>Finish about " + esc(L.finish) + "</span>"
      : '<span>Time left &mdash;</span><span class="muted">&middot;</span><span>Finish &mdash;</span>') + "</span>";
  }

  function fmt(s) { s = Math.round(s || 0); return s >= 60 ? Math.floor(s / 60) + " min " + ("0" + s % 60).slice(-2) + " s" : s + " s"; }

  function facts(m) {
    var todo = m.you_do;
    if (typeof todo === "string") todo = [todo];
    return '<dl class="facts"><dt>What happened</dt><dd>' + esc(m.happened) + "</dd><dt>What the robot did</dt><dd>" + esc(m.robot_did) +
      "</dd><dt>What you do</dt><dd><ol>" + todo.map(function (x) { return "<li>" + esc(x) + "</li>"; }).join("") + "</ol></dd></dl>";
  }
  function whereRack(m, slot) {
    if (!m || !m.where || !info(m.where.rack)) return "";
    var st = {}, mk = {};
    st[m.where.slot] = "full"; mk[m.where.slot] = "stopmark";
    return '<div class="where-racks">' + rackHTML(m.where.rack, { slot: slot || 28, gap: 4, box: [300, 190], fill: "dim", states: st, marks: mk,
      title: info(m.where.rack).name + " · " + m.where.slot }) + "</div>";
  }
  /* A small live picture of the cell, so the operator sees the arm while answering. */
  function miniCam() {
    if (SRC.miniHTML) return '<div class="minicam">' + SRC.miniHTML() + "<span>Live view</span></div>";
    return '<div class="minicam"><img data-live="small" alt="Live view of the cell" src="/api/frame.jpg?n=' + frameN + '"><span>Live view</span></div>';
  }

  function dialog(q) {
    var m = q.message, cls, head, body, foot = q.buttons.map(function (b) { return btn(b); });
    if (q.kind === "paused") {
      cls = "paused"; head = icon("pause") + "Paused";
      body = '<div class="dialog-body one"><div><h2>The robot is paused</h2><div class="waitnote">' + icon("info") +
        W("It finished the last tube and waits at a safe position. Resume moves on to the next tube.") + "</div></div></div>";
    } else if (q.kind === "area_clear") {
      cls = "ask"; head = icon("info") + "Before the robot moves";
      body = '<div class="dialog-body live"><div><h2>Area clear?</h2><div class="waitnote">' + icon("info") +
        "Hands, tools and other objects out of the robot's reach. After Continue the robot moves slowly to its look position first.</div></div>" +
        '<div class="side">' + miniCam() + "</div></div>";
    } else {
      cls = q.kind === "swap" || q.kind === "attention" ? "attention" : "stop";
      head = icon(cls === "stop" ? "stop" : "notice") + (cls === "stop" ? "Stopped · needs you" : "Needs you") +
        '<span class="where num">' + esc(m ? m.wall : "") + (m && m.line ? " · " + W("Tube") + " " + m.line + " of " + S.progress.total : "") + "</span>";
      var wr = q.kind === "held" ? "" : whereRack(m, 24);    // a held tube is in the gripper, not in its slot
      body = '<div class="dialog-body live"><div><h2>' + esc(m ? m.title : "") + "</h2>" + (m ? facts(m) : "") +
        (q.kind === "held" ? '<div class="waitnote">' + icon("info") + "The arm is locked. It will not move until you confirm the area is clear.</div>" :
          '<div class="waitnote">' + icon("info") + "The robot is holding still and will not move until you press a button.</div>") +
        '</div><div class="side">' + miniCam() + wr + "</div></div>";
    }
    var order = ["stop", "back", "skip", "start_anyway", "check_again", "tube_removed", "continue", "resume", "start"];
    foot = q.buttons.slice().sort(function (a, b) { return order.indexOf(a) - order.indexOf(b); }).map(function (b) { return btn(b); });
    $("overlay").innerHTML = '<div class="scrim"></div><section class="dialog ' + cls + '" role="alertdialog" data-kind="' + q.kind + '" data-qid="' + q.id + '">' +
      '<div class="dialog-head">' + head + "</div>" + body + '<div class="dialog-foot">' + (SRC.demo && foot.length === 1 ? '<span class="spacer"></span>' + foot[0] :     // the replay's Paused: Resume only, on the right
      foot[0] + '<span class="spacer"></span>' + foot.slice(1).join("")) + "</div></section>";
  }

  function noticeDialog() {
    var m = (S.messages || []).filter(function (x) { return x.level === "notice" && !seen[x.id]; }).slice(-1)[0];
    if (!m) return;
    $("overlay").innerHTML = '<section class="dialog notice" role="dialog" data-kind="notice" style="top:auto;bottom:110px;width:900px">' +
      '<div class="dialog-head">' + icon("notice") + "Notice &middot; the robot goes on" + '<span class="where num">' + esc(m.wall) + "</span></div>" +
      '<div class="dialog-body one"><div><h2>' + esc(m.title) + "</h2>" + facts(m) + "</div></div>" +
      '<div class="dialog-foot"><span class="spacer"></span><button class="btn primary" data-act="seen" data-id="' + m.id + '">' + icon("check") + "Seen</button></div></section>";
  }

  /* A message in full, from the feed: its time, its type, what happened, what the robot did and the operator's answer. */
  function messageDetail(id) {
    var m = (S.messages || []).filter(function (x) { return x.id === id; })[0];
    if (!m) { detail = null; return; }
    var lv = m.level === "stop" ? "stop" : m.level === "notice" ? "notice" : "";
    var ic = m.level === "stop" ? "stopLine" : m.level === "notice" ? "noticeLine" : "info";
    var where = m.where && info(m.where.rack) ? info(m.where.rack).name + " " + m.where.slot : "–";
    var ans = m.operator || (m.level === "info" ? "None needed" : "Not answered yet");
    $("overlay").innerHTML = '<div class="scrim" data-act="closemsg"></div><section class="dialog detail ' + lv + '" role="dialog" data-kind="detail">' +
      '<div class="dialog-head">' + icon(ic) + esc(m.type || m.level) + " &middot; " + esc(m.id) + '<span class="where num">' + esc(m.wall) +
      (m.line ? " · " + W("Tube") + " " + m.line : "") + "</span></div>" +
      '<div class="dialog-body one"><div><h2>' + esc(m.title) + "</h2>" +
      '<dl class="facts"><dt>Time</dt><dd class="num">' + esc(m.wall) + "</dd><dt>Type</dt><dd>" + esc(m.type || m.level) + "</dd>" +
      "<dt>Where</dt><dd>" + esc(where) + "</dd><dt>What happened</dt><dd>" + esc(m.happened) + "</dd>" +
      "<dt>What the robot did</dt><dd>" + esc(m.robot_did) + "</dd><dt>Operator's answer</dt><dd>" + esc(ans) + "</dd></dl></div></div>" +
      '<div class="dialog-foot"><span class="spacer"></span>' + btn("closemsg") + "</div></section>";
  }

  /* The live view full screen, over the Run screen. A tap anywhere, or Close, returns. */
  function showBig(on) {
    var el = $("bigview");
    if (!on) { if (big) { big = false; el.hidden = true; el.innerHTML = ""; } return; }
    big = true;
    el.innerHTML = '<div class="big-head"><span class="rec"></span>Live view, from the front of the table<span class="spacer"></span>' +
      btn("closeview") + '</div><img data-live="big" alt="Live view of the cell, full screen" src="/api/frame.jpg?size=big&n=' + frameN + '">';
    el.setAttribute("data-act", "closeview");
    el.hidden = false;
  }

  /* Past jobs, newest first, read by the server from the reports folder. */
  var HIST_END = { done: "Done", stopped: "Stopped", cancelled: "Not started" };
  function historyScreen() {
    header(0);
    $("main").innerHTML = '<div class="starting">Reading the reports&hellip;</div>';
    $("foot").innerHTML = btn("tojob", { label: "Back" }) + '<span class="spacer"></span>';
    fetch("/api/history").then(function (r) { return r.json(); }).then(function (d) {
      if (view !== "history") return;
      var jobs = d.jobs || [];
      var h = '<div class="stack" style="height:100%"><div class="big-title" style="margin:0">Past jobs <span class="muted" style="font-size:18px;font-weight:600">' +
        jobs.length + (jobs.length === 1 ? " job" : " jobs") + ", newest first</span></div>";
      var anyItem = jobs.some(function (j) { return j.item; });
      h += '<div class="panel scroll" style="flex:1">' + (jobs.length ? '<table class="tubes hist-table"><thead><tr><th>Job</th><th>Date</th><th>Time</th><th>' + (anyItem ? "Item" : "Tube size") + "</th>" +
        '<th class="r">Moved</th><th>Result</th><th>Operator</th><th></th></tr></thead><tbody>' + jobs.map(function (j) {
          var t = (j.started || "").split("T");
          return '<tr data-past="' + esc(j.folder) + '"><td><b>' + esc(j.job_id) + "</b></td><td class=\"num\">" + esc(t[0] || "–") + '</td><td class="num">' +
            esc((t[1] || "").slice(0, 5) || "–") + "</td><td>" + esc(j.item || (j.tube_size_ml + (anyItem ? " mL tube" : " mL"))) + '</td><td class="r num">' + j.moved + " of " + j.planned + "</td><td>" +
            esc(HIST_END[j.end] || j.end || "–") + "</td><td>" + esc(j.operator || "–") + '</td><td class="open">Open ' + icon("more") + "</td></tr>";
        }).join("") + "</tbody></table>" : '<div class="empty-note">No jobs yet.</div>') + "</div></div>";
      $("main").innerHTML = h;
    });
  }
  function openPast(folder) {
    fetch("/reports/" + encodeURIComponent(folder) + "/report.json").then(function (r) { return r.json(); }).then(function (rep) {
      view = { report: rep, folder: folder };
      render();
    });
  }

  function reportScreen(r, folder, current) {
    KIND = r.item || null;
    if (r.holders) Object.keys(r.holders).forEach(function (k) { if (!HOLD[k]) HOLD[k] = { name: r.holders[k].name }; });
    header(current ? 4 : 0);
    var s = r.summary, id = r.job.job_id;
    var total = Math.round(s.job_s || 0), work = Math.min(total, Math.round(s.working_s || 0));
    var tiles = [["t-done", "checkCircle", "Moved", s.moved + "<small> of " + s.planned + "</small>"], ["", "dash", "Not moved", s.not_moved],
      ["t-notice", "noticeLine", "Notices", s.notices], ["t-stop", "stopLine", "Stops", s.stops],
      ["", "run", "Working time", fmt(work)], ["", "pause", "Waited for you", fmt(total - work)]];
    var h = '<div class="stack" style="height:100%"><div class="tiles" style="grid-template-columns:repeat(6,1fr)">' + tiles.map(function (t) {
      return '<div class="tile ' + t[0] + '"><div class="cap">' + icon(t[1]) + t[2] + '</div><div class="big num' + (/time|Waited/.test(t[2]) ? " t" : "") + '">' + t[3] + "</div></div>";
    }).join("") + "</div>";
    var byId = {};
    r.messages.forEach(function (m) { byId[m.id] = m; });
    var res = { moved: "Moved", not_moved: "Not moved", unconfirmed: "Placed, not confirmed" };
    var LOOK = { seated: "Seated", not_seated: "Not seated", not_placed: "Slot empty", unclear: "Not clear" };
    function look(t) {                                 // step 8: the cell's look after the place (the last one)
      var ls = t.attempts.map(function (a) { return a.after_place; }).filter(function (x) { return x; });
      if (!ls.length) return "–";
      var n = ls.reduce(function (a, x) { return a + (x.looks || 1); }, 0), st = ls[ls.length - 1].state;
      return (LOOK[st] || st) + (n > 1 ? " (" + n + " looks)" : "");
    }
    h += '<div class="panel scroll" style="flex:1"><table class="tubes"><thead><tr><th>#</th><th>From</th><th>To</th><th>Ended in</th><th>Result</th>' +
      (r.item ? "<th>Look after place</th>" : "") + '<th class="r">Time</th><th>Message</th><th>Notes</th></tr></thead><tbody>' +
      r.tubes.map(function (t) {
        var fin = t.final ? (RACKS[t.final.rack] ? RACKS[t.final.rack].name.replace(/ \d+ mL/, "") : info(t.final.rack) ? info(t.final.rack).name.split(" ")[0] : t.final.rack) + " " + t.final.slot : "–";
        var lv = t.messages.map(function (k) { return byId[k] ? byId[k].level : ""; });
        var cls = lv.indexOf("stop") >= 0 ? "flag-stop" : (lv.indexOf("notice") >= 0 || t.result !== "moved" ? "flag" : "");
        return '<tr class="' + cls + '"><td>' + t.line + "</td><td>" + t.from.slot + "</td><td>" + t.to.slot + "</td><td>" + esc(fin) + "</td><td>" + res[t.result] +
          (r.item ? "</td><td>" + esc(look(t)) : "") +
          '</td><td class="r num">' + t.cell_time_s.toFixed(1) + " s</td><td>" + t.messages.join(", ") + "</td><td>" + esc(t.note) + "</td></tr>";
      }).join("") + "</tbody></table></div></div>";
    if (!current) {                                          // a past job, from the history
      var when = (r.started || "").replace("T", " ").slice(0, 16);
      h = '<div class="stack" style="height:100%;gap:12px"><div class="big-title" style="margin:0">' + esc(id) +
        ' <span class="muted" style="font-size:18px;font-weight:600">' + esc(when) + " &middot; " + esc(r.item ? r.item.label : r.job.tube_size_ml + " mL") + " &middot; " +
        esc(HIST_END[r.end] || r.end || "") + "</span></div>" + h.replace('class="stack" style="height:100%"', 'class="stack" style="flex:1;min-height:0"') + "</div>";
    }
    $("main").innerHTML = h;
    var base = SRC.reportBase(folder), L = SRC.reportLinks ? SRC.reportLinks(r) :          // the page's own files (the demo)
      { html: base + "report.html", csv: base + encodeURIComponent(id) + ".csv", json: base + "report.json" };
    $("foot").innerHTML = (current ? "" : btn("tohistory")) + '<div class="dl">' +
      '<a class="btn" data-act="print" href="' + L.html + '" target="_blank">' + icon("print") + "Printable report</a>" +
      '<a class="btn" data-act="csv" href="' + L.csv + '" download="' + esc(id) + '.csv">' + icon("download") + "Spreadsheet (CSV)</a>" +
      '<a class="btn" data-act="json" href="' + L.json + '" download="report.json">' + icon("download") + "Data (JSON)</a></div>" +
      '<span class="spacer"></span>' + (current ? btn("new", { cls: "primary", label: "New job" }) : "");
  }

  /* ---------- Step L1 (D106): the Layout screen (docs/T035-design.md §14). A top view of the table as the operator at
     its front edge sees it (+x right, +y away), the robot's base in the middle, the 16 marked spots (1 to 8 near, 9 to
     16 far), the cell's holders as tiles to scale. Drag a tile onto a spot, or tap a tile and then a spot; a tile
     dropped on a taken spot swaps places with the holder there. Check layout asks the server, which checks it with the
     random-layout tool's rules for the chosen item; Save stores it by name; Use for job sets the job's layout. ---------- */
  var LAY = { info: null, cell: "items", work: null, sel: null, forType: null, check: null, checkFor: null, name: "", msg: null, drag: null };
  form.layout = { items: null, tubes: null };          // the job's layout per cell, by name (null: the built-in one)
  var TK = 390, TPX = 0;                                // px per m on the table drawing; set in layoutScreen
  function cellOf(size) { return typeof size === "number" ? "tubes" : "items"; }
  function pickOnly() { return !!(SRC.demo && SRC.fixedLayouts); }   // the demo: its recorded layouts only, nothing moved
  function layName(c) { return form.layout[c] || (LAY.info ? LAY.info.cells[c].builtin.name : "Standard layout"); }
  function loadLayouts(then) {
    (SRC.get ? SRC.get("/api/layouts") : fetch("/api/layouts").then(function (r) { return r.json(); }))
      .then(function (d) { LAY.info = d; if (then) then(); });
  }
  function copyLayout(l) { return { name: l.name, cell: l.cell, holders: JSON.parse(JSON.stringify(l.holders)), built_in: !!l.built_in }; }
  function openLayout() {
    LAY.cell = cellOf(form.size); LAY.forType = String(form.size); LAY.sel = null; LAY.msg = null;
    loadLayouts(function () {
      var c = LAY.cell, want = layName(c), all = [LAY.info.cells[c].builtin].concat(LAY.info.saved.filter(function (l) { return l.cell === c; }));
      LAY.work = copyLayout(all.filter(function (l) { return l.name === want; })[0] || all[0]);
      LAY.check = null; LAY.name = LAY.work.built_in ? "" : LAY.work.name;
      view = "layout"; render();
    });
  }
  function workKey() { return JSON.stringify(LAY.work.holders) + "|" + LAY.forType; }
  function spotXY(id) { var s = LAY.info.spots.filter(function (x) { return x.id === id; })[0]; return s ? s.xy : null; }
  function placeXY(h) {
    var p = LAY.work.holders[h], d = LAY.info.cells[LAY.cell].holders[h];
    if (p === "built-in") return d.builtin_xy;
    if (typeof p === "string") return spotXY(p);
    return p || null;
  }
  function placeWords(h) {
    var p = LAY.work.holders[h];
    if (p === "built-in") return "Standard place";
    if (typeof p === "string") { var s = LAY.info.spots.filter(function (x) { return x.id === p; })[0]; return "Spot " + s.number; }
    return p ? "Measured place" : "No place";
  }
  function px(xy) { return [(xy[0] + TPX) * TK, (TPX - xy[1]) * TK]; }
  function underTile(xy, except) {                     // a spot whose drawn circle (12 px) touches another holder's tile
    var hs = LAY.info.cells[LAY.cell].holders, m = 14 / TK;
    return Object.keys(hs).some(function (h) {
      if (h === except) return false;
      var q = placeXY(h), d = hs[h].size_xy;
      return !!q && Math.abs(xy[0] - q[0]) < d[0] / 2 + m && Math.abs(xy[1] - q[1]) < d[1] / 2 + m;
    });
  }
  function holderOf(spot) {                            // the holder on a spot: named there, or at a place on it
    var hs = LAY.work.holders, xy = spotXY(spot);      // (an item holder's built-in place is a spot)
    return Object.keys(hs).filter(function (h) {
      if (hs[h] === spot) return true;
      var q = placeXY(h);
      return !!(q && xy && Math.hypot(q[0] - xy[0], q[1] - xy[1]) < 0.002);
    })[0] || null;
  }
  function moveTo(h, spot) {                            // a holder onto a spot; the holder there takes its old place
    var other = holderOf(spot);
    if (other === h) return;
    if (other) LAY.work.holders[other] = LAY.work.holders[h];
    LAY.work.holders[h] = spot;
    LAY.work.built_in = false; LAY.check = null; LAY.msg = null;
  }
  function typeLabel(z) { var t = LAY.info.cells[LAY.cell].types[z]; return t ? t.label : z; }
  function pairOf() { var t = LAY.info.cells[LAY.cell].types[LAY.forType]; return t ? t.racks : []; }
  function tableHTML() {
    var info = LAY.info, half = info.table_half_m, size = 2 * half * TK, pr = pairOf(), bad = {};
    var chk = LAY.check && LAY.check.key === workKey() ? LAY.check : null;
    if (chk && chk.problems) chk.problems.forEach(function (p) { (p.holders || []).forEach(function (h) { bad[h] = true; }); });
    var h = '<div class="table-top" id="tabletop" style="width:' + size + "px;height:" + size + 'px">';
    var c = px([0, 0]);
    h += '<div class="reach" style="left:' + (c[0] - 0.78 * TK) + "px;top:" + (c[1] - 0.78 * TK) + "px;width:" + 1.56 * TK + "px;height:" + 1.56 * TK + 'px"></div>';
    h += '<div class="robot" style="left:' + (c[0] - 0.09 * TK) + "px;top:" + (c[1] - 0.09 * TK) + "px;width:" + 0.18 * TK + "px;height:" + 0.18 * TK + 'px">Robot</div>';
    info.spots.forEach(function (s) {
      if (LAY.sel && (holderOf(s.id) || underTile(s.xy, LAY.sel))) return;   // a holder chosen: only the free spots
                                                       // not under another holder (a swap is a drag)
      var p = px(s.xy);
      // a 48 px touch area around a 24 px drawn circle: the near and far spots of a direction are 8 cm (about
      // 30 px) apart, so their circles do not overlap (their touch areas do: the nearest spot to the tap is taken)
      h += '<div class="spot' + (LAY.sel ? " can" : "") + " " + s.ring + '" data-spot="' + s.id + '" style="left:' + (p[0] - 24) + "px;top:" + (p[1] - 24) + 'px" title="Spot ' + s.number + '"><span>' + s.number + "</span></div>";
    });
    var hs = info.cells[LAY.cell].holders;
    Object.keys(hs).forEach(function (k) {
      var d = hs[k], xy = placeXY(k);
      if (!xy) return;
      var p = px(xy), w = d.size_xy[0] * TK, hh = d.size_xy[1] * TK;
      var short = d.name.replace(/^Source /, "").replace(/^Destination /, "").replace(/^Spare /, "");
      var small = hh < 44 || w < 60;                   // a vial rack: two short words that fit its tile
      if (small) short = TILE_WORD[d.type] || short;
      h += '<div class="tile ' + d.role + (small ? " small" : "") + (pickOnly() ? " fixed" : "") + (pr.indexOf(k) >= 0 ? " job" : "") + (LAY.sel === k ? " picked" : "") + (bad[k] ? " bad" : "") +
        '" data-holder="' + k + '" style="left:' + (p[0] - w / 2) + "px;top:" + (p[1] - hh / 2) + "px;width:" + w + "px;height:" + hh + 'px">' +
        '<span class="role">' + (d.role === "source" ? "From" : d.role === "spare" ? "Spare" : "To") + "</span><span class=\"nm\">" + esc(short) + "</span></div>";
    });
    return h + '<div class="edge">Front of the table: you stand here</div></div>';
  }
  function checkHTML() {
    var chk = LAY.check && LAY.check.key === workKey() ? LAY.check : null;
    if (!chk) return '<div class="lay-result idle">' + icon("info") + "<div><b>Not checked yet</b><div class=\"muted\">Check the layout for " + esc(typeLabel(LAY.forType)) + "s before you use it.</div></div></div>";
    if (chk.state === "checking") return '<div class="lay-result busy">' + icon("scan") + "<div><b>Checking&hellip;</b><div class=\"muted\">The robot plans every move of the job and looks from its waiting pose. This usually takes under a minute; nothing moves.</div></div></div>";
    if (chk.result === "pass") return '<div class="lay-result pass">' + icon("checkCircle") + "<div><b>Pass</b><div class=\"muted\">Every holder is in reach and has room, the camera sees every slot of the job, and the robot found a safe path for every move.</div></div></div>";
    return '<div class="lay-result fail">' + icon("noticeLine") + "<div><b>" + (chk.problems.length === 1 ? "One problem" : chk.problems.length + " problems") + "</b><ul>" +
      chk.problems.map(function (p) { return "<li>" + esc(p.text) + "</li>"; }).join("") + "</ul></div></div>";
  }
  var TILE_WORD = { rackSBS24: "vials", plateB100: "100 mL", plateB250: "250 mL", rack15: "15 mL", rack50: "50 mL" };
  function sameLayout(a, b) {                          // the same holder places (built-in or a spot, or the same x, y)
    var ka = Object.keys(a), kb = Object.keys(b);
    return ka.length === kb.length && ka.every(function (k) { return JSON.stringify(a[k]) === JSON.stringify(b[k]); });
  }
  function layoutScreen() {
    header(0);
    if (!LAY.info || !LAY.work) { $("main").innerHTML = '<div class="starting">Reading the layouts&hellip;</div>'; return; }
    var lc = S && S.layout_check;
    if (LAY.check && lc && lc.id === LAY.check.id && lc.state === "done") { LAY.check.state = "done"; LAY.check.result = lc.result; LAY.check.problems = lc.problems; }
    var avail = 800 - 64 - 96 - 36 - 8;
    TPX = LAY.info.table_half_m; TK = avail / (2 * TPX);
    var c = LAY.cell, list = [LAY.info.cells[c].builtin].concat(LAY.info.saved.filter(function (l) { return l.cell === c; }));
    var h = '<div class="cols" style="grid-template-columns:' + Math.round(2 * TPX * TK) + 'px minmax(0,1fr)">' + tableHTML();
    h += '<div class="stack lay-side">';
    // the demo (pickOnly) opens Layout from a job type, so its cell is fixed: no "Holders for" switch, and an item
    // job's Layout screen names no tube racks (owner 17 Dec; the browser check's word rule)
    h += '<div class="panel panel-pad">' + (pickOnly() ? "" : '<div class="label">Holders for</div><div class="seg">' +
      '<div class="opt' + (c === "items" ? " on" : "") + '" data-laycell="items"><span class="radio"></span>Bottles and vials</div>' +
      '<div class="opt' + (c === "tubes" ? " on" : "") + '" data-laycell="tubes"><span class="radio"></span>Tube racks</div></div>') +
      '<div class="label"' + (pickOnly() ? "" : ' style="margin-top:12px"') + '>Saved layouts</div><div class="lay-list">' +
      (pickOnly() || list.some(function (l) { return sameLayout(l.holders, LAY.work.holders); }) ? "" :
        '<div class="opt on changed"><span class="radio"></span>Changed, not saved</div>') + list.map(function (l) {
        return '<div class="opt' + (sameLayout(l.holders, LAY.work.holders) ? " on" : "") + '" data-layname="' + esc(l.name) + '"><span class="radio"></span>' +
          (l.where ? '<span class="nm2">' + esc(l.name) + '<span class="where">' + esc(l.where) + "</span></span>" : esc(l.name)) +
          (l.built_in ? '<span class="sub">&nbsp;built in</span>' : "") + "</div>";
      }).join("") + "</div></div>";
    var types = LAY.info.cells[c].types;
    h += '<div class="panel panel-pad"><div class="label">Check for</div><div class="seg">' + Object.keys(types).map(function (z) {
      return '<div class="opt' + (LAY.forType === z ? " on" : "") + '" data-layfor="' + z + '"><span class="radio"></span>' + esc(types[z].label.replace(/ (bottle|cryovial|tube)$/, "")) + "</div>";
    }).join("") + "</div>" + checkHTML() + "</div>";
    h += '<div class="panel panel-pad lay-sel">' + (pickOnly() ? '<div class="muted lay-real">On the real cell, you place the holders anywhere and the robot checks them.</div>' : LAY.sel ? "<b>" + esc(LAY.info.cells[c].holders[LAY.sel].name) + "</b> &middot; " + placeWords(LAY.sel) +
      '<div class="muted">Tap a free spot to move it there, or drag it onto another holder to swap them.</div>' : '<div class="muted">Drag a holder onto a spot, or tap a holder and then a spot. Highlighted: the holders of the job.</div>') + "</div>";
    if (LAY.msg) h += '<div class="lay-msg">' + esc(LAY.msg) + "</div>";
    h += "</div></div>";
    $("main").innerHTML = h;
    var chk = LAY.check && LAY.check.key === workKey() ? LAY.check : null, busy = chk && chk.state === "checking";
    var passed = chk && chk.result === "pass";
    $("foot").innerHTML = btn("tojob", { label: "Back" }) + (SRC.demo ? "" :                 // the demo saves nothing
      '<input class="input lay-name" id="layname" placeholder="Name to save" value="' + esc(LAY.name) + '">' +
      btn("laysave", { label: "Save", disabled: busy })) + '<span class="spacer"></span>' +
      btn("laycheck", { cls: passed ? "" : "primary", label: "Check layout", disabled: busy }) +
      btn("layuse", { cls: passed ? "primary" : "", label: "Use for job", disabled: busy || !(passed || LAY.work.built_in) });
  }
  function layoutCheck() {
    var body = { layout: { format: "labware-layout/1", name: LAY.work.name, cell: LAY.cell, holders: LAY.work.holders } };
    if (LAY.cell === "tubes") body.tube_size_ml = +LAY.forType; else body.item = LAY.forType;
    var k = workKey();
    LAY.check = { key: k, state: "checking" }; LAY.msg = null; render();
    post("/api/layout/check", body).then(function (r) {
      if (r.error) { LAY.check = null; LAY.msg = "The check could not start: " + r.error + "."; return render(); }
      LAY.check = { key: k, id: r.id, state: r.state, result: r.result, problems: r.problems };
      render();
    });
  }
  function layoutSave(then) {
    var nm = ($("layname") && $("layname").value || "").trim();
    if (!nm) { LAY.msg = "Give the layout a name first."; return render(); }
    LAY.name = nm;
    post("/api/layout/save", { layout: { format: "labware-layout/1", name: nm, cell: LAY.cell, holders: LAY.work.holders } }).then(function (r) {
      if (r.error) { LAY.msg = "Not saved: " + r.error + "."; return render(); }
      var keep = LAY.check, k0 = workKey();
      LAY.work.name = nm; LAY.work.built_in = false; LAY.msg = "Saved as “" + nm + "”.";
      loadLayouts(function () { if (keep && keep.key === k0) LAY.check = keep; if (then) then(); else render(); });
    });
  }
  function layoutUse() {
    var go = function () { form.layout[LAY.cell] = LAY.work.built_in ? null : LAY.work.name; view = null; render(); };
    if (LAY.work.built_in) return go();
    var saved = LAY.info.saved.filter(function (l) { return l.cell === LAY.cell && l.name === LAY.work.name && JSON.stringify(l.holders) === JSON.stringify(LAY.work.holders); })[0];
    if (saved) return go();
    layoutSave(go);                                    // a changed layout is saved under its name before the job uses it
  }
  function nearestSpot(clientX, clientY, freeOnly) {
    var box = $("tabletop").getBoundingClientRect();
    var x = (clientX - box.left) / scale / TK - TPX, y = TPX - (clientY - box.top) / scale / TK, best = null, bd = 0.07;
    LAY.info.spots.forEach(function (s) {
      if (freeOnly && (holderOf(s.id) || underTile(s.xy, LAY.sel))) return;
      var d = Math.hypot(s.xy[0] - x, s.xy[1] - y); if (d < bd) { bd = d; best = s.id; }
    });
    return best;
  }
  /* Drag: pointer events on a tile; the drop snaps to the nearest spot within 0.08 m of the tile's centre. */
  document.addEventListener("pointerdown", function (ev) {
    var t = ev.target.closest && ev.target.closest("[data-holder]");
    if (!t || view !== "layout" || pickOnly()) return;    // the demo: the holders stay where the layout puts them
    LAY.drag = { h: t.getAttribute("data-holder"), el: t, x0: ev.clientX, y0: ev.clientY, l0: parseFloat(t.style.left), t0: parseFloat(t.style.top), moved: false };
    t.setPointerCapture(ev.pointerId);
    ev.preventDefault();
  });
  document.addEventListener("pointermove", function (ev) {
    var d = LAY.drag;
    if (!d) return;
    var dx = (ev.clientX - d.x0) / scale, dy = (ev.clientY - d.y0) / scale;
    if (!d.moved && Math.hypot(dx, dy) < 6) return;
    d.moved = true; d.el.classList.add("dragging");
    d.el.style.left = d.l0 + dx + "px"; d.el.style.top = d.t0 + dy + "px";
  });
  document.addEventListener("pointerup", function (ev) {
    var d = LAY.drag;
    if (!d) return;
    LAY.drag = null;
    if (!d.moved) { LAY.sel = LAY.sel === d.h ? null : d.h; return render(); }
    var r = d.el.getBoundingClientRect(), box = $("tabletop").getBoundingClientRect();
    var cx = ((r.left + r.right) / 2 - box.left) / scale / TK - TPX, cy = TPX - ((r.top + r.bottom) / 2 - box.top) / scale / TK;
    var best = null, bd = 0.08;
    LAY.info.spots.forEach(function (s) { var dd = Math.hypot(s.xy[0] - cx, s.xy[1] - cy); if (dd < bd) { bd = dd; best = s.id; } });
    if (best) moveTo(d.h, best);
    LAY.sel = null;
    render();
  });

  /* ---------- Taps ---------- */
  document.addEventListener("click", function (ev) {
    var el = ev.target.closest("[data-act],[data-size],[data-all],[data-loads],[data-slot],[data-msg],[data-past],[data-spot],[data-laycell],[data-layname],[data-layfor]");
    if (!el) return;
    if (el.hasAttribute("data-spot")) {
      // the near and far spots of a direction are 8 cm apart (about 30 px): their 52 px touch areas overlap, so the
      // spot nearest to the tap point is the one taken
      if (LAY.sel && !pickOnly()) {
        var to = nearestSpot(ev.clientX, ev.clientY, true) || el.getAttribute("data-spot");
        if (!holderOf(to) && !underTile(spotXY(to), LAY.sel)) moveTo(LAY.sel, to);
        LAY.sel = null; render();
      }
      return;
    }
    if (el.hasAttribute("data-laycell")) {
      var lc = el.getAttribute("data-laycell");
      if (lc !== LAY.cell) { form.size = lc === "tubes" ? 15 : "bottle100"; form.picked = {}; openLayout(); }
      return;
    }
    if (el.hasAttribute("data-layname")) {
      var nm = el.getAttribute("data-layname"), c = LAY.cell;
      var l = [LAY.info.cells[c].builtin].concat(LAY.info.saved).filter(function (x) { return x.cell === c && x.name === nm; })[0];
      if (l) { LAY.work = copyLayout(l); LAY.check = null; LAY.sel = null; LAY.msg = null; LAY.name = l.built_in ? "" : l.name; render(); }
      return;
    }
    if (el.hasAttribute("data-layfor")) { LAY.forType = el.getAttribute("data-layfor"); form.size = isNaN(+LAY.forType) ? LAY.forType : +LAY.forType; form.picked = {}; return render(); }
    if (el.hasAttribute("data-msg")) { detail = el.getAttribute("data-msg"); return render(); }
    if (el.hasAttribute("data-past")) { openPast(el.getAttribute("data-past")); return; }
    if (el.hasAttribute("data-size")) {
      var z = el.getAttribute("data-size");
      form.size = isNaN(+z) ? z : +z; form.picked = {}; return jobScreen();
    }
    if (el.hasAttribute("data-all")) { form.all = el.getAttribute("data-all") === "1"; return jobScreen(); }
    if (el.hasAttribute("data-loads")) { form.loads = +el.getAttribute("data-loads"); return jobScreen(); }
    if (el.hasAttribute("data-slot")) {
      if (S && S.phase === "idle" && !form.all && el.closest(".pick")) {
        var n = el.getAttribute("data-slot");
        form.picked[n] = !form.picked[n];
        jobScreen();
      }
      return;
    }
    var act = el.getAttribute("data-act");
    if (act === "bigview") { showBig(true); return; }
    if (act === "closeview") { showBig(false); return; }
    if (act === "closemsg") { detail = null; return render(); }
    if (act === "history") { view = "history"; detail = null; return render(); }
    if (act === "tojob") { view = null; return render(); }
    if (act === "layout") { openLayout(); return; }
    if (act === "laycheck") { layoutCheck(); return; }
    if (act === "laysave") { layoutSave(); return; }
    if (act === "layuse") { layoutUse(); return; }
    if (act === "closerefused") { refusedSeen = S && S.job_refused ? S.job_refused.job_id : null; $("overlay").innerHTML = ""; return; }
    if (act === "tohistory") { view = "history"; return render(); }
    if (act === "check_job") {
      var op = $("operator");
      if (op) form.operator = op.value;
      var tubes = form.all ? "all" : Object.keys(form.picked).filter(function (k) { return form.picked[k]; });
      var body = { tubes: tubes, loads: form.loads, operator: form.operator, job_id: form.job_id };
      if (typeof form.size === "number") body.tube_size_ml = form.size; else body.item = form.size;
      if (!SRC.demo || (SRC.layouts && SRC.layouts())) body.layout = layName(cellOf(form.size));   // step L1: the job's layout, by name
      post("/api/job", body);
      return;
    }
    if (act === "pause") { post("/api/pause"); el.disabled = true; return; }
    if (act === "stopjob") { post("/api/stop"); el.disabled = true; return; }
    if (act === "speed" && SRC.toggleSpeed) { SRC.toggleSpeed(); el.innerHTML = icon("run") + "Speed &times;" + SRC.speed(); return; }
    if (act === "seen") { seen[el.getAttribute("data-id")] = true; $("overlay").innerHTML = ""; return; }
    if (act === "new") { post("/api/new"); return; }
    if (BUTTON[act] && S && S.question) { answer(act); el.disabled = true; }
  });
  document.addEventListener("input", function (ev) { if (ev.target.id === "operator") form.operator = ev.target.value; });

  window.TT = { form: form, state: function () { return S; }, scale: function () { return scale; } };   // for the scripted development sessions
  fit();
  poll();
  frameLoop();
})();
