/* Labware Transfer mockups: icons, rack drawings, the camera drawing and the live panel. Plain JS, no libraries. */

(function () {
  var TT = window.TT;

  /* ---------- Icons (24 x 24, drawn in the current text colour) ---------- */
  var P = {
    tube: '<path d="M9 2h6M10 2v3h4V2" fill="none" stroke="currentColor" stroke-width="2" stroke-linejoin="round"/>' +
          '<path d="M9.5 5h5v12.5a2.5 2.5 0 0 1-5 0z" fill="none" stroke="currentColor" stroke-width="2"/>' +
          '<path d="M9.5 12h5v5.5a2.5 2.5 0 0 1-5 0z" fill="currentColor"/>',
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
    camera: '<path d="M3 7.5h4l2-2.5h6l2 2.5h4v12H3z" fill="none" stroke="currentColor" stroke-width="2" stroke-linejoin="round"/><circle cx="12" cy="13" r="3.6" fill="none" stroke="currentColor" stroke-width="2"/>',
    print: '<path d="M6 9V3h12v6M6 17H3v-8h18v8h-3" fill="none" stroke="currentColor" stroke-width="2" stroke-linejoin="round"/><path d="M6 14h12v7H6z" fill="none" stroke="currentColor" stroke-width="2" stroke-linejoin="round"/>',
    download: '<path d="M12 3v12M6.5 10l5.5 5.5 5.5-5.5" fill="none" stroke="currentColor" stroke-width="2.4" stroke-linecap="round" stroke-linejoin="round"/><path d="M4 20.5h16" stroke="currentColor" stroke-width="2.4" stroke-linecap="round"/>',
    info: '<circle cx="12" cy="12" r="10" fill="none" stroke="currentColor" stroke-width="2.2"/><path d="M12 11v6" stroke="currentColor" stroke-width="2.6" stroke-linecap="round"/><circle cx="12" cy="7.4" r="1.5" fill="currentColor"/>',
    ret: '<path d="M9 5L4 10l5 5" fill="none" stroke="currentColor" stroke-width="2.4" stroke-linecap="round" stroke-linejoin="round"/><path d="M4 10h10a6 6 0 0 1 0 12h-3" fill="none" stroke="currentColor" stroke-width="2.4" stroke-linecap="round"/>',
    dash: '<path d="M6 12h12" stroke="currentColor" stroke-width="3" stroke-linecap="round"/>',
    refresh: '<path d="M20 11a8 8 0 1 0-2.3 5.7" fill="none" stroke="currentColor" stroke-width="2.4" stroke-linecap="round"/><path d="M20.5 4v7h-7" fill="none" stroke="currentColor" stroke-width="2.4" stroke-linecap="round" stroke-linejoin="round"/>',
    back: '<path d="M15 5l-7 7 7 7" fill="none" stroke="currentColor" stroke-width="2.6" stroke-linecap="round" stroke-linejoin="round"/>',
    plus: '<path d="M12 5v14M5 12h14" stroke="currentColor" stroke-width="2.6" stroke-linecap="round"/>'
  };
  TT.icon = function (name, cls) {
    return '<svg class="icon' + (cls ? " " + cls : "") + '" viewBox="0 0 24 24" aria-hidden="true">' + (P[name] || "") + "</svg>";
  };
  TT.paintIcons = function (root) {
    (root || document).querySelectorAll("i[data-i]").forEach(function (el) {
      el.outerHTML = TT.icon(el.getAttribute("data-i"), el.className);
    });
  };

  /* ---------- Rack drawing ----------
     states: { "A1": "full" | "sel" | "taken" | "placed" | "foreign" | "empty" | "empty-notice", ... }
     marks:  { "A1": "now" | "notice" | "stopmark" }; glyphs: { "A1": "✓" } */
  var GLYPH = { placed: TT.icon("check"), sel: TT.icon("check"), foreign: "!", "empty-notice": TT.icon("dash") };
  TT.rackHTML = function (rack, opt) {
    var r = TT.racks[rack], s = opt.slot || 48, gap = opt.gap || 6;
    var st = opt.states || {}, mk = opt.marks || {}, gl = opt.glyphs || {};
    var h = '<div class="rack">';
    if (opt.title !== false) {
      h += '<div class="rack-title">' + (opt.title || r.name) + (opt.count ? '<span class="count">' + opt.count + "</span>" : "") + "</div>";
    }
    h += '<div class="rack-body" style="--s:' + s + "px;--gap:" + gap + "px;grid-template-columns:22px repeat(" + r.cols + "," + s + 'px)">';
    h += "<span></span>";
    for (var j = 1; j <= r.cols; j++) h += '<span class="colh">' + j + "</span>";
    for (var i = 0; i < r.rows; i++) {
      h += '<span class="rowh">' + "ABCD"[i] + "</span>";
      for (j = 1; j <= r.cols; j++) {
        var n = "ABCD"[i] + j, c = st[n] || opt.fill || "empty";
        var g = gl[n] !== undefined ? gl[n] : (GLYPH[c] || "");
        h += '<span class="slot ' + c + (mk[n] ? " " + mk[n] : "") + '" title="' + n + '">' + g + "</span>";
      }
    }
    return h + "</div></div>";
  };

  /* Rack states of the sample job after `done` tubes; the tube at index `done` is in `step`. */
  TT.snapshot = function (done, step) {
    var src = {}, dst = {}, mk = { src: {}, dst: {} }, gl = { src: {}, dst: {} };
    TT.tubes.forEach(function (t, k) {
      if (k < done) {
        if (t.result === "moved") { src[t.from] = "taken"; dst[t.to] = "placed"; }
        else if (t.result === "returned") {
          src[t.from] = "full"; mk.src[t.from] = "notice"; gl.src[t.from] = TT.icon("ret");
          dst[t.to] = "foreign"; mk.dst[t.to] = "notice";
        } else if (t.result === "skipped") { src[t.from] = "empty-notice"; mk.src[t.from] = "notice"; }
      } else if (k === done && step) {
        var carried = step === "carry" || step === "place";
        src[t.from] = carried ? "taken" : "full"; mk.src[t.from] = carried ? "" : "now";
        if (carried) mk.dst[t.to] = "now";
      } else {
        src[t.from] = "full";
      }
    });
    return { src: src, dst: dst, mk: mk, gl: gl };
  };

  TT.legendHTML = function (items) {
    var L = {
      full: ['<span class="slot full"></span>', "Tube"],
      sel: ['<span class="slot sel">' + TT.icon("check") + "</span>", "Will move"],
      empty: ['<span class="slot"></span>', "Empty"],
      target: ['<span class="slot target"></span>', "Goes here"],
      taken: ['<span class="slot taken"></span>', "Moved out"],
      placed: ['<span class="slot placed">' + TT.icon("check") + "</span>", "Placed"],
      now: ['<span class="slot full now"></span>', "Now"],
      notice: ['<span class="slot full notice">!</span>', "Notice"],
      foreign: ['<span class="slot foreign">!</span>', "Other tube"]
    };
    return '<div class="legend">' + items.map(function (k) { return "<span>" + L[k][0] + L[k][1] + "</span>"; }).join("") + "</div>";
  };

  /* ---------- Camera drawing (top view of the cell; a drawing in these mockups, live frames later) ----------
     Table 1.6 m square, robot base at the centre. Screen x follows the cell's y axis, screen y its -x axis. */
  var GEO = {
    r15_src: [0.42, -0.36], r15_dst: [0.52, 0.00], r15_aux: [0.42, 0.36],
    r50_src: [0.05, -0.50], r50_dst: [0.05, 0.50], r50_aux: [-0.50, 0.00]
  };
  var K = 330, CX = 320, CY = 238;
  function px(x, y) { return [CX + y * K, CY - x * K]; }
  function view(opt) { var h = opt.h || 472; K = opt.k || 330; CY = h / 2 + 4; return h; }
  function slotXY(rack, name) {
    var r = TT.racks[rack], pitch = r.size === 15 ? 0.036 : 0.050;
    var i = "ABCD".indexOf(name[0]), j = parseInt(name.slice(1), 10) - 1, c = GEO[rack];
    return px(c[0] + ((r.rows - 1) / 2 - i) * pitch, c[1] + (j - (r.cols - 1) / 2) * pitch);
  }
  TT.cameraSVG = function (opt) {
    opt = opt || {};
    var tubes = opt.tubes || {};            // rack -> { slot: true }
    var boxes = opt.boxes || {};            // rack -> { ok: bool, text: "" }
    var H = view(opt);
    var s = '<svg viewBox="0 0 640 ' + H + '" preserveAspectRatio="xMidYMid slice">';
    s += '<rect width="640" height="' + H + '" fill="#e3e5e4"/>';
    Object.keys(GEO).forEach(function (rack) {
      var r = TT.racks[rack], pitch = r.size === 15 ? 0.036 : 0.050, hole = r.size === 15 ? 0.020 : 0.033;
      var sx = r.rows * pitch + (pitch - hole), sy = r.cols * pitch + (pitch - hole), c = GEO[rack];
      var a = px(c[0] + sx / 2, c[1] - sy / 2);
      s += '<rect x="' + a[0] + '" y="' + a[1] + '" width="' + sy * K + '" height="' + sx * K + '" rx="3" fill="#f7f7f5" stroke="#9da3a6" stroke-width="1.2"/>';
      TT.slotNames(rack).forEach(function (n) {
        var p = slotXY(rack, n), rr = hole * K / 2;
        s += '<circle cx="' + p[0] + '" cy="' + p[1] + '" r="' + rr + '" fill="#6d7478"/>';
        if (tubes[rack] && tubes[rack][n]) {
          var cap = (r.size === 15 ? 0.021 : 0.034) * K / 2;
          s += '<circle cx="' + p[0] + '" cy="' + p[1] + '" r="' + cap + '" fill="' + (r.size === 15 ? "#e8792b" : "#2f6fc0") + '" stroke="#00000055" stroke-width=".8"/>';
        }
      });
      if (boxes[rack]) {
        var b = boxes[rack], col = b.ok ? "#5fd27a" : "#ffc233";
        s += '<rect x="' + (a[0] - 5) + '" y="' + (a[1] - 5) + '" width="' + (sy * K + 10) + '" height="' + (sx * K + 10) + '" rx="4" fill="none" stroke="' + col + '" stroke-width="2.5"/>';
        var ty = a[1] - 10, tx = a[0] - 5;
        if (b.below) ty = a[1] + sx * K + 25;
        var w = b.text.length * 8.6 + 24;
        s += '<rect x="' + tx + '" y="' + (ty - 16) + '" width="' + w + '" height="22" rx="3" fill="#000000c0"/>';
        s += '<text x="' + (tx + 6) + '" y="' + ty + '" fill="' + col + '" font-size="15" font-weight="700" font-family="sans-serif">' + (b.ok ? "✓ " : "! ") + b.text + "</text>";
      }
    });
    // Robot: base, upper arm, forearm, gripper.
    var tgt = opt.arm ? px(opt.arm[0], opt.arm[1]) : px(0.30, -0.12);
    var base = [CX, CY], dx = tgt[0] - base[0], dy = tgt[1] - base[1], L = Math.hypot(dx, dy);
    var ux = dx / L, uy = dy / L, el = [base[0] + dx * 0.5 - uy * 34, base[1] + dy * 0.5 + ux * 34];
    s += '<circle cx="' + base[0] + '" cy="' + base[1] + '" r="26" fill="#58636b" stroke="#2c3338" stroke-width="2"/>';
    s += '<path d="M' + base + "L" + el + "L" + tgt + '" fill="none" stroke="#3d464d" stroke-width="22" stroke-linecap="round" stroke-linejoin="round"/>';
    s += '<path d="M' + base + "L" + el + "L" + tgt + '" fill="none" stroke="#8d989f" stroke-width="15" stroke-linecap="round" stroke-linejoin="round"/>';
    s += '<circle cx="' + el[0] + '" cy="' + el[1] + '" r="11" fill="#58636b"/>';
    s += '<circle cx="' + tgt[0] + '" cy="' + tgt[1] + '" r="12" fill="#2c3338"/>';
    if (opt.held) s += '<circle cx="' + tgt[0] + '" cy="' + tgt[1] + '" r="' + 0.0105 * K + '" fill="#e8792b"/>';
    s += '<circle cx="' + base[0] + '" cy="' + base[1] + '" r="12" fill="#2c3338"/>';
    return s + "</svg>";
  };

  /* Tubes present, as the camera would see them, from a rack snapshot. */
  TT.camTubes = function (snap) {
    var t = { r15_src: {}, r15_dst: {}, r50_src: {} };
    TT.slotNames("r50_src").forEach(function (n) { t.r50_src[n] = true; });
    TT.slotNames("r15_src").forEach(function (n) {
      var c = snap.src[n]; if (c === "full" || c === "sel") t.r15_src[n] = true;
      var d = snap.dst[n]; if (d === "placed" || d === "foreign") t.r15_dst[n] = true;
    });
    return t;
  };
  TT.slotXY = function (rack, n) {                 // cell coordinates of a slot, for the arm drawing
    var r = TT.racks[rack], pitch = r.size === 15 ? 0.036 : 0.050;
    var i = "ABCD".indexOf(n[0]), j = parseInt(n.slice(1), 10) - 1, c = GEO[rack];
    return [c[0] + ((r.rows - 1) / 2 - i) * pitch, c[1] + (j - (r.cols - 1) / 2) * pitch];
  };

  /* ---------- Live panel (used by the live screen and behind the messages) ---------- */
  var STEPS = [["look", "Look", "eye"], ["grasp", "Grasp", "grip"], ["carry", "Carry", "carry"], ["place", "Place", "place"]];
  TT.liveHTML = function (o) {
    var snap = TT.snapshot(o.done, o.step), t = TT.tubes[o.done], n = TT.tubes.length;
    var moved = TT.tubes.slice(0, o.done).filter(function (x) { return x.result === "moved"; }).length;
    var cellT = (t ? t.start_s : 0) + (o.into || 0);
    var remain = TT.tubes.slice(o.done).length * 5.4 - (o.into || 0);
    var armAt = o.arm || (o.step === "carry" ? [0.50, -0.20] : TT.slotXY(o.step === "place" ? "r15_dst" : "r15_src", t.from));
    var h = '<div style="display:grid;grid-template-columns:620px minmax(0,1fr);gap:18px;height:100%">';
    // left: camera and current step
    h += '<div style="display:grid;grid-template-rows:440px auto;gap:14px">';
    h += '<div class="cam">' + TT.cameraSVG({ tubes: TT.camTubes(snap), arm: armAt, held: o.step === "carry" || o.step === "place", h: 454, k: 345 }) +
         '<div class="cam-tag"><span class="rec"></span>Overhead camera</div></div>';
    h += '<div class="panel panel-pad" style="display:flex;align-items:center;gap:16px;padding:12px 16px">';
    h += '<div style="min-width:118px"><div class="label" style="margin:0">Now</div><div style="font-size:24px;font-weight:800;color:var(--ink)">' +
         (o.stepLabel || (t ? t.from + " → " + t.to : "")) + "</div></div>";
    h += '<div style="display:grid;grid-template-columns:repeat(4,1fr);gap:8px;flex:1">';
    var idx = STEPS.map(function (x) { return x[0]; }).indexOf(o.step);
    STEPS.forEach(function (s, k) {
      var st = k < idx ? "past" : (k === idx ? "cur" : "next");
      var bg = st === "cur" ? "background:var(--accent);color:#fff;border-color:var(--accent)" :
               st === "past" ? "background:#eef1f4;color:var(--muted);border-color:var(--line)" : "background:#fff;color:#8794a0;border-color:var(--line)";
      h += '<div style="' + bg + ';border:2px solid;border-radius:10px;height:56px;display:flex;align-items:center;justify-content:center;gap:8px;font-size:18px;font-weight:700">' +
           (st === "past" ? TT.icon("check") : TT.icon(s[2])) + s[1] + "</div>";
    });
    h += "</div></div></div>";
    // right: progress and racks
    h += '<div style="display:grid;grid-template-rows:auto 1fr;gap:14px;min-width:0">';
    h += '<div class="panel panel-pad" style="padding:14px 18px">';
    h += '<div style="display:flex;align-items:baseline;gap:14px"><span style="font-size:44px;font-weight:800;color:var(--ink);line-height:1" class="num">' +
         o.done + '<span style="font-size:26px;color:var(--muted)"> of ' + n + '</span></span><span style="font-size:18px;font-weight:600">tubes done</span>' +
         '<span style="margin-left:auto;text-align:right;font-size:16px;color:var(--muted)" class="num">Time <b style="color:var(--ink)">' + TT.fmtTime(cellT) +
         "</b><br>Left about <b style=\"color:var(--ink)\">" + TT.fmtTime(remain) + "</b></span></div>";
    h += '<div style="height:16px;border-radius:8px;background:#e3e8ec;margin:12px 0 8px;overflow:hidden;border:1px solid var(--line)"><div style="height:100%;width:' +
         (100 * o.done / n) + '%;background:var(--accent)"></div></div>';
    h += '<div style="font-size:15px;color:var(--muted)" class="num">' + moved + " moved · " + (o.done - moved) + " not moved" +
         (o.notices ? ' · <span class="tag notice">' + TT.icon("noticeLine") + o.notices + (o.notices > 1 ? " notices" : " notice") + "</span>" : "") + "</div>";
    h += "</div>";
    h += '<div class="panel panel-pad" style="display:flex;flex-direction:column;justify-content:space-between;padding:14px 16px">';
    h += '<div style="display:flex;gap:16px;justify-content:space-between">' +
         TT.rackHTML("r15_src", { slot: 34, gap: 4, states: snap.src, marks: snap.mk.src, glyphs: snap.gl.src, title: "From: Source 15 mL" }) +
         TT.rackHTML("r15_dst", { slot: 34, gap: 4, states: snap.dst, marks: snap.mk.dst, title: "To: Destination 15 mL" }) + "</div>";
    h += TT.legendHTML(["full", "taken", "placed", "now", "notice", "foreign"]);
    h += '<div style="border-top:1px solid var(--line-soft);margin-top:10px;padding-top:10px"><div class="label" style="margin-bottom:6px">Messages</div>' +
         ((o.feed || []).length ? o.feed.map(function (f) {
           return '<div style="display:flex;gap:12px;align-items:center;font-size:16px;color:var(--ink);padding:3px 0;min-width:0"><span class="num muted" style="width:44px;flex:none">' + f[0] +
                  '</span><span class="tag ' + f[1] + '">' + TT.icon(f[1] === "notice" ? "noticeLine" : "info") + (f[1] === "notice" ? "Notice" : "Info") +
                  '</span><span style="min-width:0">' + f[2] + "</span></div>";
         }).join("") : '<div class="muted" style="font-size:16px">None</div>') + "</div>";
    h += "</div></div></div>";
    return h;
  };

  /* ---------- Header bar: <header class="bar-top" data-step="1..4" data-state="idle" data-clock="14:02"> ---------- */
  var STATES = {
    idle: ["idle", "Idle"], checking: ["scan", "Checking"], running: ["run", "Running"],
    attention: ["notice", "Needs attention"], stopped: ["stop", "Stopped"], done: ["checkCircle", "Done"]
  };
  TT.paintHeader = function () {
    var el = document.querySelector("header.bar-top");
    if (!el) return;
    var step = +el.getAttribute("data-step"), st = STATES[el.getAttribute("data-state")];
    var names = ["Job", "Check", "Run", "Report"];
    el.innerHTML =
      '<div class="brand">' + TT.icon("tube") + "<div>Labware Transfer<small>Cell 1 · Bench A</small></div></div>" +
      '<ol class="stepper">' + names.map(function (n, k) {
        var c = k + 1 < step ? "done" : (k + 1 === step ? "now" : "");
        return '<li class="' + c + '"><b>' + (k + 1 < step ? "✓" : k + 1) + "</b>" + n + "</li>";
      }).join("") + "</ol>" +
      '<div class="status"><span class="mock-tag">Mockup</span><span class="state ' + el.getAttribute("data-state") + '">' +
      TT.icon(st[0]) + st[1] + '</span><span class="clock num">' + (el.getAttribute("data-clock") || "14:02") + "</span></div>";
  };

  /* Superseded (T035 step 4): the app in operator_ui/app/ is the reference for every screen. These step 1 mockups
     are kept as they were approved; their rack drawings use the old orientation (rows A-D from top to bottom). */
  function superseded() {
    var d = document.createElement("div");
    d.className = "superseded";
    d.textContent = "Step 1 mockup, superseded by the app (operator_ui/app). The racks here use the old orientation.";
    d.style.cssText = "position:fixed;right:8px;bottom:8px;z-index:20;padding:6px 10px;border-radius:6px;" +
      "background:#5b6773;color:#fff;font:600 13px -apple-system,BlinkMacSystemFont,'Segoe UI',Arial,sans-serif;pointer-events:none";
    document.body.appendChild(d);
  }

  document.addEventListener("DOMContentLoaded", function () { TT.paintHeader(); TT.paintIcons(); superseded(); });
})();
