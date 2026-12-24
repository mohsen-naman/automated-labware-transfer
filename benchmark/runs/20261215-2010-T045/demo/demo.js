/* Labware Transfer demo (T035 step 7b, D77): the operator interface's data source for the full interactive demo. The
   screens (app.js) are the server's; here the job is composed in the page from the motion library (engine.js) and
   drawn by the 3D view (view3d.js). Every control works: what to move (the two tube sizes, and with step 9 the
   2 mL cryovial and the 100 and 250 mL bottles: the item cell's holders), all or chosen slots, 1 rack or 2 with the swap,
   the operator's name, Check, Start, Pause, Resume, Stop, the report with its printable page and CSV.
   Defined before app.js, which uses window.TT_SOURCE. */
(function () {
  "use strict";
  var E = window.TT_ENGINE, LIB = {}, job = null, phase = "loading", version = 1, lastKey = "", speed = 1;
  var lastWall = null, files = null, err = null, holdCheckUntil = 0;
  var CHECKING_S = 1.0;                    // the camera's check shows "checking" this long before its result

  function unpackAll() {
    var D = window.TT_DATA || {}, jobs = [];
    ["15", "50", "cryo2", "bottle100", "bottle250"].forEach(function (k) {
      if (D[k]) jobs.push(E.unpack(D[k]).then(function (d) { LIB[k] = d; }));
    });
    jobs.push(E.unpack(D.cell).then(function (c) {
      window.TT_VIEW.init(c);
    }));
    return Promise.all(jobs);
  }

  /* A browser without WebGL gets a notice in the view's box, never an empty box. */
  function noGL() {
    return window.TT_VIEW.ok() ? "" : '<div class="nogl" style="position:absolute;inset:0;display:flex;align-items:center;' +
      'justify-content:center;color:#e9edf1;font-size:20px;font-weight:600">3D view needs WebGL</div>';
  }
  function pad(n) { return (n < 10 ? "0" : "") + n; }
  function jobId(d) {
    return "J-" + d.getFullYear() + pad(d.getMonth() + 1) + pad(d.getDate()) + "-" + pad(d.getHours()) + pad(d.getMinutes()) + pad(d.getSeconds());
  }
  function isoLocal(d) {
    return d.getFullYear() + "-" + pad(d.getMonth() + 1) + "-" + pad(d.getDate()) + "T" + pad(d.getHours()) + ":" + pad(d.getMinutes()) + ":" + pad(d.getSeconds());
  }
  function makeOrder(body) {                // server.py make_order
    var now = new Date(), o;
    now.setMilliseconds(0);
    var tubes = body.tubes || "all";
    if (tubes !== "all") tubes = tubes.map(function (t) { return { from: String(t), to: String(t) }; });
    o = { format: "tube-transfer-job/1", job_id: jobId(now), created: isoLocal(now) };
    if (body.item) {                        // step 9: an item job (the item cell's holders)
      var D = LIB[String(body.item)];
      if (!D || !D.item) return null;
      o.item = String(body.item); o.from_rack = D.src; o.to_rack = D.dst;
    } else {
      var size = parseInt(body.tube_size_ml, 10);
      o.tube_size_ml = size; o.from_rack = "r" + size + "_src"; o.to_rack = "r" + size + "_dst";
    }
    o.tubes = tubes; o.slot_map = "same"; o.order = "rows";
    o.loads = parseInt(body.loads || 1, 10); o.operator = String(body.operator || "").slice(0, 40);
    return { order: o, start: now };
  }
  /* Step 9: what the item cell offers the job screen (server.py: cells, item_types, item_holders). */
  function itemOffer() {
    var types = {}, holders = {}, any = false;
    ["cryo2", "bottle100", "bottle250"].forEach(function (k) {
      var D = LIB[k];
      if (!D || !D.item) return;
      any = true;
      types[k] = { label: D.item.label, word: D.item.word, words: D.item.words, holder: D.item.holder, racks: [D.src, D.dst] };
      Object.keys(D.holders).forEach(function (x) { holders[x] = D.holders[x]; });
    });
    return { cells: { tubes: "ready", items: any ? "ready" : "off" }, item_types: any ? types : null, item_holders: any ? holders : null };
  }

  /* The job moves on with the wall clock: from the screen's status poll and from each drawn frame (a page in the
     background gets no frames, but its poll still runs). */
  function update() {
    var wall = performance.now(), dt = lastWall === null ? 0 : Math.min(0.5, (wall - lastWall) / 1000);
    lastWall = wall;
    if (job && phase === "job" && wall >= holdCheckUntil) {
      if (job.question) job.wait(dt * speed);
      else job.advance(dt * speed);
      if (job.done) {
        var rep = job.report();
        if (rep.end === "cancelled" && !rep.tubes.some(function (t) { return t.attempts.length; })) { phase = "idle"; job = null; }
        else { phase = "report"; makeFiles(rep); }
      }
    }
  }
  function frame() {
    update();
    if (job) window.TT_VIEW.paint(job.pose, job.tubePose);
    requestAnimationFrame(frame);
  }

  function makeFiles(rep) {
    if (files) Object.keys(files).forEach(function (k) { URL.revokeObjectURL(files[k]); });
    files = {
      html: URL.createObjectURL(new Blob([E.toHTML(rep, window.TT_REPORT_CSS || "")], { type: "text/html" })),
      csv: URL.createObjectURL(new Blob([E.toCSV(rep)], { type: "text/csv" })),
      json: URL.createObjectURL(new Blob([JSON.stringify(rep, null, 2)], { type: "application/json" }))
    };
  }

  function status() {
    var st;
    if (phase === "loading") st = { phase: "starting", state: "idle" };
    else if (phase === "error") st = { phase: "error", state: "idle", error: err };
    else if (phase === "idle") st = { phase: "idle", state: "idle", question: null };
    else {
      st = job.snapshot();
      if (phase === "job" && performance.now() < holdCheckUntil) { st.question = null; st.prechecks = []; }
      if (phase === "report") { st.phase = "report"; st.question = null; st.report = job.report(); }
      else st.phase = "job";
    }
    if (phase !== "loading" && phase !== "error") {
      var off = itemOffer();
      Object.keys(off).forEach(function (k) { if (off[k] !== null) st[k] = off[k]; });
    }
    var key = JSON.stringify(st);
    if (key !== lastKey) { lastKey = key; version++; }
    st.version = version;
    return st;
  }

  /* The article's "Try it in the demo" buttons (D87/D88): ?item=tube15|tube50|cryo2|bottle100|bottle250 chooses that
     item on the Job screen; so does window.postMessage({item: ...}) from the page that holds the demo. Anything else
     keeps the default (15 mL tubes). */
  var ITEM_PARAM = { tube15: 15, tube50: 50, cryo2: "cryo2", bottle100: "bottle100", bottle250: "bottle250" };
  function itemParam(v) { return Object.prototype.hasOwnProperty.call(ITEM_PARAM, v) ? ITEM_PARAM[v] : null; }
  var startItem = (function () {
    var m = /[?&]item=([^&#]*)/.exec(window.location.search || "");
    return m ? itemParam(decodeURIComponent(m[1])) : null;
  })();
  window.addEventListener("message", function (ev) {
    if (ev.source !== window.parent || !ev.data || typeof ev.data !== "object") return;
    var z = itemParam(ev.data.item);
    if (z !== null && window.TT_SOURCE.onItem) window.TT_SOURCE.onItem(z);
  });

  window.TT_SOURCE = {
    demo: true,
    startItem: startItem,                       // the Job screen's first choice, or null
    onItem: null,                               // set by app.js: choose an item on the Job screen
    full: true,
    label: "Simulated cell",
    pollMs: 120,
    status: function () { update(); return Promise.resolve(status()); },
    post: function (path, body) {
      body = body || {};
      if (path === "/api/job" && (phase === "idle" || phase === "report")) {
        var o = makeOrder(body), D = o && LIB[String(o.order.item || o.order.tube_size_ml)];
        if (!D) return Promise.resolve({ error: "no library for this type" });
        window.TT_VIEW.setSize(o.order.item || o.order.tube_size_ml);
        job = new E.Job(D, o.order, { startTime: o.start });
        phase = "job"; holdCheckUntil = performance.now() + CHECKING_S * 1000;
      } else if (path === "/api/answer" && job && job.question) {
        job.answer(body.button);
      } else if (path === "/api/pause" && job) {
        job.flags.pause = true;
      } else if (path === "/api/stop" && job) {
        job.flags.stop = true;
      } else if (path === "/api/new" && phase === "report") {
        phase = "idle"; job = null;
      }
      return Promise.resolve({ ok: true });
    },
    reportBase: function () { return ""; },
    reportLinks: function () { return files || { html: "#", csv: "#", json: "#" }; },
    liveHTML: function () { return '<canvas id="camimg" class="tt3d" style="width:100%;height:100%;display:block;touch-action:none"></canvas>' + noGL(); },
    miniHTML: function () { return '<canvas class="tt3d" style="width:100%;height:100%;display:block;touch-action:none"></canvas>' + noGL(); },
    canStop: true,
    speed: function () { return speed; },
    toggleSpeed: function () { speed = speed === 1 ? 4 : 1; },
    // for the development check (tools/t035_demo_check.py)
    debug: function () {
      return job ? { phase: phase, state: job.state, sim: job.sim, work: job.work, waited: job.waited, t: job.t(), q: job.pose.q,
        question: job.question ? job.question.ask : null, marks: job.marks.length, speed: speed } : { phase: phase, speed: speed };
    },
    job: function () { return job; }
  };

  unpackAll().then(function () { phase = "idle"; }).catch(function (e) { phase = "error"; err = String(e); });
  requestAnimationFrame(frame);
})();
