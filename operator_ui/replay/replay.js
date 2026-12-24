/* Labware Transfer replay (T035 step 6, D76): the operator interface's data source for the article page. It plays
   recordings of real simulated normal jobs (operator_ui/record.py) instead of asking the server: the recorded check,
   then the live view (a video at simulated time) and the status timeline in step, then the recorded report.
   Static files only, relative paths, nothing loaded from outside; works from file:// (the recordings are loaded as
   scripts, data-15.js and data-50.js, which set window.TT_RECORDINGS[size]).

   The visitor's actions:
     Check and start   the recorded status while the camera checks (briefly), then the recorded check and Start
     Start             the video and the timeline play from the Start press
     Pause             as the real Pause: playback stops at the next tube boundary (the end of a tube in the
                       timeline); the paused question offers Resume
     Speed x1 / x4     the video's playback rate; the clock shows the recorded times
     New job           back to the Job screen
   Defined before app.js, which uses window.TT_SOURCE. */
(function () {
  "use strict";
  var RECS = window.TT_RECORDINGS || {};
  var CHECKING_S = 1.2;                    // how long the "checking" status shows before the recorded check
  var SYNC_S = 0.3;                        // the video is put back in step when it is this far from the clock, s
  var mode = "idle", size = null, rec = null, version = 1, key = "", speed = 1;
  var pauseReq = false, pauseDone = null, boundaryT = null, boundary = null, checkingUntil = 0, qid = 100;
  var clockT = 0, lastTick = null;         // the replay's time since the Start press, s

  /* The full status at every timeline entry: each entry holds only the fields that changed. */
  function expand(r) {
    if (r.states) return;
    var cur = {}, out = [];
    r.timeline.entries.forEach(function (e) {
      cur = Object.assign({}, cur, e.set);
      (e.set._drop || []).forEach(function (k) { delete cur[k]; });
      delete cur._drop;
      out.push(cur);
    });
    r.states = out;
    r.times = r.timeline.entries.map(function (e) { return e.t; });
    r.bounds = r.timeline.bounds;          // the tube boundaries: time and status before each tube (recorded)
  }
  function indexAt(t) {                     // the last entry at or before t
    var lo = 0, hi = rec.times.length - 1;
    while (lo < hi) {
      var mid = (lo + hi + 1) >> 1;
      if (rec.times[mid] <= t + 1e-6) lo = mid; else hi = mid - 1;
    }
    return lo;
  }
  function video() { var v = document.getElementById("camimg"); return v && v.tagName === "VIDEO" ? v : null; }
  function now() { return clockT; }
  function canSeek(v, t) {                  // a host without byte ranges lets the video seek only in what it holds
    for (var i = 0; i < v.seekable.length; i++) if (v.seekable.start(i) <= t && t <= v.seekable.end(i)) return true;
    return false;
  }

  function current() {
    var st;
    if (mode === "idle") st = { phase: "idle", state: "idle", question: null };
    else if (mode === "checking") st = Object.assign({}, rec.check, { question: null, state: "checking", prechecks: [] });
    else if (mode === "check") st = rec.check;
    else if (mode === "report") st = Object.assign({}, rec.states[rec.states.length - 1], { phase: "report", state: "done", question: null, report: rec.report });
    else {
      if (mode === "paused") st = Object.assign({}, boundary.status, { state: "paused", left: null, question: { id: qid, kind: "paused", message: null, buttons: ["resume"] } });
      else st = Object.assign({}, rec.states[indexAt(now())], { question: null });
      if (st.phase === "report") st.phase = "job";               // the report screen comes after the video
    }
    var k = mode + "|" + (mode === "run" ? indexAt(now()) : "") + "|" + qid;
    if (k !== key) { key = k; version++; }
    return Object.assign({}, st, { version: version });
  }

  function tick() {
    if (mode === "checking" && performance.now() > checkingUntil) mode = "check";
    var v = video(), wall = performance.now();
    if (mode === "run") {
      // the clock: wall time x speed since Start (monotonic); the video follows it, so a slow load or a seek never
      // takes the screens back
      if (lastTick !== null) clockT = Math.min(rec.timeline.duration_s, clockT + (wall - lastTick) / 1000 * speed);
      if (v && v.readyState >= 1 && !v.seeking) {
        v.playbackRate = speed;
        if (Math.abs(v.currentTime - clockT) > SYNC_S && canSeek(v, clockT)) v.currentTime = Math.min(clockT, v.duration || clockT);
        if (v.paused && !v.ended) v.play().catch(function () {});
      }
      var t = clockT;
      if (pauseReq) {
        var b = rec.bounds.filter(function (x) { return x.t >= pauseDone; })[0];
        if (b !== undefined && t >= b.t) {
          if (v) { v.pause(); v.currentTime = b.t; }
          clockT = b.t; boundaryT = b.t; boundary = b; pauseReq = false; qid++; mode = "paused";
        }
      }
      if (t >= rec.timeline.duration_s - 1e-3) mode = "report";
    }
    lastTick = wall;
    if (mode === "paused" && v && !v.paused) v.pause();
    current();
  }

  window.TT_SOURCE = {
    demo: true,
    allOnly: true,
    label: "Recorded from the simulated cell",
    pollMs: 100,
    status: function () { tick(); return Promise.resolve(current()); },
    post: function (path, body) {
      body = body || {};
      if (path === "/api/job") {
        size = String(body.tube_size_ml);
        rec = RECS[size];
        if (!rec) return Promise.resolve({ error: "no recording for this size" });
        expand(rec);
        mode = "checking"; checkingUntil = performance.now() + CHECKING_S * 1000;
      } else if (path === "/api/answer") {
        if (body.button === "start" && mode === "check") { mode = "run"; pauseReq = false; clockT = 0; lastTick = performance.now(); }
        else if (body.button === "back" && mode === "check") mode = "idle";
        else if (body.button === "resume" && mode === "paused") { mode = "run"; clockT = boundaryT; lastTick = performance.now(); var v = video(); if (v) v.play().catch(function () {}); }
      } else if (path === "/api/pause" && mode === "run") {
        pauseReq = true; pauseDone = now();
      } else if (path === "/api/new") {
        mode = "idle"; rec = null;
      }
      tick();
      return Promise.resolve({ ok: true });
    },
    reportBase: function () { return "rec" + size + "/"; },
    liveHTML: function () {
      return '<video id="camimg" muted playsinline preload="auto" src="rec' + size + '/live.mp4"></video>';
    },
    speed: function () { return speed; },
    toggleSpeed: function () { speed = speed === 1 ? 4 : 1; var v = video(); if (v) v.playbackRate = speed; },
    // for the development check (tools/t035_replay_check.py)
    debug: function () { return { mode: mode, size: size, t: now(), speed: speed, boundary: boundaryT, bounds: rec ? rec.bounds.length : 0 }; }
  };
})();
