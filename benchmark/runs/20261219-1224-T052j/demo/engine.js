/* Labware Transfer demo engine (T035 step 7b, D77, D78): composes a job from the motion library recorded from the real
   job runner (operator_ui/demo/record_library.py) and runs it as the runner does (operator_ui/runner.py): the check,
   Start, every tube in rows order, Pause and Stop before a tube, the rack swap between loads, the final look and the
   report; the status as the server gives it to the screens (server.py snapshot and time_left), the printable report
   and the CSV (report.py). Nothing is simulated here: every move is a recorded move.

   Composition (docs/T035-design.md section 12.3): a tube = the transit recorded from the arm state the job is in to
   the slot (to its first "descend"), then the slot's body (recorded once, from the look pose), the last wrist joint
   turned by the transit's half turns, played over the transit's own recorded body time; a 0.2 s blend only where the
   transit joins the body, and the transfer's own correction to the body (recorded every 0.1 s, build.py). The arm state
   after the tube is the recorded one. The job clock: the robot's working time
   plus the time it waits for the operator (in the page: the visitor's time in the check, Paused and the swap).

   Item-aware (D78, step 9): the job's type keys the library (window.TT_DATA[15 | 50 | cryo2 | bottle100 | bottle250]).
   An item job adds what the runner adds for it: the item's words, the cell's look after each place (recorded with
   the transfer, shown on Run at the recorded moment and kept in the report), the Look after place column.
   Plain JS, no libraries; works in the page and in Node (the development check). */
(function (root) {
  "use strict";
  var PHASE_STEP = { approach: "grasp", descend: "grasp", grip: "grasp", close: "grasp", lift: "carry",
    place_transit: "carry", transit: "carry", carry_low_wait: "carry", tilt_show: "carry", tilt_transit: "carry",
    place_approach: "place", lower: "place", release: "place", retract: "place", put_back: "place" };
  var NOMINAL_CYCLE_S = { 15: 5.3, 50: 6.5, cryo2: 5.2, bottle100: 4.8, bottle250: 5.8 };   // server.py
  var RACK_NAMES = { r15_src: "Source 15 mL", r15_dst: "Destination 15 mL", r15_aux: "Spare 15 mL",
    r50_src: "Source 50 mL", r50_dst: "Destination 50 mL", r50_aux: "Spare 50 mL",
    c2_src: "Source vial rack", c2_dst: "Destination vial rack", b100_src: "Source 100 mL plate",
    b100_dst: "Destination 100 mL plate", b250_src: "Source 250 mL plate", b250_dst: "Destination 250 mL plate" };
  var ROW_NAMED = ["c2_src", "c2_dst"];        // SBS-format racks: letter = row (the second index), number = column
  var LOOK_WORDS = { seated: "seated", not_seated: "not seated", not_placed: "slot empty", unclear: "not clear" };
  var LEVEL_WORDS = { info: "Info", notice: "Notice", stop: "Stop", attention: "Attention" };
  var BLEND_S = 0.2;
  var IN_SOURCE_ENDS = ["returned", "skipped_by_operator", "not_attempted", "excluded", "stopped_here"];

  /* ---------- unpacking ---------- */
  function b64bytes(s) {
    if (typeof Buffer !== "undefined") return new Uint8Array(Buffer.from(s, "base64"));
    var bin = atob(s), u = new Uint8Array(bin.length);
    for (var i = 0; i < bin.length; i++) u[i] = bin.charCodeAt(i);
    return u;
  }
  /* A164: gzip is unpacked here, in plain script (RFC 1951/1952, after zlib's puff.c), not with the browser's
     DecompressionStream: in a busy browser the stream could stall and the demo stayed at "Starting the cell". */
  var LBASE = [3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31, 35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258];
  var LEXT = [0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0];
  var DBASE = [1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129, 193, 257, 385, 513, 769, 1025, 1537, 2049, 3073,
    4097, 6145, 8193, 12289, 16385, 24577];
  var DEXT = [0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13];
  var CLORD = [16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15];
  function huff(lens, n) {                    // canonical code: counts per length, symbols in code order
    var count = new Uint16Array(16), offs = new Uint16Array(16), sym = new Uint16Array(n), i;
    for (i = 0; i < n; i++) count[lens[i]]++;
    count[0] = 0;
    for (i = 1; i < 16; i++) offs[i] = offs[i - 1] + count[i - 1];
    for (i = 0; i < n; i++) if (lens[i]) sym[offs[lens[i]]++] = i;
    return { count: count, sym: sym };
  }
  function gunzip(src) {
    if (src[0] !== 31 || src[1] !== 139 || src[2] !== 8) throw new Error("not gzip data");
    var flg = src[3], p = 10;
    if (flg & 4) p += 2 + (src[p] | (src[p + 1] << 8));
    if (flg & 8) { while (src[p++]); }
    if (flg & 16) { while (src[p++]); }
    if (flg & 2) p += 2;
    var isize = (src[src.length - 4] | (src[src.length - 3] << 8) | (src[src.length - 2] << 16)) + src[src.length - 1] * 16777216;
    var out = new Uint8Array(isize), o = 0, bitbuf = 0, bitcnt = 0;
    function bits(need) {
      var v = bitbuf;
      while (bitcnt < need) {
        if (p >= src.length) throw new Error("gzip data ends early");
        v |= src[p++] << bitcnt; bitcnt += 8;
      }
      bitbuf = v >>> need; bitcnt -= need;
      return v & ((1 << need) - 1);
    }
    function decode(h) {
      var code = 0, first = 0, index = 0;
      for (var len = 1; len < 16; len++) {
        code |= bits(1);
        var c = h.count[len];
        if (code - c < first) return h.sym[index + (code - first)];
        index += c; first += c; first <<= 1; code <<= 1;
      }
      throw new Error("bad gzip code");
    }
    var fixL, fixD, last;
    do {
      last = bits(1);
      var type = bits(2), lc, dc;
      if (type === 0) {                          // stored
        bitbuf = 0; bitcnt = 0;
        var len = src[p] | (src[p + 1] << 8); p += 4;
        out.set(src.subarray(p, p + len), o); p += len; o += len;
        continue;
      }
      if (type === 1) {                          // fixed codes
        if (!fixL) {
          var l = new Uint8Array(288), i;
          for (i = 0; i < 144; i++) l[i] = 8;
          for (; i < 256; i++) l[i] = 9;
          for (; i < 280; i++) l[i] = 7;
          for (; i < 288; i++) l[i] = 8;
          fixL = huff(l, 288);
          var d = new Uint8Array(30).fill(5);
          fixD = huff(d, 30);
        }
        lc = fixL; dc = fixD;
      } else if (type === 2) {                   // dynamic codes
        var nlen = bits(5) + 257, ndist = bits(5) + 1, ncode = bits(4) + 4, lens = new Uint8Array(320), k;
        for (k = 0; k < ncode; k++) lens[CLORD[k]] = bits(3);
        var ch = huff(lens, 19);
        lens = new Uint8Array(320);
        for (k = 0; k < nlen + ndist;) {
          var s = decode(ch), rep, val = 0;
          if (s < 16) { lens[k++] = s; continue; }
          if (s === 16) { val = lens[k - 1]; rep = 3 + bits(2); } else if (s === 17) rep = 3 + bits(3); else rep = 11 + bits(7);
          while (rep--) lens[k++] = val;
        }
        lc = huff(lens.subarray(0, nlen), nlen);
        dc = huff(lens.subarray(nlen, nlen + ndist), ndist);
      } else throw new Error("bad gzip block");
      for (;;) {
        var sy = decode(lc);
        if (sy < 256) { out[o++] = sy; continue; }
        if (sy === 256) break;
        sy -= 257;
        var n = LBASE[sy] + bits(LEXT[sy]), ds = decode(dc), dist = DBASE[ds] + bits(DEXT[ds]);
        for (var q = o - dist; n--;) out[o++] = out[q++];
      }
    } while (!last);
    return o === isize ? out : out.subarray(0, o);
  }
  function unpack(b64) {                     // gzip + base64 -> object
    return new Promise(function (resolve) { setTimeout(resolve, 0); }).then(function () {
      return JSON.parse(new TextDecoder("utf-8").decode(gunzip(b64bytes(b64))));
    });
  }
  function dec(flat, dim, scale) {            // first row, then differences -> rows
    var n = flat.length / dim, out = new Array(n), cur = new Array(dim).fill(0);
    for (var k = 0; k < n; k++) {
      var r = new Float64Array(dim);
      for (var j = 0; j < dim; j++) { cur[j] += flat[k * dim + j]; r[j] = cur[j] * scale; }
      out[k] = r;
    }
    return out;
  }
  function track(o, withG) {                  // a packed segment -> {t[], q[][], g[][]?}
    if (o._d) return o._d;
    var d = { t: dec(o.t, 1, 1e-3).map(function (r) { return r[0]; }), q: dec(o.q, 6, 1e-4) };
    if (withG && Array.isArray(o.g) && o.g.length === 8 * o.n) d.g = dec(o.g, 8, 1e-4);
    if (o.hp) d.hp = dec(o.hp, 7, 1e-4);
    o._d = d;
    return d;
  }
  function at(times, u) {                     // index k and fraction f with times[k] <= u < times[k+1]
    var lo = 0, hi = times.length - 1;
    if (u <= times[0]) return [0, 0];
    if (u >= times[hi]) return [hi, 0];
    while (hi - lo > 1) { var mid = (lo + hi) >> 1; if (times[mid] <= u) lo = mid; else hi = mid; }
    return [lo, (u - times[lo]) / (times[lo + 1] - times[lo])];
  }
  function lerpRow(rows, k, f) {
    var a = rows[k], b = rows[Math.min(k + 1, rows.length - 1)], r = new Array(a.length);
    for (var j = 0; j < a.length; j++) r[j] = a[j] + (b[j] - a[j]) * f;
    return r;
  }

  /* ---------- names, clock ---------- */
  function slotName(i, j, rack) { return ROW_NAMED.indexOf(rack) >= 0 ? "ABCDEFGH"[j] + (i + 1) : "ABCDEFGH"[i] + (j + 1); }
  function slotIdx(n, rack) {
    var a = n.charCodeAt(0) - 65, b = parseInt(n.slice(1), 10) - 1;
    return ROW_NAMED.indexOf(rack) >= 0 ? [b, a] : [a, b];
  }
  function tubeName(rack, n) { var s = slotIdx(n, rack); return "tube_" + rack + "_" + s[0] + "_" + s[1]; }
  function words(text, it) {                  // runner.itemize, report.words: a tube text in the item's words
    if (!it || it.word === "tube" || text === null || text === undefined) return text;
    [["tubes", it.words], ["tube", it.word], ["racks", it.holder + "s"], ["rack", it.holder]].forEach(function (p) {
      var cap = function (x) { return x.charAt(0).toUpperCase() + x.slice(1); };
      text = text.replace(new RegExp("\\b" + p[0] + "\\b", "g"), p[1]).replace(new RegExp("\\b" + cap(p[0]) + "\\b", "g"), cap(p[1]));
    });
    return text;
  }
  function r3(x) { return Math.round(x * 1000) / 1000; }
  function r2(x) { return Math.round(x * 100) / 100; }
  function r1(x) { return Math.round(x * 10) / 10; }
  function pad(n, w) { n = String(n); while (n.length < (w || 2)) n = "0" + n; return n; }
  function hms(d) { return pad(d.getHours()) + ":" + pad(d.getMinutes()) + ":" + pad(d.getSeconds()); }
  function iso(d, ms) {
    var s = d.getFullYear() + "-" + pad(d.getMonth() + 1) + "-" + pad(d.getDate()) + "T" + hms(d);
    return ms ? s + "." + pad(d.getMilliseconds(), 3) : s;
  }

  /* ---------- the job ---------- */
  function Job(D, order, opts) {
    opts = opts || {};
    this.D = D; this.order = order; this.size = order.tube_size_ml;
    this.type = order.item || order.tube_size_ml; this.it = order.item ? D.item : null;   // step 9: an item job
    this.activity = null;
    this.src = order.from_rack; this.dst = order.to_rack;
    var chosen = order.tubes === "all" ? D.slots.slice() : order.tubes.map(function (t) { return t.from; });
    this.pairs = D.slots.filter(function (s) { return chosen.indexOf(s) >= 0; });   // rows order
    this.startTime = opts.startTime || new Date();
    this.script = opts.script || null;          // the development check: {pause_before: [], stop_before: n}
    this.flags = { pause: false, stop: false };
    this.state = "idle"; this.events = []; this.messages = []; this.prechecks = []; this.swaps = [];
    this.tubes = []; this.loads = []; this.current = null; this.ended = null; this.finished_t = null;
    this.work = 0; this.waited = 0; this.sim = 0; this.question = null; this.marks = [];
    this.contents = {}; this.load = 1; this.lane = D.lanes["1"]; this.armState = "P0";
    this.tubePose = {}; this.held = null; this.heldPose = null;
    var t0 = D.lanes["1"].tubes0, self = this;
    Object.keys(t0).forEach(function (k) { self.tubePose[k] = t0[k]; });
    D.slots.forEach(function (s) { self.contents[self.src + " " + s] = true; });
    var st = track(D.lanes["1"].start, true);
    this.pose = { q: Array.from(st.q[0]), g: Array.from(st.g[0]) };
    this.seg = null; this.segU = 0;
    this.gen = this.flow();
    this.changes = 0;
    this.resume(undefined);
  }
  var J = Job.prototype;
  J.t = function () { return r3(this.work + this.waited); };
  J.working = function () { return this.work; };
  J.clock = function (t) { return hms(new Date(this.startTime.getTime() + 1000 * (t === undefined ? this.t() : t))); };
  J.changed = function () { this.changes++; };
  J.event = function (kw) { var e = { t_job_s: this.t(), wall: this.clock() }; for (var k in kw) e[k] = kw[k]; this.events.push(e); this.changed(); };
  J.setState = function (s) { if (s !== this.state) { this.state = s; this.event({ state: s }); } };
  J.mark = function (kind, extra) { var m = { kind: kind, w: this.work, job_s: this.t(), sim: this.sim }; for (var k in extra) m[k] = extra[k]; this.marks.push(m); };

  J.message = function (tpl, line) {
    var m = { id: "M" + (this.messages.length + 1), level: tpl.level, code: tpl.code, line: line || null, tube: null,
      where: null, title: tpl.title, happened: tpl.happened, robot_did: tpl.robot_did, you_do: tpl.you_do.slice(),
      buttons: tpl.buttons.slice(), answer: null, outcome: null, t_job_s: this.t(), wall: this.clock(), waited_s: 0.0 };
    this.messages.push(m); this.changed();
    return m;
  };
  J.answerMsg = function (m, button, waited) {
    m.answer = button; m.answered_wall = this.clock(); m.waited_s = r3((m.waited_s || 0) + waited); this.changed();
  };

  /* The check of the chosen slots, from each slot's own recorded check (the runner's wording). */
  J.precheck = function (phase, laneKey, perKey) {
    var L = this.D.lanes[laneKey], fx = this.D.lanes["1"].check_fixed, per = L.per_slot[perKey || phase];
    var n = this.pairs.length, us = [], ud = [], size = this.size;
    this.pairs.forEach(function (s) { if (per[s][0]) us.push(s); });
    this.pairs.forEach(function (s) { if (per[s][1]) ud.push(s); });
    var items = [JSON.parse(JSON.stringify(fx.racks))], it = this.it;
    if (it) items.push({ name: "item_type", result: "pass", detail: (n - us.length) + " caps measured: all " + it.label + "s", slots: [] });
    else items.push({ name: "tube_size", result: "pass", detail: (n - us.length) + " caps measured: all " + size + " mL", slots: [] });
    items.push({ name: it ? "items_to_move" : "tubes_to_move", result: "pass",
      detail: (n - us.length) + " of " + n + " chosen slots hold a " + (it ? it.word : "tube"), slots: [] });
    items.push({ name: "destination_slots", result: "pass", detail: (n - ud.length) + " of " + n + " free", slots: [] });
    if (us.length || ud.length)
      items.push({ name: "not_seen", result: phase === "rest" ? "later" : "fix",
        detail: phase === "rest" ? "hidden by the arm, checked from the look pose after Start" : "still hidden",
        slots: us.concat(ud.map(function (s) { return "to " + s; })) });
    if (phase === "rest") { items.push(JSON.parse(JSON.stringify(fx.gripper))); items.push(JSON.parse(JSON.stringify(fx.arm))); }
    items.forEach(function (it) { it.phase = phase; });
    var entry = { phase: phase, t_job_s: this.t(), wall: this.clock(),
      result: items.some(function (x) { return x.result === "fix"; }) ? "fix" : "pass", items: items };
    this.prechecks.push(entry);
    return entry;
  };

  J.beforeTube = function (line) {
    this.mark("boundary", { line: line });
    if (this.script) {
      if (this.script.stop_before === line) return "stop";
      if ((this.script.pause_before || []).indexOf(line) >= 0) return "pause";
      return null;
    }
    if (this.flags.stop) { this.flags.stop = false; return "stop"; }
    if (this.flags.pause) { this.flags.pause = false; return "pause"; }
    return null;
  };

  /* The job, step by step as runner.run; a yield is a motion segment or a question. */
  J.flow = function* () {
    var self = this, D = this.D, L1 = D.lanes["1"], a;
    this.setState("checking");
    var rest = this.precheck("rest", "1");
    a = yield { ask: "ready", check: rest };
    if (a.button !== "start") {
      this.ended = "cancelled"; this.finished_t = this.t(); this.setState("done");
      return;
    }
    this.setState("running");
    yield { seg: "start", data: L1.start };
    this.setState("checking");
    this.precheck("look", "1");
    this.setState("running");
    var line = 0, stopped = false, loads = parseInt(this.order.loads || 1, 10);
    for (var load = 1; load <= loads; load++) {
      if (load > 1) {
        var ret = this.lane.returns[this.armState];
        yield { seg: "return", data: ret };
        if (!(yield* this.relookPlacements(load - 1, this.lane, ret))) this.lookPlacements(load - 1);
        this.armState = ret.to;
        this.load = load; this.lane = D.lanes[String(load)];
        this.setState("attention");
        var sw = this.lane.swap, m = this.message(sw.message);
        a = yield { ask: "swap", message: m };
        this.answerMsg(m, a.button, a.waited);
        if (a.button !== "continue") { stopped = true; break; }
        this.setState("checking");
        this.swapRacks();
        if (sw.track) {                          // step 13: the check looks a second time (runner.run_precheck relook)
          this.swaps.push({ load: load, t_job_s: this.t(), racks: JSON.parse(JSON.stringify(sw.racks)) });
          sw.found.forEach(function (f) { self.event(f); });
          yield { seg: "track", data: sw.track, from: 0, to: sw.t_event };
          this.event(JSON.parse(JSON.stringify(sw.event)));
          this.precheck("look", String(load));
          yield { seg: "track", data: sw.track, from: sw.t_event, to: sw.track.dur };
        } else {
          yield { seg: "still", dur: sw.check_s };
          this.swaps.push({ load: load, t_job_s: this.t(), racks: JSON.parse(JSON.stringify(sw.racks)) });
          sw.found.forEach(function (f) { self.event(f); });
          this.precheck("look", String(load));
        }
        this.setState("running");
      }
      this.loads.push({ load: load, t_job_s: this.t() });
      stopped = yield* this.runLoad(load, line);
      line += this.pairs.length;
      if (stopped) break;
    }
    this.ended = stopped ? "stopped" : "done";
    // finish_job: to the look pose, the camera's final look
    var fin = this.lane.returns[this.armState];
    yield { seg: "return", data: fin };
    this.armState = fin.to;
    if (!(yield* this.relookPlacements(null, this.lane, fin))) this.lookPlacements(null);
    this.finished_t = this.t();
    this.current = null;
    this.setState("done");
  };

  J.runLoad = function* (load, line0) {
    var stopAll = false, self = this;
    for (var k = 0; k < this.pairs.length; k++) {
      var line = line0 + k + 1, s = this.pairs[k];
      var row = { line: line, load: load, from: { rack: this.src, slot: s }, to: { rack: this.dst, slot: s }, attempts: [],
        messages: [], cell_time_s: 0.0, start_job_s: this.t(), _work: [this.work, null] };
      this.tubes.push(row);
      if (stopAll) { row.end = "not_attempted"; continue; }
      var ask = this.beforeTube(line);
      if (ask === "pause") {
        this.event({ operator: "pause" });
        this.setState("paused");
        var a = yield { ask: "paused" };
        ask = a.button;
        this.event({ operator: ask, waited_s: r3(a.waited) });
        this.setState("running");
      }
      if (ask === "stop") {
        this.event({ operator: "stop" });
        row.end = "not_attempted"; stopAll = true;
        continue;
      }
      this.current = [line, s, s];
      this.changed();
      var key = this.armState + ">" + s, e = this.lane.edges[key];
      if (!e) throw new Error("not in the library: " + this.load + " " + key);
      this.mark("tube_start", { line: line, src: s });
      yield { seg: "tube", data: e, slot: s };
      var att = { outcome: e.outcome, actions: e.actions.slice(), placed_at: e.placed_at ? e.placed_at.slice() : null,
        robot_cycle_s: e.rc };
      if (this.it) { att.after_place = e.ap ? JSON.parse(JSON.stringify(e.ap)) : null; att.held_after = false; }
      row.attempts.push(att);
      row.cell_time_s = r3(row.cell_time_s + e.rc);
      if (e.msg) {                            // step 13: an info line (a re-seat after the look); the robot goes on
        var mm = this.message(e.msg, line);
        mm.tube = e.msg.tube; mm.where = e.msg.where; mm.outcome = e.msg.outcome;
        row.messages.push(mm.id);
      }
      row.end = "placed";
      delete self.contents[this.src + " " + s];
      self.contents[this.dst + " " + s] = true;
      row._work[1] = this.work;
      this.mark("tube_end", { line: line });
      this.current = null;
      this.armState = e.to;
      this.changed();
    }
    return stopAll;
  };

  J.swapRacks = function () {                // the operator's swap: a full source rack, an empty destination rack
    var self = this, t0 = this.lane.tubes0;
    Object.keys(t0).forEach(function (k) { self.tubePose[k] = t0[k]; });
    this.contents = {};
    this.D.slots.forEach(function (s) { self.contents[self.src + " " + s] = true; });
  };

  J.relookPlacements = function* (load, L, ret) {
    // step 13 (runner.look_placements relook): with a destination the job start could not measure, the look at the
    // placements is taken from the second look pose (the arm there and back, as recorded); only verdicts change
    var fr = L.final_relook;
    if (!fr) return false;
    var placed = this.tubes.filter(function (r) {
      return (load === null || r.load === load) && !("camera_after" in r) && r.end === "placed";
    });
    if (!placed.length) return false;
    var rl = ret.relook;                   // the motion as recorded after the return from the arm's state
    yield { seg: "track", data: rl.track, from: 0, to: rl.t_event };
    this.event(JSON.parse(JSON.stringify(fr.event)));
    this.lookPlacements(load, fr.placed_seen);
    yield { seg: "track", data: rl.track, from: rl.t_event, to: rl.track.dur };
    return true;
  };

  J.lookPlacements = function (load, seenOverride) {
    var D = this.D;
    this.tubes.forEach(function (r) {
      if ((load !== null && r.load !== load) || "camera_after" in r) return;
      var L = D.lanes[String(r.load)], last = r.attempts.length ? r.attempts[r.attempts.length - 1] : null;
      if (r.end === "placed" && last && last.placed_at) r.camera_after = (seenOverride || L.placed_seen)[last.placed_at[1]];
      else if (IN_SOURCE_ENDS.indexOf(r.end) >= 0) {
        var st = L.source_seen[r.from.slot];
        r.camera_after = { occupied: "seen", empty: "empty" }[st] || "hidden";
      }
    });
  };

  /* ---------- driving: questions and motion ---------- */
  J.resume = function (answer) {
    var r = this.gen.next(answer);
    if (r.done) { this.seg = null; this.question = null; this.done = true; this.changed(); return; }
    var v = r.value;
    if (v.ask) { this.question = v; this.qWaited = 0; this.seg = null; this.qid = (this.qid || 0) + 1; this.changed(); return; }
    this.question = null;
    this.startSeg(v);
  };
  J.answer = function (button) {
    if (!this.question) return;
    var w = this.qWaited;
    this.question = null;
    this.resume({ button: button, waited: w });
  };
  J.wait = function (dt) {                    // the operator's time on a question: waiting time
    if (this.question) { this.qWaited += dt; this.waited += dt; this.changed(); }
  };
  J.advance = function (dt) {                 // dt: simulated seconds to play
    var guard = 0;
    while (dt > 1e-12 && this.seg && guard++ < 1000) {
      var s = this.seg, take = Math.min(dt, s.len - this.segU);
      this.segU += take; dt -= take; this.sim += take;
      this.work = s.w0 + s.work(this.segU);
      this.applyPose(s, this.segU);
      if (s.acts) this.fireActs(s, this.segU);
      if (this.segU >= s.len - 1e-12) { this.endSeg(s); this.resume(undefined); }
    }
  };
  J.finish = function () {                    // play to the next question or the end
    while (this.seg) this.advance(this.seg.len - this.segU + 1e-9);
  };

  J.startSeg = function (v) {
    var s = { kind: v.seg, w0: this.work, sim0: this.sim, v: v };
    if (v.seg === "start") {
      var d = track(v.data, true);
      s.tr = d; s.len = v.data.dur; s.t0 = 0;           // from the job's start (the arm still until the first sample)
      var wEnd = v.data.w_end;
      s.work = function (u) { return Math.min(u, wEnd); };
    } else if (v.seg === "return") {
      s.tr = track(v.data); s.len = v.data.dur; s.t0 = 0;
      s.work = function (u) { return u; };
    } else if (v.seg === "track") {          // step 13: a recorded motion from the look pose (the second look)
      var td = track(v.data);
      s.tr = td; s.t0 = v.from; s.len = v.to - v.from;
      // where the arm is: the recording's full turns of each joint, and its small rest difference blended out
      var q0 = lerpRow(td.q, at(td.t, v.from)[0], at(td.t, v.from)[1]), sh = new Array(6);
      for (var jj = 0; jj < 6; jj++) {
        var tn = Math.round((this.pose.q[jj] - q0[jj]) / (2 * Math.PI)) * 2 * Math.PI;
        sh[jj] = [tn, this.pose.q[jj] - q0[jj] - tn];
      }
      s.sh = sh;
      s.work = function (u) { return u; };
    } else if (v.seg === "still") {
      s.len = v.dur; s.work = function (u) { return u; };
    } else {                                   // a tube: transit, then the slot's body
      var e = v.data, tr = track(e), body = this.lane.bodies[e.b || v.slot], bd = track(body, true);   // step 10: a variant
      var tb = tr.t[tr.t.length - 1], kturn = Math.round((tr.q[tr.q.length - 1][5] - bd.q[0][5]) / Math.PI);
      s.tr = tr; s.tb = tb; s.bd = bd; s.body = body; s.len = e.total; s.t0 = 0;
      s.scale = (e.total - tb) / body.dur;     // the body over the transit's own recorded body time
      // the last wrist joint's half turns, and (step 10) the other joints' full turns: the body where the transit is
      var qe = tr.q[tr.q.length - 1], turns = new Array(6);
      for (var j = 0; j < 5; j++) turns[j] = Math.round((qe[j] - bd.q[0][j]) / (2 * Math.PI)) * 2 * Math.PI;
      turns[5] = kturn * Math.PI;
      s.turns = turns;
      var off = new Array(6);
      for (j = 0; j < 6; j++) off[j] = qe[j] - bd.q[0][j] - turns[j];
      s.off = off; s.gTr = e.g;
      if (!e._res) e._res = dec(e.res, 6, 1e-4);   // this transfer's own correction to the body, every res_dt s
      s.res = e._res; s.resDt = this.lane.res_dt;
      var rc = e.rc;
      s.work = function (u) { return Math.min(u, rc); };
      s.slot = v.slot; s.tube = tubeName(this.src, v.slot);
      if (e.acts && e.acts.length) { s.acts = e.acts; s.nAct = 0; }
    }
    this.seg = s; this.segU = 0;
    if (s.len <= 1e-12) { this.endSeg(s); this.resume(undefined); }
    else this.applyPose(s, 0);
  };
  J.fireActs = function (s, u) {          // the cell's own steps (runner._activity), at their recorded moment
    while (s.acts && s.nAct < s.acts.length && s.acts[s.nAct].dt <= u + 1e-9) {
      var a = s.acts[s.nAct++];
      this.activity = { text: a.activity.text, look: a.activity.look, wall: this.clock(), t_job_s: this.t() };
      if (a.event) this.event(JSON.parse(JSON.stringify(a.event)));
      this.changed();
    }
  };
  J.endSeg = function (s) {
    this.applyPose(s, s.len);
    this.work = s.w0 + s.work(s.len);
    if (s.acts) this.fireActs(s, Infinity);
    if (s.kind === "tube") { this.tubePose[s.tube] = s.body.tube_end; this.held = null; this.heldPose = null; }
    this.seg = null;
  };
  J.applyPose = function (s, u) {
    var r;
    if (s.kind === "still") return;
    if (s.kind === "track") {
      r = at(s.tr.t, s.t0 + u);
      var qt = lerpRow(s.tr.q, r[0], r[1]), wb = Math.max(0, 1 - u / BLEND_S);
      for (var k3 = 0; k3 < 6; k3++) qt[k3] += s.sh[k3][0] + s.sh[k3][1] * wb;
      this.pose = { q: qt, g: s.v.data.g, phase: null };
      return;
    }
    if (s.kind === "start" || s.kind === "return") {
      r = at(s.tr.t, s.t0 + u);
      this.pose = { q: lerpRow(s.tr.q, r[0], r[1]), g: s.tr.g ? lerpRow(s.tr.g, r[0], r[1]) : s.v.data.g, phase: null };
      return;
    }
    if (u <= s.tb) {
      r = at(s.tr.t, u);
      this.pose = { q: lerpRow(s.tr.q, r[0], r[1]), g: s.gTr, phase: this.D.phases[s.v.data.ph[r[0]]] };
      this.held = null;
      return;
    }
    var ub = (u - s.tb) / s.scale;             // body time
    r = at(s.bd.t, ub);
    var q = lerpRow(s.bd.q, r[0], r[1]), wgt = Math.max(0, 1 - (u - s.tb) / BLEND_S);
    for (var jt = 0; jt < 6; jt++) q[jt] += s.turns[jt];
    var x = Math.min((u - s.tb) / s.resDt, s.res.length - 1), kr = Math.floor(x), fr = x - kr;
    var ra = s.res[kr], rb = s.res[Math.min(kr + 1, s.res.length - 1)];
    if (kr === s.res.length - 2) fr = Math.min(1, ((u - s.tb) - kr * s.resDt) / Math.max(1e-9, (s.len - s.tb) - kr * s.resDt));
    for (var j = 0; j < 6; j++) q[j] += s.off[j] * wgt + ra[j] + (rb[j] - ra[j]) * fr;
    this.pose = { q: q, g: lerpRow(s.bd.g, r[0], r[1]), phase: this.D.phases[s.body.ph[r[0]]] };
    if (s.body.held[r[0]]) { this.held = s.tube; this.heldPose = lerpRow(s.bd.hp, r[0], r[1]); this.tubePose[s.tube] = this.heldPose; }
  };

  /* ---------- the screens' status (server.py snapshot, time_left) ---------- */
  J.timeLeft = function (nLeft) {
    if ((this.state !== "running" && this.state !== "checking") || nLeft <= 0) return null;
    var spans = this.tubes.filter(function (t) { return t._work && t._work[1] !== null && t.attempts.length; })
      .map(function (t) { return t._work[1] - t._work[0]; });
    var mean = spans.length ? spans.reduce(function (x, y) { return x + y; }, 0) / spans.length : NOMINAL_CYCLE_S[this.type];
    var now = this.work, cur = null;
    for (var i = this.tubes.length - 1; i >= 0; i--) { var t = this.tubes[i]; if (t._work && t._work[1] === null && !t.end) { cur = t; break; } }
    var inTube = cur ? Math.min(now - cur._work[0], mean) : 0.0;
    var left = Math.max(0.0, nLeft * mean - inTube);
    var fin = new Date(this.startTime.getTime() + 1000 * (this.t() + left) + 30000);
    return { s: r1(left), min: Math.max(1, Math.round(left / 60)), finish: pad(fin.getHours()) + ":" + pad(fin.getMinutes()),
      mean_s: r2(mean), from: spans.length ? "job" : "nominal", tubes: nLeft };
  };
  J.snapshot = function () {
    var self = this, srcS = {}, dstS = {}, marks = { src: {}, dst: {} };
    this.D.slots.forEach(function (s) {
      srcS[s] = self.contents[self.src + " " + s] ? "full" : "empty";
      dstS[s] = self.contents[self.dst + " " + s] ? "full" : "empty";
    });
    var load = this.loads.length ? this.loads[this.loads.length - 1].load : 1;
    this.tubes.forEach(function (row) {
      if (row.load !== load) return;
      var a = row.from.slot, b = row.to.slot;
      if (row.end === "placed") { srcS[a] = "taken"; dstS[b] = "placed"; }
      else if (row.end === "stopped_here" || row.end === "held") marks.src[a] = "stopmark";
    });
    var step = null;
    if (this.current) {
      step = PHASE_STEP[this.pose.phase] || "look";
      if (step === "carry" || step === "place") { srcS[this.current[1]] = "taken"; marks.dst[this.current[2]] = "now"; }
      else marks.src[this.current[1]] = "now";
    }
    var done = this.tubes.filter(function (t) { return t.end; }).length;
    var moved = this.tubes.filter(function (t) { return t.end === "placed"; }).length;
    var total = this.pairs.length * parseInt(this.order.loads || 1, 10);
    var q = this.question, qOut = null;
    if (q) {
      if (q.ask === "ready") qOut = { id: this.qid, kind: "ready", message: null, buttons: ["start", "back"], check: q.check };
      else if (q.ask === "paused") qOut = { id: this.qid, kind: "paused", message: null, buttons: ["resume", "stop"] };
      else qOut = { id: this.qid, kind: "swap", message: this.msgOut(q.message), buttons: ["continue", "stop"] };
    }
    var extra = {};
    if (this.it)                              // step 9: as server.py snapshot for an item job
      extra = { item: JSON.parse(JSON.stringify(this.it)), holders: this.D.holders, activity: this.activity };
    return Object.assign({ phase: this.done ? "report" : "job", state: this.state, job: this.order, src: this.src, dst: this.dst }, extra, {
      racks: { src: srcS, dst: dstS, marks: marks, chosen: this.pairs.slice().sort() },
      current: this.current ? { line: this.current[0], from: this.current[1], to: this.current[2], step: step } : null,
      progress: { done: done, moved: moved, total: total, load: load, loads: parseInt(this.order.loads || 1, 10) },
      clock: this.clock(), t_job_s: this.t(), working_s: r1(this.work), waited_s: r1(this.waited),
      left: this.timeLeft(total - done), messages: this.messages.map(function (m) { return self.msgOut(m); }),
      prechecks: this.prechecks, question: qOut, report: this.done && this.tubes.length ? this.report() : null });
  };
  J.msgOut = function (m) {
    var o = {};
    ["id", "level", "code", "title", "happened", "robot_did", "you_do", "buttons", "answer", "answered_wall", "wall", "tube",
      "where", "line"].forEach(function (k) { o[k] = m[k] === undefined ? null : m[k]; });
    o.type = LEVEL_WORDS[m.level] || m.level;
    o.operator = m.answer !== null && m.answer !== undefined ? operatorWords(m) : null;
    return o;
  };

  /* ---------- the report (runner.report, note_for) ---------- */
  J.report = function () {
    var self = this, rows = [], notices = 0, stops = 0, info = 0, moved = 0, notMoved = 0, unconf = 0, work = 0;
    this.messages.forEach(function (m) { notices += m.level === "notice"; stops += m.level === "stop"; info += m.level === "info"; });
    this.tubes.forEach(function (r) {
      var end = r.end || "not_attempted", last = r.attempts.length ? r.attempts[r.attempts.length - 1] : null;
      var fin = null, result = "not_moved", reason = null, seen = null;
      if (end === "placed" && last && last.placed_at) {
        seen = r.camera_after === undefined ? null : r.camera_after;
        fin = { rack: last.placed_at[0], slot: last.placed_at[1] };
        result = seen === "seated" ? "moved" : "unconfirmed";
      } else if (end === "not_attempted" || end === "excluded" || end === "stopped_here") {
        fin = { rack: self.src, slot: r.from.slot };
        reason = { not_attempted: "not_attempted", excluded: "precheck", stopped_here: "stopped" }[end];
        seen = r.camera_after === undefined ? null : r.camera_after;
      }
      if (IN_SOURCE_ENDS.indexOf(end) >= 0 && seen === "empty") fin = null;
      if (result === "moved") moved++; else if (result === "unconfirmed") unconf++; else notMoved++;
      work += r.cell_time_s;
      rows.push({ line: r.line, load: r.load, from: r.from, to: r.to, final: fin, result: result, reason: reason,
        camera_after: seen, start_s: r2(r.start_job_s), cell_time_s: r2(r.cell_time_s), messages: r.messages,
        note: words(noteFor(r, reason, seen, self.messages), self.it), stops: [], attempts: r.attempts });
    });
    var jobS = this.finished_t, st = this.startTime, head = { format: "tube-transfer-report/1", job: this.order };
    if (this.it) {                            // runner.report: the item type, its words and the holders' names
      head.item = { type: this.it.type, label: this.it.label, word: this.it.word, words: this.it.words, holder: this.it.holder };
      head.holders = {};
      [this.src, this.dst].forEach(function (x) {
        head.holders[x] = { name: rackName(x), naming: ROW_NAMED.indexOf(x) >= 0 ? "rows" : "letters" };
      });
    }
    return Object.assign(head, { cell: "Cell 1", settings: "V2", started: iso(st, false),
      finished: jobS === null ? null : iso(new Date(st.getTime() + jobS * 1000), true), end: this.ended,
      precheck: this.prechecks, swaps: this.swaps,
      summary: { planned: rows.length, moved: moved, not_moved: notMoved, unconfirmed: unconf, notices: notices, stops: stops,
        info: info, tube_time_s: r2(work), job_s: jobS, working_s: r3(this.work), waited_s: r3(this.waited) },
      tubes: rows, messages: this.messages, events: this.events, final_error: null });
  };
  function noteFor(r, reason, seen, messages) {
    // runner._note: the reasons first, else the titles of the line's own messages (step 13: an info line)
    var ms = (messages || []).filter(function (m) { return r.messages.indexOf(m.id) >= 0; });
    var note = reason === "not_attempted" ? "Job stopped before this tube." :
      reason === "precheck" ? "Left in place: the pre-start check found a problem and the operator chose Start anyway." :
      ms.map(function (m) { return m.title + "."; }).join(" ");
    if (IN_SOURCE_ENDS.indexOf(r.end) >= 0 && seen === "empty") note = (note ? note + " " : "") + "The camera does not see it in its own slot at the end: check it.";
    return note;
  }

  /* ---------- the report files (report.py) ---------- */
  var CSV_COLUMNS = ["Job", "Line", "Load", "Tube size (mL)", "From rack", "From slot", "To rack", "To slot", "Ended in rack",
    "Ended in slot", "Result", "Start (s)", "Time (s)", "Messages", "Notes", "Robot record"];
  var ANSWER_WORDS = { "continue": "Continue", stop: "Stop job", skip: "Skip", check_again: "Check again", start_anyway: "Start anyway",
    back: "Back", tube_removed: "Tube removed", resume: "Resume", pause: "Pause", start: "Start" };
  var GATE_WORDS = { rack_moved: "rack moved", pre_place: "destination check", lower: "lowering", tilt: "tilt", release: "release",
    wrong_tube: "wrong tube size", source_empty: "source empty", unclear: "not seen", put_back: "put back", carry_low: "low carry" };
  var RESULT_WORDS = { moved: "moved", not_moved: "not moved", unconfirmed: "placed, not confirmed" };
  var REASON_WORDS = { returned: "put back in its slot", skipped: "source slot empty", removed_by_operator: "taken out by the operator",
    skipped_by_operator: "skipped by the operator", not_attempted: "job stopped", precheck: "left in place at start",
    stopped: "job stopped here", held: "still in the gripper" };
  function rackName(id) { return RACK_NAMES[id] || id || ""; }
  function pyFixed(x, n) { return (Math.round(x * Math.pow(10, n)) / Math.pow(10, n)).toFixed(n); }
  function outcomeWords(o) {
    o = (o || "").replace(/placed with correction/g, "placed, corrected");
    o = o.replace(/\b(?:destination )?(r(?:15|50)_(?:src|dst|aux)) \[(\d+), (\d+)\]/g, function (_, r, i, j) { return rackName(r) + " " + "ABCD"[+i] + (+j + 1); });
    o = o.replace(/\br(?:15|50)_(?:src|dst|aux)\b/g, function (m) { return rackName(m); });
    o = o.replace(/\b(?:destination |target )?((?:c2|b100|b250)_(?:src|dst)) \[(\d+), (\d+)\]/g, function (_, r, i, j) {
      return rackName(r) + " " + slotName(+i, +j, r); });
    o = o.replace(/\b(?:c2|b100|b250)_(?:src|dst)\b/g, function (m) { return rackName(m); });
    Object.keys(GATE_WORDS).forEach(function (k) { o = o.replace(new RegExp("\\b" + k + "\\b", "g"), GATE_WORDS[k]); });
    return o.replace(/_/g, " ");
  }
  function answerWords(a) {
    if (a === null || a === undefined) return "–";
    if (ANSWER_WORDS[a]) return ANSWER_WORDS[a];
    var s = String(a).replace(/_/g, " ");
    return s.charAt(0).toUpperCase() + s.slice(1).toLowerCase();
  }
  function operatorWords(m) {
    var ans = answerWords(m.answer);
    if (m.level === "notice" && m.answer === "continue") ans = "Seen";
    if (m.answered_wall && (m.level === "stop" || m.level === "attention")) ans += ", " + m.answered_wall;
    return ans;
  }
  var ITEM_CSV_COLUMNS = ["Job", "Line", "Load", "Item", "From rack", "From slot", "To rack", "To slot", "Ended in rack",
    "Ended in slot", "Result", "Look after place", "Start (s)", "Time (s)", "Messages", "Notes", "Robot record"];
  function lookAfter(t) {                     // report.look_after
    var looks = t.attempts.map(function (a) { return a.after_place; }).filter(function (x) { return x; });
    if (!looks.length) return "–";
    var st = looks[looks.length - 1], n = looks.reduce(function (k, x) { return k + (x.looks || 1); }, 0);
    return (LOOK_WORDS[st.state] || String(st.state).replace(/_/g, " ")) + (n > 1 ? " (" + n + " looks)" : "");
  }
  function checkName(name, it) {              // report.check_name
    var n = name.replace(/_/g, " ");
    if (it && it.word !== "tube") n = words(n, it).replace("items to move", it.words + " to move");
    return n;
  }
  function csvCell(v) { v = String(v); return /[",\r\n]/.test(v) ? '"' + v.replace(/"/g, '""') + '"' : v; }
  function toCSV(rep) {
    var job = rep.job, it = rep.item || null, lines = [(it ? ITEM_CSV_COLUMNS : CSV_COLUMNS).map(csvCell).join(",")];
    if (it) {
      rep.tubes.forEach(function (t) {
        var fin = t.final || {};
        lines.push([job.job_id, t.line, t.load, it.label, rackName(t.from.rack), t.from.slot, rackName(t.to.rack), t.to.slot,
          rackName(fin.rack), fin.slot || "", RESULT_WORDS[t.result], lookAfter(t), pyFixed(t.start_s, 1), pyFixed(t.cell_time_s, 1),
          t.messages.join(", "), t.note, t.attempts.map(function (a) { return words(outcomeWords(a.outcome), it); }).join("; ")].map(csvCell).join(","));
      });
      return "\ufeff" + lines.join("\r\n") + "\r\n";
    }
    rep.tubes.forEach(function (t) {
      var fin = t.final || {};
      lines.push([job.job_id, t.line, t.load, job.tube_size_ml, rackName(t.from.rack), t.from.slot, rackName(t.to.rack), t.to.slot,
        rackName(fin.rack), fin.slot || "", RESULT_WORDS[t.result], pyFixed(t.start_s, 1), pyFixed(t.cell_time_s, 1),
        t.messages.join(", "), t.note, t.attempts.map(function (a) { return outcomeWords(a.outcome); }).join("; ")].map(csvCell).join(","));
    });
    return "﻿" + lines.join("\r\n") + "\r\n";
  }
  function fmtTime(s) { s = Math.round(s || 0); return s >= 60 ? Math.floor(s / 60) + " min " + pad(s % 60) + " s" : s + " s"; }
  function esc(s) {
    return String(s).replace(/&/g, "&amp;").replace(/</g, "&lt;").replace(/>/g, "&gt;").replace(/"/g, "&quot;").replace(/'/g, "&#x27;");
  }
  function clockParts(rep) {
    var s = rep.summary;
    if (!rep.started || s.job_s === null || s.job_s === undefined) return null;
    var p = rep.started.split(/[-T:]/).map(Number), start = new Date(p[0], p[1] - 1, p[2], p[3], p[4], p[5]);
    var total = Math.round(s.job_s), work = Math.min(total, Math.round(s.working_s));
    return [start, new Date(start.getTime() + total * 1000), work, total - work];
  }
  function toHTML(rep, css) {
    var job = rep.job, s = rep.summary, byId = {}, out = [], it = rep.item || null;
    rep.messages.forEach(function (m) { byId[m.id] = m; });
    var endWords = { done: "Job done", stopped: "Job stopped", cancelled: "Job not started" };
    var slots = job.tubes === "all" ? "All" : job.tubes.length + " chosen", cp = clockParts(rep);
    var info = [it ? ["Item", it.label] : ["Tube size", job.tube_size_ml + " mL"], ["From", rackName(job.from_rack)], ["To", rackName(job.to_rack)],
      ["Slots", slots + ", loads " + (job.loads || 1)], ["Started", cp ? hms(cp[0]) : "–"], ["Finished", cp ? hms(cp[1]) : "–"],
      ["Operator", job.operator || "–"], ["Result", endWords[rep.end] || rep.end || ""]];
    out.push("<!DOCTYPE html>", '<html lang="en"><head><meta charset="utf-8">', "<title>Labware Transfer · Job report " + esc(job.job_id) + "</title>",
      "<style>" + css.replace("JOBID", job.job_id.replace(/"/g, "")) + "</style></head><body><div class=sheet>",
      '<div class=top><div><div class=brand>Labware Transfer</div><h1>Job report</h1></div>',
      "<div class=id><b>" + esc(job.job_id) + "</b><br>" + esc(rep.cell || "") + "<br>" + esc((job.created || "").slice(0, 10)) + "</div></div>", "<dl class=info>");
    info.forEach(function (kv) { out.push("<dt>" + esc(kv[0]) + "</dt><dd>" + esc(String(kv[1])) + "</dd>"); });
    out.push("</dl><div class=sum>");
    [["Moved", s.moved + "<small> of " + s.planned + "</small>", ""], ["Not moved", String(s.not_moved), ""], ["Notices", String(s.notices), ""],
      ["Stops", String(s.stops), ""], ["Working time", cp ? fmtTime(cp[2]) : "–", " t"], ["Waited for operator", cp ? fmtTime(cp[3]) : "–", " t"]]
      .forEach(function (t) { out.push("<div><div class=k>" + t[0] + '</div><div class="v' + t[2] + '">' + t[1] + "</div></div>"); });
    out.push("</div>");
    if (s.unconfirmed) out.push("<div class=pre><b>Placed, not confirmed by the camera:</b> " + s.unconfirmed + ".</div>");
    (rep.precheck || []).forEach(function (pc) {
      var word = pc.result === "pass" ? "passed" : "found something to fix", when = pc.phase === "rest" ? "before start" : "from the look position";
      var items = pc.items.map(function (x) { return checkName(x.name, it) + ": " + x.detail; }).join("; ");
      var extra = pc.started_anyway ? " Started anyway; left in place: " + pc.started_anyway.join(", ") + "." : "";
      out.push("<div class=pre><b>Check " + when + " " + word + "</b> at " + esc(pc.wall) + ": " + esc(items) + "." + esc(extra) + "</div>");
    });
    out.push("<h2>Each " + (it ? it.word : "tube") + "</h2><table><thead><tr><th>#</th><th>From</th><th>To</th><th>Ended in</th><th>Result</th>" +
      (it ? "<th>Look after place</th>" : "") + "<th class=r>Time</th><th>Message</th><th>Notes</th></tr></thead><tbody>");
    rep.tubes.forEach(function (t) {
      var fin = t.final, ended = fin ? rackName(fin.rack).replace(" 15 mL", "").replace(" 50 mL", "") + " " + fin.slot : "–";
      if (it && fin) ended = rackName(fin.rack).split(" ")[0] + " " + fin.slot;
      var msgs = t.messages.filter(function (i) { return byId[i]; }).map(function (i) { return byId[i]; });
      var mark = msgs.some(function (m) { return m.level === "notice" || m.level === "stop"; }) || t.result !== "moved";
      var res = RESULT_WORDS[t.result].charAt(0).toUpperCase() + RESULT_WORDS[t.result].slice(1);
      if (t.reason) res += " (" + (REASON_WORDS[t.reason] || t.reason) + ")";
      out.push("<tr" + (mark ? " class=mark" : "") + "><td>" + t.line + "</td><td>" + esc(t.from.slot) + "</td><td>" + esc(t.to.slot) +
        "</td><td class=nw>" + esc(ended) + "</td><td>" + esc(res) + "</td>" + (it ? "<td>" + esc(lookAfter(t)) + "</td>" : "") +
        "<td class=r>" + pyFixed(t.cell_time_s, 1) + " s</td><td class=lvl>" +
        esc(msgs.map(function (m) { return m.id; }).join(", ")) + "</td><td>" + esc(t.note) + "</td></tr>");
    });
    out.push("</tbody></table>");
    if (rep.messages.length) {
      out.push("<h2>Messages</h2><table><thead><tr><th>#</th><th>Time</th><th>Type</th><th>Where</th>" +
        "<th>What happened and what the robot did</th><th>Operator</th></tr></thead><tbody>");
      rep.messages.forEach(function (m) {
        var where = m.where ? rackName(m.where.rack) + " " + m.where.slot : "–";
        out.push("<tr><td>" + m.id + "</td><td class=nw>" + esc(m.wall) + "</td><td class=lvl>" + LEVEL_WORDS[m.level] + "</td><td class=nw>" +
          esc(where) + "</td><td><b>" + esc(m.title) + ".</b> " + esc(m.robot_did) + "</td><td>" + esc(String(operatorWords(m))) + "</td></tr>");
      });
      out.push("</tbody></table>");
    }
    out.push("<div class=sign><div>Operator</div><div>Checked by</div><div>Date</div></div>");
    var foot = "Finished = Started + working time + time waited for the operator. The cell's clock " +
      "stands still while it waits for the operator; the tube times are the robot's own working time for " +
      "each tube. Result “Moved”: placed in its destination slot and seen seated by the camera. ";
    if (it) foot = words(foot, it) + "Look after place: the camera's look at each slot right after the place; a " +
      it.word + " not seen seated is picked up and placed again. ";
    out.push("<div class=foot>" + foot + "Spreadsheet of this report: " + esc(job.job_id) + ".csv.</div></div></body></html>");
    return out.join("\n");
  }

  /* ---------- the development check: a whole job, scripted ---------- */
  function compose(D, order, script, startTime, hz) {
    var job = new Job(D, order, { script: script, startTime: startTime }), samples = [], guard = 0;
    function rec() { samples.push([r3(job.sim), r3(job.work), Array.from(job.pose.q).map(function (x) { return Math.round(x * 1e5) / 1e5; }), job.current ? job.current[0] : null]); }
    rec();
    while (!job.done && guard++ < 1e6) {
      if (job.question) {
        var k = job.question.ask;
        job.answer(k === "ready" ? "start" : k === "paused" ? (script.paused_answer || "resume") : (script.swap_answer || "continue"));
      } else if (hz) { job.advance(1 / hz); if (!job.question) rec(); }   // no sample while the robot waits (as the real trace)
      else job.finish();
    }
    job.samples = samples;
    return job;
  }

  var API = { Job: Job, unpack: unpack, compose: compose, toCSV: toCSV, toHTML: toHTML, track: track, at: at, lerpRow: lerpRow,
    slotIdx: slotIdx, slotName: slotName, tubeName: tubeName, PHASE_STEP: PHASE_STEP, words: words };
  if (typeof module !== "undefined" && module.exports) module.exports = API;
  else root.TT_ENGINE = API;
})(typeof window !== "undefined" ? window : this);
