/* Labware Transfer mockups: sample data for one 15 mL job (24 tubes, Source 15 mL to Destination 15 mL).
   Invented for the step 1 designs. The times follow the measured means (about 5.4 s per 15 mL tube, simulated
   cell time); the events follow the robot's real responses. Formats: docs/T035-design.md. */

var TT = window.TT || {};

TT.racks = {
  r15_src: { name: "Source 15 mL", size: 15, rows: 4, cols: 6 },
  r15_dst: { name: "Destination 15 mL", size: 15, rows: 4, cols: 6 },
  r15_aux: { name: "Spare 15 mL", size: 15, rows: 4, cols: 6 },
  r50_src: { name: "Source 50 mL", size: 50, rows: 3, cols: 4 },
  r50_dst: { name: "Destination 50 mL", size: 50, rows: 3, cols: 4 },
  r50_aux: { name: "Spare 50 mL", size: 50, rows: 3, cols: 4 }
};

TT.slotNames = function (rack) {
  var r = TT.racks[rack], out = [];
  for (var i = 0; i < r.rows; i++) for (var j = 0; j < r.cols; j++) out.push("ABCD"[i] + (j + 1));
  return out;
};

/* The job order (format tube-transfer-job/1). */
TT.job = {
  format: "tube-transfer-job/1",
  job_id: "J-20261210-007",
  created: "2026-12-10T14:02:05",
  tube_size_ml: 15,
  from_rack: "r15_src",
  to_rack: "r15_dst",
  tubes: "all",
  slot_map: "same",
  order: "rows",
  loads: 1,
  operator: "Operator 0142"
};

/* Each tube as it ended (result: moved | returned | skipped | not_attempted). */
TT.tubes = [
  ["A1", "moved", 5.6], ["A2", "moved", 5.3], ["A3", "moved", 5.4], ["A4", "moved", 5.3],
  ["A5", "moved", 5.5], ["A6", "moved", 5.4], ["B1", "moved", 5.4], ["B2", "moved", 5.3],
  ["B3", "returned", 8.1], ["B4", "moved", 5.4], ["B5", "moved", 5.3], ["B6", "moved", 5.5],
  ["C1", "moved", 5.4], ["C2", "moved", 9.7], ["C3", "moved", 5.3], ["C4", "moved", 11.6],
  ["C5", "moved", 5.4], ["C6", "moved", 5.5], ["D1", "moved", 5.3], ["D2", "moved", 5.4],
  ["D3", "moved", 5.4], ["D4", "moved", 5.3], ["D5", "moved", 5.5], ["D6", "skipped", 1.4]
].map(function (r, k) {
  return { line: k + 1, from: r[0], to: r[0], result: r[1], cell_time_s: r[2] };
});
(function () { var t = 0; TT.tubes.forEach(function (x) { x.start_s = Math.round(t * 10) / 10; t += x.cell_time_s; }); })();

/* Messages of the job, in the order they came (format tube-transfer-message/1). */
TT.messages = [
  {
    id: "M1", level: "notice", code: "destination_occupied", tube: "B3",
    where: { rack: "r15_dst", slot: "B3" },
    title: "Destination B3 is not empty",
    happened: "Another tube was already standing in Destination 15 mL, slot B3.",
    robot_did: "Put the tube back in its own slot, Source B3, and checked it is seated. This tube is not moved.",
    you_do: "Nothing now. After the job, take the extra tube out of Destination B3, then move tube B3.",
    buttons: ["continue", "stop"], answer: "continue",
    outcome: "operator notified: destination r15_dst [1, 2] occupied, tube returned to its source slot, not transferred"
  },
  {
    id: "M2", level: "info", code: "regrasp", tube: "C2",
    where: { rack: "r15_src", slot: "C2" },
    title: "Weak grip on C2: put back and grasped again",
    happened: "The grip weakened as tube C2 was lifted.",
    robot_did: "Put the tube back in its slot, looked, grasped it again and placed it in Destination C2.",
    you_do: "Nothing.",
    buttons: [], answer: null,
    outcome: "placed after put_back and regrasp"
  },
  {
    id: "M3", level: "stop", code: "grasp_failed", tube: "C4",
    where: { rack: "r15_src", slot: "C4" },
    title: "Tube C4 could not be gripped",
    happened: "The gripper closed on tube C4 but did not hold its cap.",
    robot_did: "Opened the gripper and moved clear. Tube C4 is still in Source C4. Nothing is in the gripper.",
    you_do: ["Check tube C4: cap on, standing upright, pushed fully down into its slot.",
             "Press Continue to try C4 again, or Skip to leave it in place."],
    buttons: ["continue", "skip", "stop"], answer: "continue", paused_s: 72,
    outcome: "operator called: grasp failed"
  },
  {
    id: "M4", level: "notice", code: "tube_missing", tube: "D6",
    where: { rack: "r15_src", slot: "D6" },
    title: "Source D6 is empty",
    happened: "The camera saw no tube in Source 15 mL, slot D6.",
    robot_did: "Skipped D6.",
    you_do: "Check where tube D6 is.",
    buttons: ["continue", "stop"], answer: "continue",
    outcome: "skipped: source empty"
  }
];
(function () {
  var at = { B3: 6.2, C2: 4.1, C4: 3.0, D6: 1.2 };
  TT.messages.forEach(function (m) {
    var t = TT.tubes.filter(function (x) { return x.from === m.tube; })[0];
    m.t_cell_s = Math.round((t.start_s + at[m.tube]) * 10) / 10;
    t.messages = (t.messages || []).concat(m.id);
  });
})();

TT.notes = {
  B3: "Destination B3 was not empty; tube put back in Source B3.",
  C2: "Weak grip in the lift: put back, grasped again, placed.",
  C4: "Not gripped: stopped. Operator checked the tube and pressed Continue; moved on the next try.",
  D6: "Source D6 was empty: skipped."
};

TT.summary = function () {
  var s = { planned: TT.tubes.length, moved: 0, not_moved: 0, notices: 0, stops: 0, info: 0, cell_time_s: 0, paused_s: 0 };
  TT.tubes.forEach(function (t) { if (t.result === "moved") s.moved++; else s.not_moved++; s.cell_time_s += t.cell_time_s; });
  TT.messages.forEach(function (m) {
    if (m.level === "notice") s.notices++; else if (m.level === "stop") s.stops++; else s.info++;
    s.paused_s += m.paused_s || 0;
  });
  s.cell_time_s = Math.round(s.cell_time_s * 10) / 10;
  return s;
};

TT.fmtTime = function (s) {
  s = Math.round(s);
  var m = Math.floor(s / 60), r = s % 60;
  return m ? m + " min " + (r < 10 ? "0" : "") + r + " s" : r + " s";
};
TT.fmtClock = function (s) {
  s = Math.round(s);
  var m = Math.floor(s / 60), r = s % 60;
  return m + ":" + (r < 10 ? "0" : "") + r;
};

window.TT = TT;

/* The tube system's own outcome for each tube (one per attempt, joined by "; "). */
TT.outcomes = {
  B3: TT.messages[0].outcome,
  C2: "placed after put_back and regrasp",
  C4: "operator called: grasp failed; placed",
  D6: "skipped: source empty"
};

TT.rackName = function (id) { return id ? TT.racks[id].name.replace(/\u00a0/g, " ") : ""; };

/* Wall-clock times: the job started at 14:02:50; the cell's clock stands still while it waits for the operator. */
TT.started = "2026-12-10T14:02:50";
TT.wall = function (cellS) {
  var paused = 0;
  TT.messages.forEach(function (m) { if (m.paused_s && m.t_cell_s <= cellS) paused += m.paused_s; });
  var s = 14 * 3600 + 2 * 60 + 50 + Math.round(cellS + paused);
  function two(n) { return (n < 10 ? "0" : "") + n; }
  return two(Math.floor(s / 3600)) + ":" + two(Math.floor(s / 60) % 60) + ":" + two(s % 60);
};
TT.messages.forEach(function (m) {
  m.wall = TT.wall(m.t_cell_s - 0.001);
  if (m.paused_s) m.answered_wall = TT.wall(m.t_cell_s);
});

/* Report rows in the order of the CSV columns (docs/T035-design.md, "Spreadsheet"). */
TT.csvColumns = ["job_id", "line", "tube_size_ml", "from_rack", "from_slot", "to_rack", "to_slot", "final_rack",
                 "final_slot", "result", "start_cell_s", "cell_time_s", "messages", "note", "system_outcome"];
TT.reportRows = function () {
  return TT.tubes.map(function (t) {
    var fin = t.result === "moved" ? [TT.job.to_rack, t.to] : (t.result === "returned" ? [TT.job.from_rack, t.from] : ["", ""]);
    return {
      job_id: TT.job.job_id, line: t.line, tube_size_ml: TT.job.tube_size_ml,
      from_rack: TT.rackName(TT.job.from_rack), from_slot: t.from, to_rack: TT.rackName(TT.job.to_rack), to_slot: t.to,
      final_rack: TT.rackName(fin[0]), final_slot: fin[1], result: t.result === "moved" ? "moved" : "not moved",
      start_cell_s: t.start_s.toFixed(1), cell_time_s: t.cell_time_s.toFixed(1), messages: (t.messages || []).join(" "),
      note: TT.notes[t.from] || "", system_outcome: TT.outcomes[t.from] || "placed"
    };
  });
};
TT.csv = function () {
  function q(v) { v = String(v); return /[",\n]/.test(v) ? '"' + v.replace(/"/g, '""') + '"' : v; }
  var lines = [TT.csvColumns.join(",")];
  TT.reportRows().forEach(function (r) { lines.push(TT.csvColumns.map(function (c) { return q(r[c]); }).join(",")); });
  return lines.join("\r\n") + "\r\n";
};
TT.downloadCSV = function () {
  var a = document.createElement("a");
  a.href = URL.createObjectURL(new Blob(["﻿" + TT.csv()], { type: "text/csv" }));
  a.download = TT.job.job_id + ".csv";
  document.body.appendChild(a); a.click(); a.remove();
};
