
const fs = require("fs");
const E = require(process.argv[2]);
const demo = process.argv[3], jobs = JSON.parse(fs.readFileSync(process.argv[4], "utf8")), out = process.argv[5];
const css = JSON.parse(fs.readFileSync(demo + "/report-css.js", "utf8").replace(/^window\.TT_REPORT_CSS = /, "").replace(/;\s*$/, ""));
(async () => {
  const lib = {};
  for (const z of ["15", "50", "cryo2", "bottle100", "bottle250"]) {
    if (!fs.existsSync(demo + "/data-" + z + ".js")) continue;
    const t = fs.readFileSync(demo + "/data-" + z + ".js", "utf8");
    lib[z] = await E.unpack(t.match(/= "([A-Za-z0-9+\/=]+)";/)[1]);
  }
  for (const j of jobs) {
    const script = { pause_before: j.pause ? [j.pause] : [], stop_before: j.stop || null };
    let res;
    try {
      const job = E.compose(lib[String(j.order.item || j.order.tube_size_ml)], j.order, script, new Date(2026, 11, 10, 10, 0, 0), 30);
      const rep = job.report();
      res = { report: rep, marks: job.marks, samples: job.samples, csv: E.toCSV(rep), html: E.toHTML(rep, css) };
    } catch (e) { res = { error: String(e && e.stack || e) }; }
    fs.writeFileSync(out + "/" + j.name + ".composed.json", JSON.stringify(res));
  }
})();
