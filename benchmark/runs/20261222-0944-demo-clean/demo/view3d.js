/* Labware Transfer demo: the 3D view of the cell (T035 step 7b, D77). Plain WebGL, no libraries. The cell's drawing comes
   from the compiled simulation model (operator_ui/demo/export_cell.py): the robot's body tree and its reduced meshes in
   neutral grey, the table, the racks and the tubes, lit as the simulator's scene (its two lights and the headlight). The robot's pose is computed from its joint angles as the
   simulator does (the export checks this computation against the simulator's). The view starts where the server's
   live view looks from (the front of the table); a drag turns it, a double tap turns it back.

   One WebGL canvas draws; every visible view (a <canvas class="tt3d">) gets a copy, so the Run screen and the small
   view in a dialog show the same picture. */
(function (root) {
  "use strict";
  var V = { cell: null, gl: null, canvas: null, prog: null, bufs: {}, view: null, sizeKey: "15" };

  /* ---------- small math (column-major 4 x 4) ---------- */
  function qmul(a, b) {
    return [a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3], a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
      a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1], a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]];
  }
  function qrot(q, v) {
    var w = q[0], x = q[1], y = q[2], z = q[3];
    return [(1 - 2 * (y * y + z * z)) * v[0] + 2 * (x * y - z * w) * v[1] + 2 * (x * z + y * w) * v[2],
      2 * (x * y + z * w) * v[0] + (1 - 2 * (x * x + z * z)) * v[1] + 2 * (y * z - x * w) * v[2],
      2 * (x * z - y * w) * v[0] + 2 * (y * z + x * w) * v[1] + (1 - 2 * (x * x + y * y)) * v[2]];
  }
  function add(a, b) { return [a[0] + b[0], a[1] + b[1], a[2] + b[2]]; }
  function sub(a, b) { return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]; }
  function mat(p, q, s) {                     // translation p, rotation q, scale s
    var w = q[0], x = q[1], y = q[2], z = q[3];
    var r = [1 - 2 * (y * y + z * z), 2 * (x * y + z * w), 2 * (x * z - y * w),
      2 * (x * y - z * w), 1 - 2 * (x * x + z * z), 2 * (y * z + x * w),
      2 * (x * z + y * w), 2 * (y * z - x * w), 1 - 2 * (x * x + y * y)];
    return new Float32Array([r[0] * s[0], r[1] * s[0], r[2] * s[0], 0, r[3] * s[1], r[4] * s[1], r[5] * s[1], 0,
      r[6] * s[2], r[7] * s[2], r[8] * s[2], 0, p[0], p[1], p[2], 1]);
  }
  function mmul(a, b) {
    var o = new Float32Array(16);
    for (var c = 0; c < 4; c++) for (var r = 0; r < 4; r++) {
      var s = 0;
      for (var k = 0; k < 4; k++) s += a[k * 4 + r] * b[c * 4 + k];
      o[c * 4 + r] = s;
    }
    return o;
  }
  function perspective(fovy, aspect, n, f) {
    var t = 1 / Math.tan(fovy / 2), o = new Float32Array(16);
    o[0] = t / aspect; o[5] = t; o[10] = (f + n) / (n - f); o[11] = -1; o[14] = 2 * f * n / (n - f);
    return o;
  }
  function lookAt(e, c, up) {
    var z = sub(e, c), l = Math.hypot(z[0], z[1], z[2]); z = [z[0] / l, z[1] / l, z[2] / l];
    var x = [up[1] * z[2] - up[2] * z[1], up[2] * z[0] - up[0] * z[2], up[0] * z[1] - up[1] * z[0]];
    l = Math.hypot(x[0], x[1], x[2]); x = [x[0] / l, x[1] / l, x[2] / l];
    var y = [z[1] * x[2] - z[2] * x[1], z[2] * x[0] - z[0] * x[2], z[0] * x[1] - z[1] * x[0]];
    return new Float32Array([x[0], y[0], z[0], 0, x[1], y[1], z[1], 0, x[2], y[2], z[2], 0,
      -(x[0] * e[0] + x[1] * e[1] + x[2] * e[2]), -(y[0] * e[0] + y[1] * e[1] + y[2] * e[2]), -(z[0] * e[0] + z[1] * e[1] + z[2] * e[2]), 1]);
  }

  /* ---------- the robot's pose from its joint angles (as export_cell.fk) ---------- */
  function fk(robot, qv) {
    var poses = [];
    robot.forEach(function (b) {
      var pp = [0, 0, 0], pq = [1, 0, 0, 0];
      if (b.parent >= 0) { pp = poses[b.parent][0]; pq = poses[b.parent][1]; }
      var p = add(pp, qrot(pq, b.pos)), q = qmul(pq, b.quat);
      if (b.joint) {
        var ang = qv[b.joint.index], ax = b.joint.axis, s = Math.sin(ang / 2);
        var anchor = add(p, qrot(q, b.joint.pos));
        q = qmul(q, [Math.cos(ang / 2), s * ax[0], s * ax[1], s * ax[2]]);
        p = sub(anchor, qrot(q, b.joint.pos));
      }
      poses.push([p, q]);
    });
    return poses;
  }

  /* ---------- geometry ---------- */
  function boxMesh() {
    var P = [], N = [], f = [[0, 1], [0, -1], [1, 1], [1, -1], [2, 1], [2, -1]];
    f.forEach(function (a) {
      var ax = a[0], s = a[1], u = (ax + 1) % 3, v = (ax + 2) % 3, c = [[-1, -1], [1, -1], [1, 1], [-1, -1], [1, 1], [-1, 1]];
      if (s < 0) c = c.map(function (x) { return [x[1], x[0]]; });
      c.forEach(function (x) { var p = [0, 0, 0], n = [0, 0, 0]; p[ax] = s; p[u] = x[0]; p[v] = x[1]; n[ax] = s; P.push.apply(P, p); N.push.apply(N, n); });
    });
    return { p: new Float32Array(P), n: new Float32Array(N) };
  }
  function cylMesh(seg) {
    var P = [], N = [];
    for (var i = 0; i < seg; i++) {
      var a0 = 2 * Math.PI * i / seg, a1 = 2 * Math.PI * (i + 1) / seg, c0 = Math.cos(a0), s0 = Math.sin(a0), c1 = Math.cos(a1), s1 = Math.sin(a1);
      [[c0, s0, -1], [c1, s1, -1], [c1, s1, 1], [c0, s0, -1], [c1, s1, 1], [c0, s0, 1]].forEach(function (p) { P.push.apply(P, p); N.push(p[0], p[1], 0); });
      [[0, 0, 1], [c0, s0, 1], [c1, s1, 1]].forEach(function (p) { P.push.apply(P, p); N.push(0, 0, 1); });
      [[0, 0, -1], [c1, s1, -1], [c0, s0, -1]].forEach(function (p) { P.push.apply(P, p); N.push(0, 0, -1); });
    }
    return { p: new Float32Array(P), n: new Float32Array(N) };
  }
  function planeMesh() {
    return { p: new Float32Array([-1, -1, 0, 1, -1, 0, 1, 1, 0, -1, -1, 0, 1, 1, 0, -1, 1, 0]), n: new Float32Array([0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1]) };
  }
  function meshFrom(m) {
    var b = atob(m.pos), q = new Int16Array(m.count * 3), nb = atob(m.nrm), nn = new Int8Array(m.count * 3);
    for (var i = 0; i < q.length; i++) {
      var lo = b.charCodeAt(2 * i), hi = b.charCodeAt(2 * i + 1);
      var v = lo | (hi << 8); q[i] = v > 32767 ? v - 65536 : v;
      var w = nb.charCodeAt(i); nn[i] = w > 127 ? w - 256 : w;
    }
    var P = new Float32Array(q.length), N = new Float32Array(q.length);
    for (i = 0; i < q.length; i++) {
      var k = i % 3;
      P[i] = m.lo[k] + (q[i] + 32767) / 65534 * Math.max(m.hi[k] - m.lo[k], 1e-9);
      N[i] = nn[i] / 127;
    }
    return { p: P, n: N };
  }

  var VS = "attribute vec3 p; attribute vec3 n; uniform mat4 M; uniform mat4 VP; varying vec3 vn;" +
    "void main(){ vec4 w = M * vec4(p, 1.0); gl_Position = VP * w; vn = mat3(M) * n; }";
  var FS = "precision mediump float; varying vec3 vn; uniform vec4 col; uniform vec3 L0; uniform vec3 L1; uniform vec3 H; uniform vec3 D0; uniform vec3 D1; uniform float amb;" +
    "void main(){ vec3 nn = normalize(vn); if (!gl_FrontFacing) nn = -nn;" +
    " float d = amb + D0.x * max(dot(nn, -L0), 0.0) + D1.x * max(dot(nn, -L1), 0.0) + 0.4 * max(dot(nn, -H), 0.0);" +
    " gl_FragColor = vec4(col.rgb * min(d, 1.25), col.a); }";

  function setup() {
    var c = document.createElement("canvas");
    var gl = c.getContext("webgl", { antialias: true, preserveDrawingBuffer: true, alpha: false });
    if (!gl) return false;
    function sh(type, src) { var s = gl.createShader(type); gl.shaderSource(s, src); gl.compileShader(s); return s; }
    var pr = gl.createProgram();
    gl.attachShader(pr, sh(gl.VERTEX_SHADER, VS)); gl.attachShader(pr, sh(gl.FRAGMENT_SHADER, FS)); gl.linkProgram(pr);
    V.gl = gl; V.canvas = c; V.prog = pr;
    V.loc = { p: gl.getAttribLocation(pr, "p"), n: gl.getAttribLocation(pr, "n") };
    ["M", "VP", "col", "L0", "L1", "H", "D0", "D1", "amb"].forEach(function (k) { V.loc[k] = gl.getUniformLocation(pr, k); });
    function buf(m) {
      var b = { n: m.p.length / 3, p: gl.createBuffer(), nb: gl.createBuffer() };
      gl.bindBuffer(gl.ARRAY_BUFFER, b.p); gl.bufferData(gl.ARRAY_BUFFER, m.p, gl.STATIC_DRAW);
      gl.bindBuffer(gl.ARRAY_BUFFER, b.nb); gl.bufferData(gl.ARRAY_BUFFER, m.n, gl.STATIC_DRAW);
      return b;
    }
    V.bufs.box = buf(boxMesh()); V.bufs.cylinder = buf(cylMesh(24)); V.bufs.plane = buf(planeMesh());
    V.meshes = V.cell.meshes.map(function (m) { return buf(meshFrom(m)); });
    return true;
  }

  function scaleOf(g) {
    if (g.type === "box") return g.size;
    if (g.type === "cylinder" || g.type === "capsule") return [g.size[0], g.size[0], g.size[1] + (g.type === "capsule" ? g.size[0] : 0)];
    if (g.type === "plane") return [g.size[0], g.size[1], 1];
    return [1, 1, 1];
  }
  function draw(g, bodyP, bodyQ, list) {      // queue one geom with its world matrix
    var p = add(bodyP, qrot(bodyQ, g.pos)), q = qmul(bodyQ, g.quat);
    list.push({ m: mat(p, q, scaleOf(g)), b: g.mesh !== null && g.mesh !== undefined ? V.meshes[g.mesh] : V.bufs[g.type] || V.bufs.box, col: g.rgba });
  }

  function camera() {
    var v = V.view, az = v.azimuth * Math.PI / 180, el = v.elevation * Math.PI / 180;
    var f = [Math.cos(el) * Math.cos(az), Math.cos(el) * Math.sin(az), Math.sin(el)];
    var eye = [v.lookat[0] - v.distance * f[0], v.lookat[1] - v.distance * f[1], v.lookat[2] - v.distance * f[2]];
    return { eye: eye, f: f };
  }

  /* Draw the cell: pose = {q: 6 arm angles, g: 8 gripper angles}, tubes = {name: [x y z qw qx qy qz]}. */
  function render(pose, tubes, w, h) {
    var gl = V.gl, cell = V.cell, sc = cell.scene[V.sizeKey];
    if (V.canvas.width !== w || V.canvas.height !== h) { V.canvas.width = w; V.canvas.height = h; }
    gl.viewport(0, 0, w, h);
    gl.clearColor(0.86, 0.87, 0.89, 1); gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    gl.enable(gl.DEPTH_TEST); gl.useProgram(V.prog);
    var cam = camera(), VP = mmul(perspective(cell.view.fovy * Math.PI / 180, w / h, 0.02, 20), lookAt(cam.eye, V.view.lookat, [0, 0, 1]));
    gl.uniformMatrix4fv(V.loc.VP, false, VP);
    var L = cell.lights.dirs;
    gl.uniform3fv(V.loc.L0, L[0] ? L[0].dir : [0, 0, -1]); gl.uniform3fv(V.loc.L1, L[1] ? L[1].dir : [0, 0, -1]);
    gl.uniform3fv(V.loc.D0, [L[0] ? L[0].diffuse[0] : 0, 0, 0]); gl.uniform3fv(V.loc.D1, [L[1] ? L[1].diffuse[0] : 0, 0, 0]);
    gl.uniform3fv(V.loc.H, cam.f); gl.uniform1f(V.loc.amb, cell.lights.head.ambient[0]);
    var list = [];
    sc.statics.forEach(function (g) { draw(g, [0, 0, 0], [1, 0, 0, 0], list); });
    var qv = pose.q.concat(pose.g || [0, 0, 0, 0, 0, 0, 0, 0]);
    var poses = fk(cell.robot, qv);
    cell.robot.forEach(function (b, i) { b.geoms.forEach(function (g) { draw(g, poses[i][0], poses[i][1], list); }); });
    Object.keys(sc.tube_geoms).forEach(function (name) {
      var t = (tubes && tubes[name]) || sc.tubes_at_start[name];
      sc.tube_geoms[name].forEach(function (g) { draw(g, [t[0], t[1], t[2]], [t[3], t[4], t[5], t[6]], list); });
    });
    var opaque = list.filter(function (x) { return x.col[3] >= 0.99; }), clear = list.filter(function (x) { return x.col[3] < 0.99; });
    function one(x) {
      gl.uniformMatrix4fv(V.loc.M, false, x.m); gl.uniform4fv(V.loc.col, x.col);
      gl.bindBuffer(gl.ARRAY_BUFFER, x.b.p); gl.enableVertexAttribArray(V.loc.p); gl.vertexAttribPointer(V.loc.p, 3, gl.FLOAT, false, 0, 0);
      gl.bindBuffer(gl.ARRAY_BUFFER, x.b.nb); gl.enableVertexAttribArray(V.loc.n); gl.vertexAttribPointer(V.loc.n, 3, gl.FLOAT, false, 0, 0);
      gl.drawArrays(gl.TRIANGLES, 0, x.b.n);
    }
    gl.disable(gl.BLEND); gl.depthMask(true);
    opaque.forEach(one);
    gl.enable(gl.BLEND); gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA); gl.depthMask(false);
    clear.forEach(one);
    gl.depthMask(true);
  }

  /* Draw into every visible view canvas. */
  function paint(pose, tubes) {
    if (!V.gl) return;
    var cs = document.querySelectorAll("canvas.tt3d");
    if (!cs.length) return;
    var dpr = Math.min(2, root.devicePixelRatio || 1), big = null;
    cs.forEach(function (c) { if (!big || c.clientWidth > big.clientWidth) big = c; });
    var w = Math.max(64, Math.round(big.clientWidth * dpr)), h = Math.max(40, Math.round(big.clientHeight * dpr));
    render(pose, tubes, w, h);
    cs.forEach(function (c) {
      var cw = Math.max(64, Math.round(c.clientWidth * dpr)), ch = Math.max(40, Math.round(c.clientHeight * dpr));
      if (c.width !== cw || c.height !== ch) { c.width = cw; c.height = ch; }
      c.getContext("2d").drawImage(V.canvas, 0, 0, cw, ch);
    });
  }

  /* Drag to turn the view (azimuth and elevation), on any view canvas. */
  function drag() {
    var last = null;
    document.addEventListener("pointerdown", function (e) {
      if (e.target && e.target.classList && e.target.classList.contains("tt3d")) { last = [e.clientX, e.clientY]; e.preventDefault(); }
    });
    document.addEventListener("pointermove", function (e) {
      if (!last) return;
      V.view.azimuth -= (e.clientX - last[0]) * 0.4;
      V.view.elevation = Math.max(-89, Math.min(-5, V.view.elevation - (e.clientY - last[1]) * 0.3));
      last = [e.clientX, e.clientY];
    });
    document.addEventListener("pointerup", function () { last = null; });
    document.addEventListener("dblclick", function (e) {         // a double tap: back to the live view's viewpoint
      if (e.target && e.target.classList && e.target.classList.contains("tt3d")) root.TT_VIEW.resetView();
    });
  }

  function init(cell) {
    V.cell = cell;
    V.view = { azimuth: cell.view.azimuth, elevation: cell.view.elevation, distance: cell.view.distance, lookat: cell.view.lookat.slice() };
    V.ok = setup();
    drag();
    return V.ok;
  }

  root.TT_VIEW = { init: init, paint: paint, fk: fk, ok: function () { return !!V.ok; }, setSize: function (k) { V.sizeKey = String(k); },
    resetView: function () { if (V.cell) V.view = { azimuth: V.cell.view.azimuth, elevation: V.cell.view.elevation, distance: V.cell.view.distance, lookat: V.cell.view.lookat.slice() }; },
    state: function () { return V.view; }, key: function () { return V.sizeKey; },
    racks: function () {                       // the drawn scene's holders: name -> [x, y] (the demo checks)
      var sc = V.cell && V.cell.scene[V.sizeKey], o = {};
      if (!sc) return null;
      Object.keys(sc.racks).forEach(function (k) { o[k] = [sc.racks[k].pos[0], sc.racks[k].pos[1]]; });
      return o;
    } };
})(window);
