/* Unlabeled unit-disc motion planning with optimality guarantees (Solovey, Yu, Zamir,
 * Halperin, RSS 2015). Statement-for-statement port of the Python package in
 * src/unlabeled_discs/ (geometry, dtrig, freespace, visibility, hungarian, planner).
 * Classic script: defines window.UnlabeledDiscs in a browser, module.exports in Node.
 * Keep the operation order identical to the Python code: the parity fixtures are checked
 * to 1e-9 and are in practice bit-exact. */
(function (root, factory) {
  if (typeof module === 'object' && module.exports) module.exports = factory();
  else root.UnlabeledDiscs = factory();
})(typeof self !== 'undefined' ? self : this, function () {
  'use strict';

  // ------------------------------------------------------------------ dtrig
  var PI = 3.141592653589793;
  var HALF_PI = 1.5707963267948966;
  var HALF_PI_HI = 1.5707963267341256;
  var HALF_PI_LO = 6.077100506506192e-11;

  function sinSmall(x) {
    var x2 = x * x, s = x, term = x;
    for (var n = 1; n < 10; n++) { term = term * (-x2) / ((2 * n) * (2 * n + 1)); s = s + term; }
    return s;
  }
  function cosSmall(x) {
    var x2 = x * x, c = 1.0, term = 1.0;
    for (var n = 1; n < 10; n++) { term = term * (-x2) / ((2 * n - 1) * (2 * n)); c = c + term; }
    return c;
  }
  function reduce(x) {
    var k = Math.floor(x / HALF_PI + 0.5);
    var y = (x - k * HALF_PI_HI) - k * HALF_PI_LO;
    return [k & 3, y];
  }
  function dsin(x) {
    var r = reduce(x), k = r[0], y = r[1];
    if (k === 0) return sinSmall(y);
    if (k === 1) return cosSmall(y);
    if (k === 2) return -sinSmall(y);
    return -cosSmall(y);
  }
  function dcos(x) {
    var r = reduce(x), k = r[0], y = r[1];
    if (k === 0) return cosSmall(y);
    if (k === 1) return -sinSmall(y);
    if (k === 2) return -cosSmall(y);
    return sinSmall(y);
  }
  function atanSmall(x) {
    var x2 = x * x, s = x, term = x;
    for (var n = 1; n < 16; n++) { term = term * (-x2); s = s + term / (2 * n + 1); }
    return s;
  }
  function atanPos(x) {
    if (x > 1.0) return HALF_PI - atanPos(1.0 / x);
    x = x / (1.0 + Math.sqrt(1.0 + x * x));
    x = x / (1.0 + Math.sqrt(1.0 + x * x));
    return 4.0 * atanSmall(x);
  }
  function datan2(y, x) {
    if (x === 0.0) { if (y > 0.0) return HALF_PI; if (y < 0.0) return -HALF_PI; return 0.0; }
    var ay = y < 0.0 ? -y : y, ax = x < 0.0 ? -x : x;
    var a = atanPos(ay / ax);
    if (x < 0.0) a = PI - a;
    return y < 0.0 ? -a : a;
  }
  function dacos(x) {
    if (x >= 1.0) return 0.0;
    if (x <= -1.0) return PI;
    return datan2(Math.sqrt((1.0 - x) * (1.0 + x)), x);
  }

  // ------------------------------------------------------------------ geometry
  function segLen(ax, ay, bx, by) { var dx = bx - ax, dy = by - ay; return Math.sqrt(dx * dx + dy * dy); }
  function closestPointOnSegment(px, py, ax, ay, bx, by) {
    var dx = bx - ax, dy = by - ay, l2 = dx * dx + dy * dy;
    if (l2 === 0.0) return [ax, ay];
    var t = ((px - ax) * dx + (py - ay) * dy) / l2;
    if (t < 0.0) t = 0.0; else if (t > 1.0) t = 1.0;
    return [ax + t * dx, ay + t * dy];
  }
  function pointSegDist2(px, py, ax, ay, bx, by) {
    var c = closestPointOnSegment(px, py, ax, ay, bx, by);
    var ex = px - c[0], ey = py - c[1];
    return ex * ex + ey * ey;
  }
  function polylinePointDist2(path, px, py) {
    if (path.length === 1) { var ex = px - path[0][0], ey = py - path[0][1]; return ex * ex + ey * ey; }
    var best = Infinity;
    for (var i = 0; i < path.length - 1; i++) {
      var d = pointSegDist2(px, py, path[i][0], path[i][1], path[i + 1][0], path[i + 1][1]);
      if (d < best) best = d;
    }
    return best;
  }
  function polylineLength(path) {
    var total = 0.0;
    for (var i = 0; i < path.length - 1; i++) total = total + segLen(path[i][0], path[i][1], path[i + 1][0], path[i + 1][1]);
    return total;
  }
  function signedArea(poly) {
    var a = 0.0, n = poly.length;
    for (var i = 0; i < n; i++) { var p = poly[i], q = poly[(i + 1) % n]; a = a + (p[0] * q[1] - q[0] * p[1]); }
    return 0.5 * a;
  }
  function pointInPolygon(px, py, poly) {
    var inside = false, n = poly.length, j = n - 1;
    for (var i = 0; i < n; i++) {
      var xi = poly[i][0], yi = poly[i][1], xj = poly[j][0], yj = poly[j][1];
      if ((yi > py) !== (yj > py)) { var xint = xj + (py - yj) * (xi - xj) / (yi - yj); if (px < xint) inside = !inside; }
      j = i;
    }
    return inside;
  }
  function polygonPointDist(px, py, poly) {
    var best = Infinity, n = poly.length;
    for (var i = 0; i < n; i++) {
      var a = poly[i], b = poly[(i + 1) % n];
      var d = pointSegDist2(px, py, a[0], a[1], b[0], b[1]);
      if (d < best) best = d;
    }
    return Math.sqrt(best);
  }

  function ConvexPiece(verts) {
    this.verts = verts;
    var n = verts.length;
    this.nx = []; this.ny = []; this.d = [];
    for (var i = 0; i < n; i++) {
      var a = verts[i], b = verts[(i + 1) % n];
      var ex = b[0] - a[0], ey = b[1] - a[1];
      var length = Math.sqrt(ex * ex + ey * ey);
      if (length === 0.0) continue;
      var nx = ey / length, ny = -ex / length;
      this.nx.push(nx); this.ny.push(ny); this.d.push(nx * a[0] + ny * a[1]);
    }
    var xmin = Infinity, xmax = -Infinity, ymin = Infinity, ymax = -Infinity;
    for (i = 0; i < n; i++) {
      if (verts[i][0] < xmin) xmin = verts[i][0]; if (verts[i][0] > xmax) xmax = verts[i][0];
      if (verts[i][1] < ymin) ymin = verts[i][1]; if (verts[i][1] > ymax) ymax = verts[i][1];
    }
    this.xmin = xmin; this.xmax = xmax; this.ymin = ymin; this.ymax = ymax;
  }
  ConvexPiece.prototype.containsStrict = function (px, py, eps) {
    for (var i = 0; i < this.nx.length; i++) if (this.nx[i] * px + this.ny[i] * py >= this.d[i] - eps) return false;
    return true;
  };
  ConvexPiece.prototype.segmentEnters = function (ax, ay, bx, by, eps) {
    var t0 = 0.0, t1 = 1.0;
    for (var i = 0; i < this.nx.length; i++) {
      var fa = this.nx[i] * ax + this.ny[i] * ay - (this.d[i] - eps);
      var fb = this.nx[i] * bx + this.ny[i] * by - (this.d[i] - eps);
      if (fa >= 0.0 && fb >= 0.0) return false;
      if (fa < 0.0 && fb < 0.0) continue;
      var t = fa / (fa - fb);
      if (fa >= 0.0) { if (t > t0) t0 = t; } else { if (t < t1) t1 = t; }
      if (t0 >= t1) return false;
    }
    return t0 < t1;
  };

  function ArcPiece(cx, cy, R, uIn, uOut, verts, full) {
    this.cx = cx; this.cy = cy; this.R = R; this.verts = verts;
    this.nx = []; this.ny = []; this.d = [];
    if (!full) {
      var ns = [[uIn[1], -uIn[0]], [-uOut[1], uOut[0]]];
      for (var k = 0; k < 2; k++) { this.nx.push(ns[k][0]); this.ny.push(ns[k][1]); this.d.push(ns[k][0] * cx + ns[k][1] * cy); }
    }
    var xmin = Infinity, xmax = -Infinity, ymin = Infinity, ymax = -Infinity;
    for (var i = 0; i < verts.length; i++) {
      if (verts[i][0] < xmin) xmin = verts[i][0]; if (verts[i][0] > xmax) xmax = verts[i][0];
      if (verts[i][1] < ymin) ymin = verts[i][1]; if (verts[i][1] > ymax) ymax = verts[i][1];
    }
    this.xmin = xmin; this.xmax = xmax; this.ymin = ymin; this.ymax = ymax;
  }
  ArcPiece.prototype.containsStrict = function (px, py, eps) {
    for (var i = 0; i < this.nx.length; i++) if (this.nx[i] * px + this.ny[i] * py >= this.d[i] - eps) return false;
    var ex = px - this.cx, ey = py - this.cy, rr = this.R - eps;
    return ex * ex + ey * ey < rr * rr;
  };
  ArcPiece.prototype.segmentEnters = function (ax, ay, bx, by, eps) {
    var t0 = 0.0, t1 = 1.0;
    for (var i = 0; i < this.nx.length; i++) {
      var fa = this.nx[i] * ax + this.ny[i] * ay - (this.d[i] - eps);
      var fb = this.nx[i] * bx + this.ny[i] * by - (this.d[i] - eps);
      if (fa >= 0.0 && fb >= 0.0) return false;
      if (fa < 0.0 && fb < 0.0) continue;
      var t = fa / (fa - fb);
      if (fa >= 0.0) { if (t > t0) t0 = t; } else { if (t < t1) t1 = t; }
      if (t0 >= t1) return false;
    }
    var dx = bx - ax, dy = by - ay, fx = ax - this.cx, fy = ay - this.cy, rr = this.R - eps;
    var A = dx * dx + dy * dy, B = 2.0 * (fx * dx + fy * dy), C = fx * fx + fy * fy - rr * rr;
    if (A === 0.0) return C < 0.0 && t0 < t1;
    var disc = B * B - 4.0 * A * C;
    if (disc <= 0.0) return false;
    var sq = Math.sqrt(disc);
    var tlo = (-B - sq) / (2.0 * A), thi = (-B + sq) / (2.0 * A);
    if (tlo > t0) t0 = tlo;
    if (thi < t1) t1 = thi;
    return t0 < t1;
  };

  function segmentDiscExit(ax, ay, bx, by, cx, cy, R) {
    var dx = bx - ax, dy = by - ay, fx = ax - cx, fy = ay - cy;
    var A = dx * dx + dy * dy, B = 2.0 * (fx * dx + fy * dy), C = fx * fx + fy * fy - R * R;
    if (A === 0.0) { if (C < 0.0) return [1.0, true]; return null; }
    var disc = B * B - 4.0 * A * C;
    if (disc <= 0.0) return null;
    var s = Math.sqrt(disc);
    var tlo = (-B - s) / (2.0 * A), thi = (-B + s) / (2.0 * A);
    if (thi <= 0.0 || tlo >= 1.0) return null;
    if (thi >= 1.0) return [1.0, true];
    return [thi, false];
  }

  // ------------------------------------------------------------------ free space
  function Node(x, y, tin, tout, kind, ref) {
    this.x = x; this.y = y;
    this.free_dir = (tin === null);
    this.tin_x = tin ? tin[0] : 0.0; this.tin_y = tin ? tin[1] : 0.0;
    this.tout_x = tout ? tout[0] : 0.0; this.tout_y = tout ? tout[1] : 0.0;
    this.valid = true; this.kind = kind; this.ref = ref;
  }
  Node.prototype.tangentOk = function (dx, dy) {
    if (this.free_dir) return true;
    var c1 = dx * (-this.tin_y) - dy * (-this.tin_x);
    var c2 = dx * this.tout_y - dy * this.tout_x;
    var L = Math.sqrt(dx * dx + dy * dy);
    var tol = 1e-9 * L + 1e-14 * (Math.abs(this.x) + Math.abs(this.y) + L);
    if (c1 > -tol && c1 < tol) return true;
    if (c2 > -tol && c2 < tol) return true;
    return (c1 > 0.0) === (c2 > 0.0);
  };

  function orient(poly, ccw) {
    var a = signedArea(poly);
    if ((a > 0) !== ccw) return poly.slice().reverse();
    return poly.slice();
  }

  function FreeSpace(workspace, obstacles, r, arcStepDeg, epsRel) {
    this.r = r;
    this.arc_step = arcStepDeg * PI / 180.0;
    this.workspace = orient(workspace, true);
    this.obstacles = obstacles.map(function (o) { return orient(o, true); });
    this.loops = [this.workspace.slice().reverse()].concat(this.obstacles);
    var xs = this.workspace.map(function (p) { return p[0]; }), ys = this.workspace.map(function (p) { return p[1]; });
    this.xmin = Math.min.apply(null, xs); this.xmax = Math.max.apply(null, xs);
    this.ymin = Math.min.apply(null, ys); this.ymax = Math.max.apply(null, ys);
    this.scale = Math.max(this.xmax - this.xmin, this.ymax - this.ymin);
    this.eps = epsRel * this.scale;
    this.pieces = []; this.piece_alive = []; this.nodes = []; this.discs = [];
    this.grid = null;
    this.buildStatic();
    this.buildGrid();
    for (var i = 0; i < this.nodes.length; i++) {
      var nd = this.nodes[i];
      if (!this.pointFree(nd.x, nd.y)) nd.valid = false;
    }
  }
  FreeSpace.prototype.buildStatic = function () {
    var r = this.r;
    for (var li = 0; li < this.loops.length; li++) {
      var loop = this.loops[li], n = loop.length;
      for (var i = 0; i < n; i++) {
        var a = loop[i], b = loop[(i + 1) % n];
        var ex = b[0] - a[0], ey = b[1] - a[1];
        var length = Math.sqrt(ex * ex + ey * ey);
        if (length === 0.0) continue;
        var nx = ey / length * r, ny = -ex / length * r;
        this.addPiece(new ConvexPiece([[a[0], a[1]], [a[0] + nx, a[1] + ny], [b[0] + nx, b[1] + ny], [b[0], b[1]]]));
      }
      for (i = 0; i < n; i++) {
        var p = loop[(i - 1 + n) % n], v = loop[i], q = loop[(i + 1) % n];
        var e1x = v[0] - p[0], e1y = v[1] - p[1], e2x = q[0] - v[0], e2y = q[1] - v[1];
        var turn = e1x * e2y - e1y * e2x;
        if (turn <= 0.0) continue;
        var l1 = Math.sqrt(e1x * e1x + e1y * e1y), l2 = Math.sqrt(e2x * e2x + e2y * e2y);
        var aIn = datan2(-e1x / l1, e1y / l1);
        var dot = (e1x * e2x + e1y * e2y) / (l1 * l2);
        if (dot > 1.0) dot = 1.0;
        if (dot < -1.0) dot = -1.0;
        var theta = dacos(dot);
        this.addArc(v[0], v[1], r, aIn, theta, li, true, 'arc');
      }
    }
  };
  FreeSpace.prototype.addArc = function (cx, cy, R, aIn, theta, ref, sector, kind) {
    var k = Math.ceil(theta / this.arc_step - 1e-12);
    if (k < 1) k = 1;
    var delta = theta / k;
    var rr = R / dcos(delta / 2.0);
    var verts = [], newNodes = [];
    for (var i = 0; i < k; i++) {
      var phi = aIn + (i + 0.5) * delta;
      var x = cx + rr * dcos(phi), y = cy + rr * dsin(phi);
      verts.push([x, y]);
      var a0 = aIn + i * delta, a1 = aIn + (i + 1) * delta;
      newNodes.push(new Node(x, y, [-dsin(a0), dcos(a0)], [-dsin(a1), dcos(a1)], kind, ref));
    }
    var piece, uIn = [dcos(aIn), dsin(aIn)], uOut = [dcos(aIn + theta), dsin(aIn + theta)];
    if (sector) {
      var pin = [cx + R * uIn[0], cy + R * uIn[1]];
      var pout = [cx + R * uOut[0], cy + R * uOut[1]];
      piece = new ArcPiece(cx, cy, R, uIn, uOut, [[cx, cy], pin].concat(verts, [pout]), false);
    } else {
      piece = new ArcPiece(cx, cy, R, uIn, uOut, verts, true);
    }
    var pidx = this.addPiece(piece);
    var base = this.nodes.length;
    for (i = 0; i < newNodes.length; i++) this.nodes.push(newNodes[i]);
    var ids = [];
    for (i = 0; i < newNodes.length; i++) ids.push(base + i);
    return [ids, pidx];
  };
  FreeSpace.prototype.addPiece = function (piece) {
    this.pieces.push(piece);
    this.piece_alive.push(true);
    if (this.grid !== null) this.gridInsert(this.pieces.length - 1);
    return this.pieces.length - 1;
  };
  FreeSpace.prototype.buildGrid = function () {
    var npieces = Math.max(1, this.pieces.length);
    this.ncell = Math.max(4, Math.min(64, Math.floor(Math.sqrt(npieces * 2))));
    this.cell_w = (this.xmax - this.xmin) / this.ncell;
    this.cell_h = (this.ymax - this.ymin) / this.ncell;
    this.grid = [];
    for (var i = 0; i < this.ncell * this.ncell; i++) this.grid.push([]);
    this.stamp = [];
    for (i = 0; i < this.pieces.length; i++) this.stamp.push(0);
    this.stampId = 0;
    for (i = 0; i < this.pieces.length; i++) this.gridInsert(i);
  };
  FreeSpace.prototype.cellRange = function (x0, x1, y0, y1) {
    var i0 = Math.trunc((x0 - this.xmin) / this.cell_w), i1 = Math.trunc((x1 - this.xmin) / this.cell_w);
    var j0 = Math.trunc((y0 - this.ymin) / this.cell_h), j1 = Math.trunc((y1 - this.ymin) / this.cell_h);
    var m = this.ncell - 1;
    i0 = Math.min(Math.max(i0, 0), m); i1 = Math.min(Math.max(i1, 0), m);
    j0 = Math.min(Math.max(j0, 0), m); j1 = Math.min(Math.max(j1, 0), m);
    return [i0, i1, j0, j1];
  };
  FreeSpace.prototype.gridInsert = function (pidx) {
    var p = this.pieces[pidx];
    var cr = this.cellRange(p.xmin, p.xmax, p.ymin, p.ymax);
    for (var j = cr[2]; j <= cr[3]; j++) for (var i = cr[0]; i <= cr[1]; i++) this.grid[j * this.ncell + i].push(pidx);
    while (this.stamp.length < this.pieces.length) this.stamp.push(0);
  };
  FreeSpace.prototype.segmentCells = function (ax, ay, bx, by) {
    var c0 = this.cellRange(ax, ax, ay, ay), c1 = this.cellRange(bx, bx, by, by);
    var i0 = c0[0], j0 = c0[2], i1 = c1[0], j1 = c1[2];
    var cells = [j0 * this.ncell + i0];
    if (i0 === i1 && j0 === j1) return cells;
    var dx = bx - ax, dy = by - ay;
    var stepx = dx > 0 ? 1 : -1, stepy = dy > 0 ? 1 : -1;
    var tmaxx, tdx, tmaxy, tdy;
    if (dx !== 0.0) { var nextx = this.xmin + (i0 + (dx > 0 ? 1 : 0)) * this.cell_w; tmaxx = (nextx - ax) / dx; tdx = Math.abs(this.cell_w / dx); }
    else { tmaxx = Infinity; tdx = Infinity; }
    if (dy !== 0.0) { var nexty = this.ymin + (j0 + (dy > 0 ? 1 : 0)) * this.cell_h; tmaxy = (nexty - ay) / dy; tdy = Math.abs(this.cell_h / dy); }
    else { tmaxy = Infinity; tdy = Infinity; }
    var i = i0, j = j0, guard = 4 * this.ncell + 4;
    while (guard > 0) {
      guard -= 1;
      if (tmaxx < tmaxy) { i += stepx; tmaxx += tdx; } else { j += stepy; tmaxy += tdy; }
      if (i < 0 || j < 0 || i >= this.ncell || j >= this.ncell) break;
      cells.push(j * this.ncell + i);
      if (i === i1 && j === j1) break;
    }
    return cells;
  };
  FreeSpace.prototype.segmentFree = function (ax, ay, bx, by) {
    this.stampId += 1;
    var sid = this.stampId, eps = this.eps;
    var xlo = ax < bx ? ax : bx, xhi = ax < bx ? bx : ax, ylo = ay < by ? ay : by, yhi = ay < by ? by : ay;
    var cells = this.segmentCells(ax, ay, bx, by);
    for (var c = 0; c < cells.length; c++) {
      var cell = this.grid[cells[c]];
      for (var k = 0; k < cell.length; k++) {
        var pidx = cell[k];
        if (this.stamp[pidx] === sid) continue;
        this.stamp[pidx] = sid;
        if (!this.piece_alive[pidx]) continue;
        var p = this.pieces[pidx];
        if (p.xmax < xlo || p.xmin > xhi || p.ymax < ylo || p.ymin > yhi) continue;
        if (p.segmentEnters(ax, ay, bx, by, eps)) return false;
      }
    }
    return true;
  };
  FreeSpace.prototype.segmentEntersPiece = function (pidx, ax, ay, bx, by) {
    return this.pieces[pidx].segmentEnters(ax, ay, bx, by, this.eps);
  };
  FreeSpace.prototype.pointFree = function (px, py) {
    var cr = this.cellRange(px, px, py, py);
    var cell = this.grid[cr[2] * this.ncell + cr[0]];
    for (var k = 0; k < cell.length; k++) {
      var pidx = cell[k];
      if (this.piece_alive[pidx] && this.pieces[pidx].containsStrict(px, py, this.eps)) return false;
    }
    if (!pointInPolygon(px, py, this.workspace)) return false;
    for (var i = 0; i < this.obstacles.length; i++) if (pointInPolygon(px, py, this.obstacles[i])) return false;
    return true;
  };
  FreeSpace.prototype.trueClearance = function (px, py) {
    var best = polygonPointDist(px, py, this.workspace);
    if (!pointInPolygon(px, py, this.workspace)) best = 0.0;
    for (var i = 0; i < this.obstacles.length; i++) {
      if (pointInPolygon(px, py, this.obstacles[i])) return 0.0;
      var d = polygonPointDist(px, py, this.obstacles[i]);
      if (d < best) best = d;
    }
    return best;
  };
  FreeSpace.prototype.addDisc = function (cx, cy, R, ref) {
    var res = this.addArc(cx, cy, R, 0.0, 2.0 * PI, ref, false, 'disc');
    var nodeIds = res[0], pidx = res[1];
    this.discs.push([cx, cy, R, pidx]);
    var piece = this.pieces[pidx], eps = this.eps;
    for (var i = 0; i < this.nodes.length; i++) {
      var nd = this.nodes[i];
      if (nd.valid && piece.containsStrict(nd.x, nd.y, eps)) nd.valid = false;
    }
    for (i = 0; i < nodeIds.length; i++) {
      var nn = this.nodes[nodeIds[i]];
      if (!this.pointFree(nn.x, nn.y)) nn.valid = false;
    }
    return [nodeIds, pidx];
  };
  FreeSpace.prototype.addPointNode = function (x, y, kind, ref) {
    this.nodes.push(new Node(x, y, null, null, kind, ref));
    return this.nodes.length - 1;
  };

  // ------------------------------------------------------------------ binary heap of [d, node]
  function Heap() { this.a = []; }
  Heap.prototype.less = function (p, q) { return p[0] < q[0] || (p[0] === q[0] && p[1] < q[1]); };
  Heap.prototype.push = function (item) {
    var a = this.a; a.push(item);
    var i = a.length - 1;
    while (i > 0) { var parent = (i - 1) >> 1; if (this.less(a[i], a[parent])) { var t = a[i]; a[i] = a[parent]; a[parent] = t; i = parent; } else break; }
  };
  Heap.prototype.pop = function () {
    var a = this.a, top = a[0], last = a.pop();
    if (a.length > 0) {
      a[0] = last;
      var i = 0, n = a.length;
      while (true) {
        var l = 2 * i + 1, r = l + 1, m = i;
        if (l < n && this.less(a[l], a[m])) m = l;
        if (r < n && this.less(a[r], a[m])) m = r;
        if (m === i) break;
        var t = a[i]; a[i] = a[m]; a[m] = t; i = m;
      }
    }
    return top;
  };
  Heap.prototype.size = function () { return this.a.length; };

  // ------------------------------------------------------------------ visibility graph
  function VisibilityGraph(fs) {
    this.fs = fs;
    this.adj = [];
    this.pathCache = new Map();
    this.stats = { edge_tests: 0, edges: 0, dijkstra_runs: 0, cache_hits: 0 };
    var ids = [];
    for (var u = 0; u < fs.nodes.length; u++) { this.adj.push([]); ids.push(u); }
    this.connectAll(ids);
  }
  VisibilityGraph.prototype.tryEdge = function (u, v) {
    var nu = this.fs.nodes[u], nv = this.fs.nodes[v];
    var dx = nv.x - nu.x, dy = nv.y - nu.y;
    if (dx === 0.0 && dy === 0.0) return false;
    if (!nu.tangentOk(dx, dy)) return false;
    if (!nv.tangentOk(dx, dy)) return false;
    this.stats.edge_tests += 1;
    return this.fs.segmentFree(nu.x, nu.y, nv.x, nv.y);
  };
  VisibilityGraph.prototype.connectAll = function (newIds) {
    var nodes = this.fs.nodes, newSet = new Set(newIds);
    for (var a = 0; a < newIds.length; a++) {
      var u = newIds[a];
      if (!nodes[u].valid) continue;
      for (var v = 0; v < nodes.length; v++) {
        if (v === u || !nodes[v].valid) continue;
        if (newSet.has(v) && v < u) continue;
        if (this.tryEdge(u, v)) {
          var length = segLen(nodes[u].x, nodes[u].y, nodes[v].x, nodes[v].y);
          this.adj[u].push([v, length]);
          this.adj[v].push([u, length]);
          this.stats.edges += 1;
        }
      }
    }
    for (u = 0; u < nodes.length; u++) this.adj[u].sort(function (p, q) { return p[0] - q[0]; });
  };
  VisibilityGraph.prototype.addNodes = function (newIds) {
    while (this.adj.length < this.fs.nodes.length) this.adj.push([]);
    this.connectAll(newIds);
  };
  VisibilityGraph.prototype.addPoint = function (x, y, kind, ref) {
    var u = this.fs.addPointNode(x, y, kind, ref);
    this.addNodes([u]);
    return u;
  };
  VisibilityGraph.prototype.removeNode = function (u) {
    this.fs.nodes[u].valid = false;
    for (var k = 0; k < this.adj[u].length; k++) {
      var v = this.adj[u][k][0];
      this.adj[v] = this.adj[v].filter(function (e) { return e[0] !== u; });
    }
    this.adj[u] = [];
    var nc = new Map();
    this.pathCache.forEach(function (val, key) { if (val.src !== u && val.dst !== u) nc.set(key, val); });
    this.pathCache = nc;
  };
  VisibilityGraph.prototype.addDisc = function (cx, cy, R, ref) {
    var fs = this.fs;
    var res = fs.addDisc(cx, cy, R, ref), nodeIds = res[0], pidx = res[1];
    var nodes = fs.nodes;
    for (var u = 0; u < this.adj.length; u++) {
      if (this.adj[u].length === 0) continue;
      if (!nodes[u].valid) { this.adj[u] = []; continue; }
      var keep = [];
      for (var k = 0; k < this.adj[u].length; k++) {
        var v = this.adj[u][k][0];
        if (nodes[v].valid && !fs.segmentEntersPiece(pidx, nodes[u].x, nodes[u].y, nodes[v].x, nodes[v].y)) keep.push(this.adj[u][k]);
      }
      this.adj[u] = keep;
    }
    var nc = new Map();
    this.pathCache.forEach(function (val, key) {
      var ok = nodes[val.src].valid && nodes[val.dst].valid;
      if (ok) {
        var ids = val.ids;
        for (var i = 0; i < ids.length - 1; i++) {
          var a = nodes[ids[i]], b = nodes[ids[i + 1]];
          if (fs.segmentEntersPiece(pidx, a.x, a.y, b.x, b.y)) { ok = false; break; }
        }
      }
      if (ok) nc.set(key, val);
    });
    this.pathCache = nc;
    this.addNodes(nodeIds);
    return nodeIds;
  };
  VisibilityGraph.prototype.shortestPaths = function (src, targets) {
    var result = new Map(), missing = [];
    for (var i = 0; i < targets.length; i++) {
      var key = src + ',' + targets[i];
      if (this.pathCache.has(key)) { result.set(targets[i], this.pathCache.get(key)); this.stats.cache_hits += 1; }
      else missing.push(targets[i]);
    }
    if (missing.length === 0) return result;
    this.stats.dijkstra_runs += 1;
    var n = this.adj.length, dist = new Array(n), pred = new Array(n), done = new Array(n);
    for (i = 0; i < n; i++) { dist[i] = Infinity; pred[i] = -1; done[i] = false; }
    dist[src] = 0.0;
    var heap = new Heap(); heap.push([0.0, src]);
    var remaining = new Set(missing), nodes = this.fs.nodes;
    while (heap.size() > 0 && remaining.size > 0) {
      var top = heap.pop(), d = top[0], u = top[1];
      if (done[u] || d > dist[u]) continue;
      done[u] = true;
      remaining.delete(u);
      var adj = this.adj[u];
      for (var k = 0; k < adj.length; k++) {
        var v = adj[k][0];
        if (done[v] || !nodes[v].valid) continue;
        var nd = d + adj[k][1];
        if (nd < dist[v]) { dist[v] = nd; pred[v] = u; heap.push([nd, v]); }
      }
    }
    for (i = 0; i < missing.length; i++) {
      var t = missing[i], entry;
      if (dist[t] === Infinity) entry = { length: Infinity, ids: [], src: src, dst: t };
      else {
        var ids = [], cur = t;
        while (cur !== -1) { ids.push(cur); cur = pred[cur]; }
        ids.reverse();
        entry = { length: dist[t], ids: ids, src: src, dst: t };
      }
      result.set(t, entry);
      this.pathCache.set(src + ',' + t, entry);
    }
    return result;
  };
  VisibilityGraph.prototype.coords = function (ids) {
    var fs = this.fs;
    return ids.map(function (i) { return [fs.nodes[i].x, fs.nodes[i].y]; });
  };

  // ------------------------------------------------------------------ hungarian
  var INF_COST = 1e18;
  function hungarian(cost) {
    var n = cost.length;
    if (n === 0) return { assignment: [], total: 0.0 };
    var INF = Infinity;
    var u = new Array(n + 1), v = new Array(n + 1), p = new Array(n + 1), way = new Array(n + 1);
    for (var i = 0; i <= n; i++) { u[i] = 0.0; v[i] = 0.0; p[i] = 0; way[i] = 0; }
    for (i = 1; i <= n; i++) {
      p[0] = i;
      var j0 = 0;
      var minv = new Array(n + 1), used = new Array(n + 1);
      for (var j = 0; j <= n; j++) { minv[j] = INF; used[j] = false; }
      while (true) {
        used[j0] = true;
        var i0 = p[j0], delta = INF, j1 = 0, row = cost[i0 - 1];
        for (j = 1; j <= n; j++) {
          if (!used[j]) {
            var cur = row[j - 1] - u[i0] - v[j];
            if (cur < minv[j]) { minv[j] = cur; way[j] = j0; }
            if (minv[j] < delta) { delta = minv[j]; j1 = j; }
          }
        }
        for (j = 0; j <= n; j++) {
          if (used[j]) { u[p[j]] += delta; v[j] -= delta; } else { minv[j] -= delta; }
        }
        j0 = j1;
        if (p[j0] === 0) break;
      }
      while (true) { j1 = way[j0]; p[j0] = p[j1]; j0 = j1; if (j0 === 0) break; }
    }
    var assignment = new Array(n);
    for (j = 1; j <= n; j++) if (p[j] !== 0) assignment[p[j] - 1] = j - 1;
    var total = 0.0;
    for (i = 0; i < n; i++) total = total + cost[i][assignment[i]];
    return { assignment: assignment, total: total };
  }

  // ------------------------------------------------------------------ planner
  function makeMove(start, goal, path, kind, owner, hop, gamma) {
    return { start: start, goal: goal, kind: kind, owner: owner === undefined ? null : owner,
             hop: hop === undefined ? null : hop, path: path, gamma: gamma || null, length: polylineLength(path) };
  }

  function plan(instance, opts) {
    opts = opts || {};
    var arcStepDeg = opts.arc_step_deg === undefined ? 10.0 : opts.arc_step_deg;
    var mode = opts.mode || 'corrected';
    var epsRel = opts.eps_rel === undefined ? 1e-9 : opts.eps_rel;
    var onIteration = opts.on_iteration || null;
    var starts = instance.starts.map(function (p) { return [+p[0], +p[1]]; });
    var goals = instance.goals.map(function (p) { return [+p[0], +p[1]]; });
    var r = +instance.radius;
    var allPts = starts.concat(goals, instance.workspace);
    (instance.obstacles || []).forEach(function (o) { allPts = allPts.concat(o); });
    for (var q = 0; q < allPts.length; q++) if (!isFinite(allPts[q][0]) || !isFinite(allPts[q][1])) throw new Error('coordinates must be finite');
    if (!isFinite(r) || !(r > 0.0)) throw new Error('radius must be a positive finite number');
    var fs = new FreeSpace(instance.workspace, instance.obstacles || [], r, arcStepDeg, epsRel);
    var vg = new VisibilityGraph(fs);
    var R2 = 2.0 * r - fs.eps, R2sq = R2 * R2, m = starts.length;
    var snode = [], tnode = [], i, j;
    for (i = 0; i < m; i++) snode.push(vg.addPoint(starts[i][0], starts[i][1], 'start', i));
    for (j = 0; j < m; j++) tnode.push(vg.addPoint(goals[j][0], goals[j][1], 'goal', j));
    var activeS = [], activeT = [];
    for (i = 0; i < m; i++) { activeS.push(i); activeT.push(i); }
    var moves = [], assignments = [];
    var stats = { zero_hop: 0, one_hop: 0, fallbacks: 0, iterations: 0, static_nodes: fs.nodes.length - 2 * m };
    var lowerBound = null;

    function finish(feasible) {
      stats.edge_tests = vg.stats.edge_tests; stats.edges = vg.stats.edges;
      stats.dijkstra_runs = vg.stats.dijkstra_runs; stats.cache_hits = vg.stats.cache_hits;
      var cost = 0.0;
      for (var q = 0; q < moves.length; q++) cost = cost + moves[q].length;
      return { feasible: feasible, lower_bound: lowerBound, cost: cost, bound: lowerBound === null ? null : lowerBound + 4.0 * r * m,
               moves: moves, stats: stats, assignments: assignments, instance: instance };
    }

    for (var it = 0; it < m; it++) {
      stats.iterations = it + 1;
      var n = activeS.length, cost = [], paths = [];
      for (var a = 0; a < n; a++) {
        var res = vg.shortestPaths(snode[activeS[a]], activeT.map(function (jj) { return tnode[jj]; }));
        var row = [], prow = [];
        for (var b = 0; b < activeT.length; b++) {
          var e = res.get(tnode[activeT[b]]);
          if (e.length === Infinity) { row.push(INF_COST); prow.push(null); } else { row.push(e.length); prow.push(e.ids); }
        }
        cost.push(row); paths.push(prow);
      }
      var h = hungarian(cost), assign = h.assignment, total = h.total;
      if (total >= INF_COST / 2.0) return finish(false);
      var gamma = {};
      for (a = 0; a < n; a++) gamma[activeS[a]] = { goal: activeT[assign[a]], path: vg.coords(paths[a][assign[a]]) };
      var rows = [];
      for (a = 0; a < n; a++) rows.push([activeS[a], gamma[activeS[a]].goal, cost[a][assign[a]]]);
      assignments.push(rows);
      if (lowerBound === null) lowerBound = total;

      // 2. standalone goal
      var interference = [];
      for (a = 0; a < n; a++) {
        i = activeS[a];
        var tj = goals[gamma[i].goal], count = 0;
        for (b = 0; b < n; b++) {
          var i2 = activeS[b];
          if (i2 !== i && polylinePointDist2(gamma[i2].path, tj[0], tj[1]) < R2sq) count += 1;
        }
        interference.push([count, i]);
      }
      var k = null;
      for (a = 0; a < interference.length; a++) if (interference[a][0] === 0) { k = interference[a][1]; break; }
      if (k === null) {
        stats.fallbacks += 1;
        var best = interference[0];
        for (a = 1; a < interference.length; a++) {
          var c = interference[a];
          if (c[0] < best[0] || (c[0] === best[0] && c[1] < best[1])) best = c;
        }
        k = best[1];
      }
      var goalK = gamma[k].goal, gammaK = gamma[k].path;

      // 3. zero-hop or one-hop
      var farthest = function (candidates) {
        var far = null;
        for (var q = 0; q < candidates.length; q++) {
          var ii = candidates[q], px = starts[ii][0], py = starts[ii][1];
          for (var sidx = 0; sidx < gammaK.length - 1; sidx++) {
            var ax = gammaK[sidx][0], ay = gammaK[sidx][1], bx = gammaK[sidx + 1][0], by = gammaK[sidx + 1][1];
            var hit = segmentDiscExit(ax, ay, bx, by, px, py, R2);
            if (hit === null) continue;
            var t = hit[0];
            if (far === null || sidx > far.sidx || (sidx === far.sidx && t > far.t)) {
              far = { sidx: sidx, t: t, i: ii, x: [ax + t * (bx - ax), ay + t * (by - ay)] };
            }
          }
        }
        return far;
      };
      var others = activeS.filter(function (ii) { return ii !== k; });
      var far = farthest(others);
      if (far !== null && mode === 'paper') far = farthest(activeS);
      var mv, moved;
      if (far === null) {
        mv = makeMove(k, goalK, gammaK.slice(), '0-hop', null, null, gammaK.slice());
        moved = k; stats.zero_hop += 1;
      } else {
        var path = [[starts[far.i][0], starts[far.i][1]], far.x].concat(gammaK.slice(far.sidx + 1));
        mv = makeMove(far.i, goalK, path, '1-hop', k, far.x, gammaK.slice());
        moved = far.i; stats.one_hop += 1;
      }
      moves.push(mv);
      if (onIteration) onIteration(it, { gamma: gamma, k: k, move: mv, active_s: activeS.slice(), active_t: activeT.slice() });

      // 4. retire
      activeS.splice(activeS.indexOf(moved), 1);
      activeT.splice(activeT.indexOf(goalK), 1);
      vg.removeNode(snode[moved]);
      vg.removeNode(tnode[goalK]);
      vg.addDisc(goals[goalK][0], goals[goalK][1], 2.0 * r, goalK);
    }
    return finish(true);
  }

  // ------------------------------------------------------------------ parallel schedule (port of schedule.py)
  function cumulative(path) {
    var cum = [0.0];
    for (var i = 0; i < path.length - 1; i++) {
      var dx = path[i + 1][0] - path[i][0], dy = path[i + 1][1] - path[i][1];
      cum.push(cum[cum.length - 1] + Math.sqrt(dx * dx + dy * dy));
    }
    return cum;
  }
  function pointAlong(path, cum, d) {
    if (d <= 0.0) return path[0];
    if (d >= cum[cum.length - 1]) return path[path.length - 1];
    var i = 0;
    while (i < cum.length - 2 && cum[i + 1] < d) i += 1;
    var seg = cum[i + 1] - cum[i];
    var u = seg > 0.0 ? (d - cum[i]) / seg : 0.0;
    return [path[i][0] + u * (path[i + 1][0] - path[i][0]), path[i][1] + u * (path[i + 1][1] - path[i][1])];
  }
  function movePosition(move, startTime, t, cum) {
    if (!cum) cum = cumulative(move.path);
    return pointAlong(move.path, cum, t - startTime);
  }
  function parallelSchedule(instance, solution, dt) {
    if (!solution.feasible) return [];
    var r = +instance.radius;
    if (dt === undefined || dt === null) dt = r / 4.0;
    var needMoving = 2.0 * r + 2.0 * dt, needMoving2 = needMoving * needMoving;
    var needParked = 2.0 * r + dt, needParked2 = needParked * needParked;
    var moves = solution.moves, cums = moves.map(function (mv) { return cumulative(mv.path); });
    var starts = [], prev = 0.0;
    for (var k = 0; k < moves.length; k++) {
      var mv = moves[k], L = cums[k][cums[k].length - 1], n = Math.ceil(L / dt);
      var gx = mv.path[mv.path.length - 1][0], gy = mv.path[mv.path.length - 1][1];
      var t0 = prev;
      while (true) {
        var ok = true;
        for (var s = 0; s <= n; s++) {
          var d = s * dt;
          if (d > L) d = L;
          var t = t0 + d;
          var p = pointAlong(mv.path, cums[k], d), px = p[0], py = p[1];
          for (var i = 0; i < k; i++) {
            if (t <= starts[i] || t >= starts[i] + cums[i][cums[i].length - 1]) continue;
            var q = pointAlong(moves[i].path, cums[i], t - starts[i]);
            var ex = px - q[0], ey = py - q[1];
            if (ex * ex + ey * ey < needMoving2) { ok = false; break; }
          }
          if (!ok) break;
        }
        if (ok) {
          var tPark = t0 + L;
          for (i = 0; i < k; i++) {
            var fin = starts[i] + cums[i][cums[i].length - 1];
            if (fin <= tPark) continue;
            var m = Math.ceil((fin - tPark) / dt);
            for (s = 0; s <= m; s++) {
              t = tPark + s * dt;
              if (t > fin) t = fin;
              q = pointAlong(moves[i].path, cums[i], t - starts[i]);
              ex = gx - q[0]; ey = gy - q[1];
              if (ex * ex + ey * ey < needParked2) { ok = false; break; }
            }
            if (!ok) break;
          }
        }
        if (ok) break;
        t0 = t0 + dt;
      }
      starts.push(t0);
      prev = t0;
    }
    return starts;
  }
  function checkParallelSchedule(instance, solution, starts, samplesPerR, tol) {
    samplesPerR = samplesPerR || 20; tol = tol === undefined ? 1e-9 : tol;
    var r = +instance.radius, moves = solution.moves, cums = moves.map(function (mv) { return cumulative(mv.path); });
    var problems = [];
    if (starts.length !== moves.length) return ['schedule length mismatch'];
    for (var k = 1; k < starts.length; k++) if (starts[k] < starts[k - 1]) problems.push('start times not monotone at move ' + k);
    var horizon = 0.0;
    for (k = 0; k < moves.length; k++) horizon = Math.max(horizon, starts[k] + cums[k][cums[k].length - 1]);
    var step = r / samplesPerR, nsteps = Math.ceil(horizon / step) + 1;
    for (var s = 0; s < nsteps; s++) {
      var t = Math.min(horizon, s * step);
      var pos = moves.map(function (mv, kk) { return pointAlong(mv.path, cums[kk], t - starts[kk]); });
      for (var a = 0; a < pos.length; a++) for (var b = a + 1; b < pos.length; b++) {
        var ex = pos[a][0] - pos[b][0], ey = pos[a][1] - pos[b][1];
        if (ex * ex + ey * ey < (2.0 * r - tol) * (2.0 * r - tol)) { problems.push('robots of moves ' + a + ' and ' + b + ' collide at t=' + t.toFixed(4)); if (problems.length > 20) return problems; }
      }
    }
    return problems;
  }

  // ------------------------------------------------------------------ checks (ports of validate.py)
  var SQRT5 = Math.sqrt(5.0);
  function isSimplePolygon(poly) {
    var n = poly.length;
    if (n < 3) return false;
    for (var i = 0; i < n; i++) {
      var a = poly[i], b = poly[(i + 1) % n];
      for (var j = i + 1; j < n; j++) {
        if (j === i + 1 || (i === 0 && j === n - 1)) continue;
        var c = poly[j], d = poly[(j + 1) % n];
        if (segmentsIntersect(a[0], a[1], b[0], b[1], c[0], c[1], d[0], d[1])) return false;
      }
    }
    return true;
  }
  function checkInstance(inst) {
    var r = +inst.radius, pts = [], out = [];
    if (!isSimplePolygon(inst.workspace)) out.push('workspace polygon is not simple');
    for (var oi = 0; oi < inst.obstacles.length; oi++) if (!isSimplePolygon(inst.obstacles[oi])) out.push('obstacle ' + oi + ' is not a simple polygon');
    inst.starts.forEach(function (p, i) { pts.push(['s', i, p]); });
    inst.goals.forEach(function (p, i) { pts.push(['t', i, p]); });
    for (var a = 0; a < pts.length; a++) for (var b = a + 1; b < pts.length; b++) {
      var d = segLen(pts[a][2][0], pts[a][2][1], pts[b][2][0], pts[b][2][1]);
      if (d < 4.0 * r - 1e-12) out.push(pts[a][0] + pts[a][1] + '-' + pts[b][0] + pts[b][1] + ' separation ' + d.toFixed(4) + ' < 4r');
    }
    for (a = 0; a < pts.length; a++) {
      var p = pts[a][2];
      if (!pointInPolygon(p[0], p[1], inst.workspace)) { out.push(pts[a][0] + pts[a][1] + ' outside workspace'); continue; }
      var c = polygonPointDist(p[0], p[1], inst.workspace);
      for (var o = 0; o < inst.obstacles.length; o++) {
        if (pointInPolygon(p[0], p[1], inst.obstacles[o])) c = 0.0;
        c = Math.min(c, polygonPointDist(p[0], p[1], inst.obstacles[o]));
      }
      if (c < SQRT5 * r - 1e-12) out.push(pts[a][0] + pts[a][1] + ' obstacle clearance ' + c.toFixed(4) + ' < sqrt(5) r');
    }
    return out;
  }

  function orientSign(ax, ay, bx, by, cx, cy) { return (bx - ax) * (cy - ay) - (by - ay) * (cx - ax); }
  function segmentsIntersect(ax, ay, bx, by, cx, cy, dx, dy) {
    // proper crossing only; orientations within 1e-12 x (product of lengths) count as collinear
    var tol = 1e-12 * Math.sqrt(((bx - ax) * (bx - ax) + (by - ay) * (by - ay)) * ((dx - cx) * (dx - cx) + (dy - cy) * (dy - cy)));
    var o1 = orientSign(ax, ay, bx, by, cx, cy), o2 = orientSign(ax, ay, bx, by, dx, dy);
    var o3 = orientSign(cx, cy, dx, dy, ax, ay), o4 = orientSign(cx, cy, dx, dy, bx, by);
    if (Math.abs(o1) <= tol || Math.abs(o2) <= tol || Math.abs(o3) <= tol || Math.abs(o4) <= tol) return false;
    return ((o1 > 0) !== (o2 > 0)) && ((o3 > 0) !== (o4 > 0));
  }
  function segSegDist2(ax, ay, bx, by, cx, cy, dx, dy) {
    if (segmentsIntersect(ax, ay, bx, by, cx, cy, dx, dy)) return 0.0;
    return Math.min(pointSegDist2(ax, ay, cx, cy, dx, dy), pointSegDist2(bx, by, cx, cy, dx, dy),
                    pointSegDist2(cx, cy, ax, ay, bx, by), pointSegDist2(dx, dy, ax, ay, bx, by));
  }
  function segPolygonMinDist(ax, ay, bx, by, poly) {
    var best = Infinity, n = poly.length;
    for (var i = 0; i < n; i++) {
      var c = poly[i], d = poly[(i + 1) % n];
      var v = segSegDist2(ax, ay, bx, by, c[0], c[1], d[0], d[1]);
      if (v < best) best = v;
    }
    return Math.sqrt(best);
  }
  function checkSolution(inst, sol, tol) {
    tol = tol === undefined ? 1e-7 : tol;
    var r = +inst.radius, problems = [];
    if (!sol.feasible) return ['solution reports infeasible'];
    var atStart = new Set(), atGoal = new Set();
    for (var i = 0; i < inst.starts.length; i++) atStart.add(i);
    for (var n = 0; n < sol.moves.length; n++) {
      var mv = sol.moves[n], path = mv.path;
      if (!atStart.has(mv.start)) problems.push('move ' + n + ': start ' + mv.start + ' already moved');
      if (atGoal.has(mv.goal)) problems.push('move ' + n + ': goal ' + mv.goal + ' already filled');
      var s0 = inst.starts[mv.start], g0 = inst.goals[mv.goal];
      if (path[0][0] !== s0[0] || path[0][1] !== s0[1]) problems.push('move ' + n + ': path does not begin at its start');
      if (path[path.length - 1][0] !== g0[0] || path[path.length - 1][1] !== g0[1]) problems.push('move ' + n + ': path does not end at its goal');
      var others = [];
      atStart.forEach(function (s) { if (s !== mv.start) others.push(inst.starts[s]); });
      atGoal.forEach(function (g) { others.push(inst.goals[g]); });
      for (var sidx = 0; sidx < path.length - 1; sidx++) {
        var ax = path[sidx][0], ay = path[sidx][1], bx = path[sidx + 1][0], by = path[sidx + 1][1];
        var c = segPolygonMinDist(ax, ay, bx, by, inst.workspace);
        var mx = 0.5 * (ax + bx), my = 0.5 * (ay + by);
        for (var o = 0; o < inst.obstacles.length; o++) {
          c = Math.min(c, segPolygonMinDist(ax, ay, bx, by, inst.obstacles[o]));
          if (pointInPolygon(mx, my, inst.obstacles[o])) c = 0.0;
        }
        if (!pointInPolygon(mx, my, inst.workspace)) c = 0.0;
        if (c < r - tol) problems.push('move ' + n + ' segment ' + sidx + ': obstacle clearance ' + c.toFixed(6) + ' < r');
        for (var q = 0; q < others.length; q++) {
          var d = Math.sqrt(pointSegDist2(others[q][0], others[q][1], ax, ay, bx, by));
          if (d < 2.0 * r - tol) problems.push('move ' + n + ' segment ' + sidx + ': robot clearance ' + d.toFixed(6) + ' < 2r');
        }
      }
      atStart.delete(mv.start);
      atGoal.add(mv.goal);
    }
    if (atStart.size > 0 || atGoal.size !== inst.starts.length) problems.push('not all robots reached goals');
    if (sol.lower_bound !== null && sol.cost > sol.bound + tol) problems.push('cost exceeds bound');
    return problems;
  }

  return {
    plan: plan, checkInstance: checkInstance, checkSolution: checkSolution,
    parallelSchedule: parallelSchedule, movePosition: movePosition, checkParallelSchedule: checkParallelSchedule,
    FreeSpace: FreeSpace, VisibilityGraph: VisibilityGraph, hungarian: hungarian,
    geometry: { segLen: segLen, pointSegDist2: pointSegDist2, polylineLength: polylineLength, pointInPolygon: pointInPolygon,
                polygonPointDist: polygonPointDist, segmentDiscExit: segmentDiscExit, segmentsIntersect: segmentsIntersect },
    dtrig: { dsin: dsin, dcos: dcos, datan2: datan2, dacos: dacos, PI: PI },
    version: '1.0.0'
  };
});
