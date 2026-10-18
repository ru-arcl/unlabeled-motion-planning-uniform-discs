/* Demo UI for docs/index.html. Classic script; depends on engine.js (UnlabeledDiscs) and
 * scenarios.js (SCENARIOS). Exposes window.demo for scripted screenshots. */
(function () {
  'use strict';
  var UD = window.UnlabeledDiscs;
  var $ = function (id) { return document.getElementById(id); };
  var canvas = $('canvas'), ctx = canvas.getContext('2d');

  // ------------------------------------------------------------------ state
  var state = {
    name: 'cross', inst: null, sol: null, problems: [], violations: [], planMs: 0,
    gamma0: null, k0: null,            // first-iteration assignment and its standalone goal
    cum: [], total: 0,                 // cumulative path length per move
    t: 0, playing: true, speedExp: 0, lastFrame: null,
    view: 'animate', arcStep: 10, drag: null, fsPieces: null, randomNote: '', listIndex: -1, reported: false,
    playback: 'parallel', schedule: [], makespan: 0
  };

  // ------------------------------------------------------------------ random instances
  function mulberry32(seed) {
    var a = seed >>> 0;
    return function () {
      a = (a + 0x6D2B79F5) >>> 0;
      var t = a;
      t = Math.imul(t ^ (t >>> 15), t | 1);
      t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
      return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };
  }
  function polyDist(px, py, poly) {
    if (UD.geometry.pointInPolygon(px, py, poly)) return 0;
    return UD.geometry.polygonPointDist(px, py, poly);
  }
  function polysOverlap(a, b) {
    for (var i = 0; i < a.length; i++) if (UD.geometry.pointInPolygon(a[i][0], a[i][1], b)) return true;
    for (i = 0; i < b.length; i++) if (UD.geometry.pointInPolygon(b[i][0], b[i][1], a)) return true;
    for (i = 0; i < a.length; i++) for (var j = 0; j < b.length; j++) {
      var p = a[i], q = a[(i + 1) % a.length], c = b[j], d = b[(j + 1) % b.length];
      if (UD.geometry.segmentsIntersect(p[0], p[1], q[0], q[1], c[0], c[1], d[0], d[1])) return true;
    }
    return false;
  }
  function randomInstance(seed, m, nObs, r) {
    var rng = mulberry32(seed), box = [[-1, -1], [1, -1], [1, 1], [-1, 1]];
    var obstacles = [], need = Math.sqrt(5) * r + 1e-6;
    for (var o = 0; o < nObs; o++) {
      for (var tries = 0; tries < 200; tries++) {
        var cx = -0.8 + 1.6 * rng(), cy = -0.8 + 1.6 * rng(), k = 3 + Math.floor(rng() * 4), size = 0.05 + 0.2 * rng();
        var angs = [];
        for (var i = 0; i < k; i++) angs.push(2 * Math.PI * (i + 0.25 + 0.5 * rng()) / k);   // star-shaped, hence simple
        var poly = angs.map(function (a) { var s = size * (0.5 + 0.5 * rng()); return [cx + s * Math.cos(a), cy + s * Math.sin(a)]; });
        var area = 0;
        for (i = 0; i < k; i++) area += poly[i][0] * poly[(i + 1) % k][1] - poly[(i + 1) % k][0] * poly[i][1];
        if (Math.abs(area) < 0.004) continue;
        if (poly.some(function (p) { return Math.abs(p[0]) > 0.98 || Math.abs(p[1]) > 0.98; })) continue;
        if (obstacles.some(function (q) { return polysOverlap(poly, q); })) continue;
        obstacles.push(poly); break;
      }
    }
    var pts = [];
    for (tries = 0; tries < 100000 && pts.length < 2 * m; tries++) {
      var x = -1 + need + (2 - 2 * need) * rng(), y = -1 + need + (2 - 2 * need) * rng();
      if (pts.some(function (q) { return UD.geometry.segLen(x, y, q[0], q[1]) < 4 * r + 1e-6; })) continue;
      if (obstacles.some(function (ob) { return polyDist(x, y, ob) < need; })) continue;
      pts.push([x, y]);
    }
    m = Math.floor(pts.length / 2);
    return { name: 'random-' + seed, radius: r, workspace: box, obstacles: obstacles, starts: pts.slice(0, m), goals: pts.slice(m, 2 * m) };
  }

  // ------------------------------------------------------------------ planning
  function cloneInstance(src) {
    return { name: src.name, radius: src.radius, workspace: src.workspace.map(function (p) { return p.slice(); }),
             obstacles: src.obstacles.map(function (o) { return o.map(function (p) { return p.slice(); }); }),
             starts: src.starts.map(function (p) { return p.slice(); }), goals: src.goals.map(function (p) { return p.slice(); }) };
  }
  function num(id) {
    // typed values are not constrained by min/max, so clamp (and repair the field)
    var el = $(id), v = parseFloat(el.value), lo = parseFloat(el.min), hi = parseFloat(el.max);
    if (!isFinite(v)) v = parseFloat(el.defaultValue);
    v = Math.min(hi, Math.max(lo, v));
    el.value = v;
    return v;
  }
  function loadScenario(name) {
    state.name = name;
    state.randomNote = '';
    if (name === 'random') {
      var want = num('rand-m');
      state.inst = randomInstance(num('rand-seed'), want, num('rand-obs'), num('rand-r'));
      if (state.inst.starts.length < want) state.randomNote = 'Only ' + state.inst.starts.length + ' of ' + want + ' robots fit with this radius (starts and goals need 4r spacing and sqrt(5) r wall clearance).';
    } else {
      state.inst = cloneInstance(window.SCENARIOS[name]);
    }
    $('random-controls').classList.toggle('hidden', name !== 'random');
    replan();
  }
  function replan() {
    var inst = state.inst;
    state.violations = UD.checkInstance(inst);
    state.gamma0 = null; state.k0 = null; state.fsPieces = null;
    var t0 = performance.now();
    state.sol = UD.plan(inst, { arc_step_deg: state.arcStep, on_iteration: function (it, info) {
      if (it === 0) { state.gamma0 = info.gamma; state.k0 = info.k; }
    } });
    state.planMs = performance.now() - t0;
    state.problems = UD.checkSolution(inst, state.sol);
    state.cum = []; state.seqTotal = 0;
    for (var i = 0; i < state.sol.moves.length; i++) { state.seqTotal += state.sol.moves[i].length; state.cum.push(state.seqTotal); }
    state.schedule = state.sol.feasible ? UD.parallelSchedule(inst, state.sol) : [];
    state.makespan = 0;
    for (i = 0; i < state.schedule.length; i++) state.makespan = Math.max(state.makespan, state.schedule[i] + state.sol.moves[i].length);
    state.total = state.playback === 'parallel' ? state.makespan : state.seqTotal;
    state.t = 0; state.lastFrame = null;
    updateInfo();
    setPlaying(state.sol.feasible && inst.starts.length > 0);
  }
  function replanLater() {
    // let the browser paint the "planning" status before the synchronous planner runs
    $('status').textContent = 'planning…';
    requestAnimationFrame(function () { setTimeout(replan, 0); });
  }
  function setPlaying(on) {
    var ok = state.sol && state.sol.feasible && state.inst.starts.length > 0;
    state.playing = !!on && ok;
    $('play').disabled = !ok;
    $('step').disabled = !ok;
    $('reset').disabled = !ok;
    $('play').textContent = !ok ? 'Play' : (state.playing ? 'Pause' : (state.t >= state.total ? 'Replay' : 'Play'));
  }
  function fmt(x) { return x === null || x === undefined ? '–' : x.toFixed(3); }
  function updateInfo() {
    var s = state.sol, inst = state.inst, m = inst.starts.length;
    var ok = s.feasible && m > 0;
    $('st-m').textContent = m;
    $('st-lb').textContent = ok ? fmt(s.lower_bound) : '–';
    $('st-cost').textContent = ok ? fmt(s.cost) : (s.feasible ? '–' : 'no solution');
    $('st-bound').textContent = ok ? fmt(s.bound) : '–';
    $('st-hops').textContent = ok ? s.stats.zero_hop + ' / ' + s.stats.one_hop : '–';
    $('st-makespan').textContent = ok ? fmt(state.makespan) + ' (one at a time: ' + fmt(state.seqTotal) + ')' : '–';
    $('st-time').textContent = state.planMs.toFixed(0) + ' ms';
    $('st-valid').textContent = ok ? (state.problems.length ? state.problems.length + ' problem' + (state.problems.length > 1 ? 's' : '') : 'collision-free ✓') : '–';
    if (!s.feasible) $('status').textContent = 'No solution: some start/goal pair is unreachable (see the warnings below)';
    else if (m === 0) $('status').textContent = 'No robots';
    else $('status').textContent = (inst.name || state.name) + ': ' + s.moves.length + ' moves';
    var notes = [];
    if (state.randomNote) notes.push(state.randomNote);
    if (state.violations.length) notes.push(state.violations.length + ' separation assumption(s) violated (e.g. ' + state.violations[0] + '); the guarantees do not apply.');
    if (ok && state.problems.length) notes.push('Validator: ' + state.problems.slice(0, 3).join('; ') + (state.problems.length > 3 ? '; …' : ''));
    var warn = $('warn');
    warn.textContent = notes.join('\n');
    warn.classList.toggle('hidden', notes.length === 0);
    var ol = $('moves'); ol.innerHTML = '';
    if (!ok) return;
    s.moves.forEach(function (mv, i) {
      var li = document.createElement('li');
      li.textContent = mv.kind + ': start ' + mv.start + ' → goal ' + mv.goal + (mv.kind === '1-hop' ? ' (via γ of start ' + mv.owner + ')' : '') + ', length ' + mv.length.toFixed(3);
      li.id = 'mv-' + i;
      ol.appendChild(li);
    });
  }

  // ------------------------------------------------------------------ animation model
  function currentMove(t) {
    var moves = state.sol.moves;
    for (var i = 0; i < moves.length; i++) if (t < state.cum[i]) return { index: i, d: t - (i ? state.cum[i - 1] : 0) };
    return { index: moves.length, d: 0 };
  }
  function pointAlong(path, d) {
    for (var i = 0; i < path.length - 1; i++) {
      var L = UD.geometry.segLen(path[i][0], path[i][1], path[i + 1][0], path[i + 1][1]);
      if (d <= L || i === path.length - 2) {
        var u = L > 0 ? Math.min(1, d / L) : 1;
        return [path[i][0] + u * (path[i + 1][0] - path[i][0]), path[i][1] + u * (path[i + 1][1] - path[i][1])];
      }
      d -= L;
    }
    return path[path.length - 1];
  }
  function robotPositions(t) {
    var inst = state.inst, moves = state.sol.moves;
    var pos = inst.starts.map(function (p) { return { p: p, kind: 'start' }; });
    if (state.playback === 'parallel') {
      var active = [];
      for (var k = 0; k < moves.length; k++) {
        var d = t - state.schedule[k];
        if (d <= 0) continue;
        if (d >= moves[k].length) pos[moves[k].start] = { p: inst.goals[moves[k].goal], kind: 'parked' };
        else { pos[moves[k].start] = { p: pointAlong(moves[k].path, d), kind: 'moving' }; active.push(k); }
      }
      return { pos: pos, active: active, cur: { index: active.length ? active[0] : (t >= state.total ? moves.length : 0) } };
    }
    var cur = currentMove(t);
    for (var i = 0; i < cur.index && i < moves.length; i++) pos[moves[i].start] = { p: inst.goals[moves[i].goal], kind: 'parked' };
    if (cur.index < moves.length) pos[moves[cur.index].start] = { p: pointAlong(moves[cur.index].path, cur.d), kind: 'moving' };
    return { pos: pos, active: cur.index < moves.length ? [cur.index] : [], cur: cur };
  }

  // ------------------------------------------------------------------ drawing
  var colors = {};
  function readColors() {
    var cs = getComputedStyle(document.documentElement);
    ['fg', 'muted', 'panel', 'line', 'start', 'goal', 'parked', 'zero', 'one', 'gamma', 'obstacle', 'obstacle-line', 'free', 'accent'].forEach(function (k) {
      colors[k] = cs.getPropertyValue('--' + k).trim();
    });
  }
  var xf = { s: 1, ox: 0, oy: 0 };
  function fit() {
    var ws = state.inst.workspace, xs = ws.map(function (p) { return p[0]; }), ys = ws.map(function (p) { return p[1]; });
    var xmin = Math.min.apply(null, xs), xmax = Math.max.apply(null, xs), ymin = Math.min.apply(null, ys), ymax = Math.max.apply(null, ys);
    var W = canvas.width, H = canvas.height, pad = 0.04;
    var s = Math.min(W / ((xmax - xmin) * (1 + 2 * pad)), H / ((ymax - ymin) * (1 + 2 * pad)));
    xf.s = s; xf.ox = W / 2 - s * (xmin + xmax) / 2; xf.oy = H / 2 + s * (ymin + ymax) / 2;
  }
  function X(p) { return xf.ox + xf.s * p[0]; }
  function Y(p) { return xf.oy - xf.s * p[1]; }
  function poly(pts, close) {
    ctx.beginPath();
    for (var i = 0; i < pts.length; i++) { if (i) ctx.lineTo(X(pts[i]), Y(pts[i])); else ctx.moveTo(X(pts[i]), Y(pts[i])); }
    if (close) ctx.closePath();
  }
  function circle(p, r) { ctx.beginPath(); ctx.arc(X(p), Y(p), r * xf.s, 0, 2 * Math.PI); }
  var dpr = 1;   // device pixels per CSS pixel; all stroke widths below are in CSS pixels
  function drawPath(path, color, width, dash) {
    ctx.save(); ctx.strokeStyle = color; ctx.lineWidth = width * dpr; ctx.lineJoin = 'round'; ctx.lineCap = 'round';
    ctx.setLineDash((dash || []).map(function (d) { return d * dpr; })); poly(path, false); ctx.stroke(); ctx.restore();
  }
  function stroke(width, dash) {
    ctx.lineWidth = width * dpr;
    ctx.setLineDash((dash || []).map(function (d) { return d * dpr; }));
    ctx.stroke();
  }
  function cross(p, size, color) {
    var x = X(p), y = Y(p);
    size = size * dpr;
    ctx.save(); ctx.strokeStyle = color; ctx.lineWidth = 2 * dpr;
    ctx.beginPath(); ctx.moveTo(x - size, y - size); ctx.lineTo(x + size, y + size); ctx.moveTo(x - size, y + size); ctx.lineTo(x + size, y - size); ctx.stroke(); ctx.restore();
  }
  function draw() {
    var inst = state.inst, sol = state.sol, r = inst.radius;
    fit();
    ctx.clearRect(0, 0, canvas.width, canvas.height);
    ctx.fillStyle = colors.panel; ctx.fillRect(0, 0, canvas.width, canvas.height);
    // workspace and obstacles
    ctx.save(); ctx.strokeStyle = colors['obstacle-line']; poly(inst.workspace, true); stroke(2); ctx.restore();
    if (state.view === 'freespace') {
      if (!state.fsPieces) {
        var fsp = new UD.FreeSpace(inst.workspace, inst.obstacles, r, state.arcStep, 1e-9);
        state.fsPieces = fsp.pieces.map(function (p) { return p.verts; });
      }
      ctx.save(); ctx.fillStyle = colors.free;
      state.fsPieces.forEach(function (v) { poly(v, true); ctx.fill(); });
      ctx.restore();
    }
    ctx.save(); ctx.fillStyle = colors.obstacle; ctx.strokeStyle = colors['obstacle-line'];
    inst.obstacles.forEach(function (o) { poly(o, true); ctx.fill(); stroke(1); });
    ctx.restore();
    var feasible = sol && sol.feasible && inst.starts.length > 0;
    var animating = state.view === 'animate';
    var rp = feasible && animating ? robotPositions(state.t) : null;    // static views show the initial state
    var cur = rp ? rp.cur : { index: 0 };
    // goals
    ctx.save(); ctx.strokeStyle = colors.goal;
    inst.goals.forEach(function (g) { circle(g, r); stroke(1.5, [4, 3]); });
    ctx.restore();
    // paths
    if (feasible) {
      var moves = sol.moves;
      if (state.view === 'assignment' && state.gamma0) {
        Object.keys(state.gamma0).forEach(function (i) {
          var g = state.gamma0[i];
          drawPath(g.path, +i === state.k0 ? colors.zero : colors.gamma, +i === state.k0 ? 3 : 1.5);
        });
        if (state.k0 !== null) { circle(inst.goals[state.gamma0[state.k0].goal], 2 * r); ctx.save(); ctx.strokeStyle = colors.zero; stroke(1, [3, 3]); ctx.restore(); }
      } else if (state.view === 'paths') {
        moves.forEach(function (mv) { drawPath(mv.path, mv.kind === '0-hop' ? colors.zero : colors.one, 1.5); if (mv.hop) cross(mv.hop, 4, colors.one); });
      } else {
        var done = rp ? rp.pos : null;
        for (var i = 0; i < moves.length; i++) {
          var finished = state.playback === 'parallel' ? (done && done[moves[i].start].kind === 'parked') : i < cur.index;
          if (finished) { ctx.save(); ctx.globalAlpha = 0.35; drawPath(moves[i].path, moves[i].kind === '0-hop' ? colors.zero : colors.one, 1.2); ctx.restore(); }
        }
        var activeMoves = rp ? rp.active : [];
        for (var q = 0; q < activeMoves.length; q++) {
          var mv = moves[activeMoves[q]];
          if (mv.kind === '1-hop' && mv.gamma && activeMoves.length === 1) drawPath(mv.gamma, colors.gamma, 1.5, [6, 4]);
          drawPath(mv.path, mv.kind === '0-hop' ? colors.zero : colors.one, 2.5);
          if (mv.hop) cross(mv.hop, 5, colors.one);
        }
      }
    }
    // robots
    inst.starts.forEach(function (s, i) {
      var info = rp ? rp.pos[i] : { p: s, kind: 'start' };
      var isMoving = info.kind === 'moving';
      circle(info.p, r);
      ctx.save();
      if (info.kind === 'parked') { ctx.fillStyle = colors.parked; ctx.fill(); ctx.strokeStyle = colors.goal; stroke(1.5); }
      else { ctx.fillStyle = colors.start; ctx.globalAlpha = isMoving ? 1 : 0.85; ctx.fill(); ctx.strokeStyle = colors.fg; stroke(isMoving ? 2 : 0.8); }
      ctx.restore();
      if (isMoving) { ctx.save(); ctx.strokeStyle = colors.fg; circle(info.p, 2 * r); stroke(1, [2, 3]); ctx.restore(); }
    });
    // current move highlight in the list
    var activeKey = feasible && animating && rp ? rp.active.join(',') : '';
    if (activeKey !== state.listIndex) {
      state.listIndex = activeKey;
      var activeSet = new Set(feasible && animating && rp ? rp.active : []);
      var items = document.querySelectorAll('#moves li');
      items.forEach(function (li, i) { li.classList.toggle('current', activeSet.has(i)); });
      var first = feasible && animating && rp && rp.active.length ? rp.active[0] : -1;
      if (first >= 0 && items[first] && items[first].scrollIntoView) items[first].scrollIntoView({ block: 'nearest' });
    }
  }

  // ------------------------------------------------------------------ loop
  function speed() {
    var base = state.playback === 'parallel' ? state.total / 6 : state.total / Math.max(1.5, 1.2 * state.sol.moves.length);
    return Math.pow(2, state.speedExp) * base;
  }
  function frame(ts) {
    try {
      if (state.playing && state.sol && state.sol.feasible && state.view === 'animate') {
        if (state.lastFrame !== null) {
          state.t += speed() * Math.min(0.1, (ts - state.lastFrame) / 1000);
          if (state.t >= state.total) { state.t = state.total; setPlaying(false); }
        }
        state.lastFrame = ts;
      } else state.lastFrame = null;
      draw();
    } catch (e) {
      if (!state.reported) { state.reported = true; console.error(e); }
    }
    requestAnimationFrame(frame);
  }

  // ------------------------------------------------------------------ interaction
  function resize() {
    dpr = window.devicePixelRatio || 1;
    var w = canvas.clientWidth;
    canvas.width = Math.round(w * dpr); canvas.height = Math.round(w * dpr);
  }
  function canvasPoint(ev) {
    var rect = canvas.getBoundingClientRect(), k = canvas.width / rect.width;
    var x = (ev.clientX - rect.left) * k, y = (ev.clientY - rect.top) * k;
    return [(x - xf.ox) / xf.s, (xf.oy - y) / xf.s];
  }
  function pickDisc(p) {
    var inst = state.inst, best = null;
    var hit = Math.max(inst.radius * 1.6, 14 * dpr / xf.s);   // at least a 14 CSS px grab radius
    [['starts', inst.starts], ['goals', inst.goals]].forEach(function (pair) {
      pair[1].forEach(function (q, i) {
        var d = UD.geometry.segLen(p[0], p[1], q[0], q[1]);
        if (d <= hit && (!best || d < best.d)) best = { d: d, set: pair[0], i: i, from: q.slice() };
      });
    });
    return best;
  }
  function clampToWorkspace(p) {
    var ws = state.inst.workspace, r = state.inst.radius;
    var xs = ws.map(function (q) { return q[0]; }), ys = ws.map(function (q) { return q[1]; });
    return [Math.min(Math.max(p[0], Math.min.apply(null, xs) + r), Math.max.apply(null, xs) - r),
            Math.min(Math.max(p[1], Math.min.apply(null, ys) + r), Math.max.apply(null, ys) - r)];
  }
  canvas.addEventListener('pointerdown', function (ev) {
    if (state.drag) return;
    var best = pickDisc(canvasPoint(ev));
    if (best) {
      best.wasPlaying = state.playing; best.moved = false;
      state.drag = best; state.playing = false;
      canvas.classList.add('dragging');
      canvas.setPointerCapture(ev.pointerId); ev.preventDefault();
    }
  });
  canvas.addEventListener('touchstart', function (ev) {
    // stop the page from scrolling only when a disc is under the finger
    if (ev.touches.length === 1 && pickDisc(canvasPoint(ev.touches[0]))) ev.preventDefault();
  }, { passive: false });
  canvas.addEventListener('pointermove', function (ev) {
    if (!state.drag) return;
    var p = clampToWorkspace(canvasPoint(ev));
    var d = state.drag;
    if (!d.moved && UD.geometry.segLen(p[0], p[1], d.from[0], d.from[1]) < state.inst.radius * 0.1) return;
    d.moved = true;
    state.inst[d.set][d.i] = p;
    state.sol = null; state.gamma0 = null;
  });
  function endDrag(ev) {
    var d = state.drag;
    if (!d) return;
    state.drag = null;
    canvas.classList.remove('dragging');
    if (d.moved) replan();            // replan starts the animation from the beginning
    else setPlaying(d.wasPlaying);    // a plain click/tap changes nothing
  }
  canvas.addEventListener('pointerup', endDrag);
  canvas.addEventListener('pointercancel', endDrag);

  function loadLater(name) { $('status').textContent = 'planning…'; requestAnimationFrame(function () { setTimeout(function () { loadScenario(name); }, 0); }); }
  $('scenario').addEventListener('change', function () { loadLater(this.value); });
  $('rand-new').addEventListener('click', function () { $('rand-seed').value = (num('rand-seed') + 1) % 100000; loadLater('random'); });
  ['rand-m', 'rand-obs', 'rand-r', 'rand-seed'].forEach(function (id) { $(id).addEventListener('change', function () { loadLater('random'); }); });
  $('view').addEventListener('change', function () { state.view = this.value; setPlaying(state.playing); });
  $('play').addEventListener('click', function () {
    if (!state.sol || !state.sol.feasible) return;
    if (state.view !== 'animate') { $('view').value = 'animate'; state.view = 'animate'; }
    if (state.t >= state.total) { state.t = 0; setPlaying(true); }
    else setPlaying(!state.playing);
  });
  $('step').addEventListener('click', function () {
    if (!state.sol || !state.sol.feasible) return;
    if (state.view !== 'animate') { $('view').value = 'animate'; state.view = 'animate'; }
    if (state.playback === 'parallel') {
      // jump to the next arrival or departure
      var next = state.total;
      for (var k = 0; k < state.schedule.length; k++) {
        var ev = [state.schedule[k], state.schedule[k] + state.sol.moves[k].length];
        for (var e = 0; e < 2; e++) if (ev[e] > state.t + 1e-9 && ev[e] < next) next = ev[e];
      }
      state.t = next;
    } else {
      var cur = currentMove(state.t);
      state.t = cur.index < state.cum.length ? state.cum[cur.index] : state.total;
    }
    setPlaying(false);
  });
  function setPlayback(mode) {
    state.playback = mode === 'parallel' ? 'parallel' : 'sequential';
    $('playback').value = state.playback;
    state.total = state.playback === 'parallel' ? state.makespan : state.seqTotal;
    state.t = 0; state.listIndex = null;
    setPlaying(true);
  }
  $('playback').addEventListener('change', function () { setPlayback(this.value); });
  $('reset').addEventListener('click', function () { state.t = 0; setPlaying(true); });
  $('speed').addEventListener('input', function () {
    state.speedExp = +this.value;
    this.setAttribute('aria-valuetext', Math.pow(2, state.speedExp).toFixed(2) + 'x');
  });
  $('arcstep').addEventListener('change', function () { state.arcStep = +this.value; replanLater(); });
  $('theme').addEventListener('click', function () {
    var root = document.documentElement;
    var dark = root.getAttribute('data-theme') === 'dark' || (!root.getAttribute('data-theme') && window.matchMedia('(prefers-color-scheme: dark)').matches);
    root.setAttribute('data-theme', dark ? 'light' : 'dark');
    try { localStorage.setItem('ud-theme', dark ? 'light' : 'dark'); } catch (e) { /* private mode */ }
    readColors();
  });
  try { var saved = localStorage.getItem('ud-theme'); if (saved) document.documentElement.setAttribute('data-theme', saved); } catch (e) { /* ignore */ }
  window.matchMedia('(prefers-color-scheme: dark)').addEventListener('change', readColors);
  window.addEventListener('resize', resize);
  (function watchDpr() {   // a window moved to a screen with another scale factor fires no resize
    var mq = window.matchMedia('(resolution: ' + (window.devicePixelRatio || 1) + 'dppx)');
    mq.addEventListener('change', function () { resize(); watchDpr(); }, { once: true });
  })();

  // ------------------------------------------------------------------ boot
  var params = new URLSearchParams(window.location.search);
  var initial = params.get('scenario') || 'cross';
  if (window.SCENARIOS[initial] || initial === 'random') $('scenario').value = initial;
  if (params.get('theme') === 'light' || params.get('theme') === 'dark') document.documentElement.setAttribute('data-theme', params.get('theme'));
  var views = ['animate', 'assignment', 'paths', 'freespace'];
  if (views.indexOf(params.get('view')) >= 0) { $('view').value = params.get('view'); state.view = params.get('view'); }
  if (params.get('playback') === 'sequential') { state.playback = 'sequential'; $('playback').value = 'sequential'; }
  readColors(); resize(); loadScenario($('scenario').value);
  var t0 = parseFloat(params.get('t'));
  if (isFinite(t0)) { state.t = Math.max(0, Math.min(1, t0)) * state.total; setPlaying(false); }
  requestAnimationFrame(frame);

  window.demo = {
    state: state,
    load: function (name) { $('scenario').value = name; loadScenario(name); },
    seek: function (frac) { state.t = Math.max(0, Math.min(1, frac)) * state.total; setPlaying(false); draw(); },
    play: function () { setPlaying(true); },
    pause: function () { setPlaying(false); },
    setView: function (v) { $('view').value = v; state.view = v; draw(); },
    setPlayback: setPlayback,
    setTheme: function (t) { document.documentElement.setAttribute('data-theme', t); readColors(); draw(); },
    draw: draw
  };
})();
