/*
 * An inverse-square field. Each segment ends halfway along a grid edge, as
 * in the original demo. A smaller grid on the playfield gives the little
 * traveling drop the same jagged silhouette as the large ones in Drift.
 */
const KinField = (() => {
  'use strict';
  const edges = [
    [],
    [0, 3],
    [3, 2],
    [0, 2],
    [1, 2],
    [0, 1, 2, 3],
    [1, 3],
    [1, 0],
    [1, 0],
    [1, 3],
    [1, 2, 0, 3],
    [1, 2],
    [0, 2],
    [3, 2],
    [0, 3],
    [],
  ];

  class Field {
    constructor(width = 360, height = 500, step = 4, pad = 52) {
      this.columns = Math.ceil((width + 2 * pad) / step) + 1;
      this.rows = Math.ceil((height + 2 * pad) / step) + 1;
      const size = this.columns * this.rows;
      this.step = step;
      this.pad = pad;
      this.ex = [0, step / 2, step, step / 2];
      this.ey = [step / 2, 0, step / 2, step];
      this.values = new Float64Array(size);
      this.square = new Float64Array(this.columns);
      this.inside = new Uint8Array(size);
      this.lo = new Int32Array(this.rows);
      this.hi = new Int32Array(this.rows);
      this.lines = new Int16Array(size * 8);
      this.length = 0;
    }
    // If a sum of N positive fields exceeds 1, at least one field
    // exceeds 1/N. Outside the union of these expanded silhouettes a
    // contour cannot exist. Still sum *every* body inside each active
    // span, so even distant drops pull on the same stepped boundary.
    spans(bodies, fixed) {
      const {lo, hi, columns, rows, step, pad} = this;
      const factor = Math.sqrt(bodies.length + fixed.length);
      lo.fill(columns);
      hi.fill(0);
      for (const list of [fixed, bodies])
        for (const b of list) {
          const stretch = b.stretch || 1;
          const reach = b.r * Math.max(stretch, 1 / stretch) * factor;
          const x = b.x + pad,
            y = b.y + pad;
          const left = Math.max(0, Math.floor((x - reach) / step));
          const right = Math.min(columns, Math.ceil((x + reach) / step) + 1);
          const first = Math.max(0, Math.floor((y - reach) / step));
          const last = Math.min(rows - 1, Math.ceil((y + reach) / step));
          for (let j = first; j <= last; j++) {
            lo[j] = Math.min(lo[j], left);
            hi[j] = Math.max(hi[j], right);
          }
        }
    }
    sample(bodies, background = null, fixed = null) {
      const {values, square, inside, columns, rows, step, pad, lo, hi} = this;
      if (fixed) this.spans(bodies, fixed);
      else {
        lo.fill(0);
        hi.fill(columns);
      }
      if (background) values.set(background);
      else values.fill(0);
      for (const b of bodies) {
        if (!b.r) continue;
        const mass = b.r * b.r;
        const left = pad + b.x,
          top = pad + b.y;
        // A stretched ellipse has the same area as the original circle.
        // dx, dy are the unit direction of travel or the impact normal.
        const factor = (b.stretch || 1) ** 2;
        const stretch = 1 / factor - factor;
        for (let col = 0; col < columns; col++) {
          const d = col * step - left;
          square[col] = d * d;
        }
        for (let row = 0; row < rows; row++) {
          const from = lo[row],
            to = hi[row];
          if (from >= to) continue;
          let i = row * columns + from;
          const d = row * step - top;
          const dy2 = d * d + 0.0001;
          if (!stretch) {
            for (let col = from; col < to; col++) {
              values[i++] += mass / (square[col] + dy2);
            }
          } else {
            const slope = step * b.dx;
            let proj = b.dy * d - left * b.dx + from * slope;
            for (let col = from; col < to; col++, proj += slope) {
              values[i++] += mass / (factor * (square[col] + dy2) + stretch * proj * proj);
            }
          }
        }
      }
      if (fixed) inside.fill(0);
      for (let row = 0; row < rows; row++) {
        const base = row * columns,
          end = base + hi[row];
        for (let i = base + lo[row]; i < end; i++) inside[i] = values[i] > 1 ? 1 : 0;
      }
    }
    trace() {
      const {inside, lines, columns, rows, step, pad, ex, ey, lo, hi} = this;
      let n = 0;
      for (let j = 0; j < rows - 1; j++) {
        const y = j * step - pad;
        // Include the one-cell halo where the next row enters a span.
        const from = Math.max(0, Math.min(lo[j], lo[j + 1]) - 1);
        const to = Math.min(columns - 1, Math.max(hi[j], hi[j + 1]));
        for (let i = from, t = j * columns + from; i < to; i++, t++) {
          const s =
            (inside[t] ? 8 : 0) |
            (inside[t + 1] ? 4 : 0) |
            (inside[t + columns + 1] ? 2 : 0) |
            (inside[t + columns] ? 1 : 0);
          if (s === 0 || s === 15) continue;
          const x = i * step - pad,
            path = edges[s];
          for (let k = 0; k < path.length; k++) {
            const edge = path[k];
            lines[n++] = x + ex[edge];
            lines[n++] = y + ey[edge];
          }
        }
      }
      this.length = n;
    }
    draw(ctx) {
      const a = this.lines;
      ctx.beginPath();
      for (let i = 0; i < this.length; i += 4) {
        ctx.moveTo(a[i], a[i + 1]);
        ctx.lineTo(a[i + 2], a[i + 3]);
      }
      ctx.stroke();
    }
  }
  return Field;
})();
if (typeof module !== 'undefined' && module.exports) module.exports = KinField;

/*
 * A shot is a fixed-time simulation in a 360 by 560 table. Aim, the actual
 * flight, the replay trail and the level designer all use this same function.
 * No wall clock, random impulses or input are read after launch.
 */
const KinMotion = (() => {
  'use strict';
  const W = 360,
    H = 560,
    R = 21,
    GOAL = 28,
    SPARK = R + 5,
    SPEED = 504;
  const TWIN = 15,
    SMALL = 10;
  const HZ = 180,
    STEP = 1 / HZ,
    LIFE = 3.25,
    MAX_SPEED = 670;
  const clamp = (n, a, b) => Math.max(a, Math.min(b, n));
  const circle = (arr) => ({x: arr[0], y: arr[1]});
  const rad = (d) => (d * Math.PI) / 180;
  const drag = Math.exp(-0.152 * STEP);
  const slow = Math.exp(-4.5 * STEP);
  const offset = (n, m) => Math.atan2(Math.sin(n - m), Math.cos(n - m));

  function segment(x, y, u, v) {
    const dx = u - x,
      dy = v - y;
    return {x, y, u, v, dx, dy, inv: 1 / (dx * dx + dy * dy)};
  }
  function obstacle(row, i) {
    const [type, x, y, a, b, c, d, e] = row;
    const p = {type, i, x, y, bit: 1 << i};
    switch (type) {
      case 'key':
        return {...p, r: 23, channel: a || 0, opens: 0};
      case 'gate':
        return {...p, ...segment(x, y, a, b), r: 6, channel: c || 0};
      case 'thread':
        return {...p, ...segment(x, y, a, b), r: 2.5};
      case 'veil': {
        // The right-hand normal in screen coordinates is the pass direction.
        const d = Math.hypot(b - y, a - x);
        return {...p, ...segment(x, y, a, b), r: 4, nx: (b - y) / d, ny: (x - a) / d};
      }
      case 'pinch':
        return {...p, r: 22};
      case 'fork':
        return {...p, r: 23, spread: rad(a || 36)};
      case 'flow':
        return {...p, r: 0, u: a, v: b, ax: c, ay: d};
      case 'pad':
        return {...p, r: a};
      case 'relay':
        return {...p, r: R};
      case 'well':
        return {...p, r: 17, strength: (a || 6.4) * 1000000};
      case 'portal':
        return {...p, r: 24, u: a, v: b};
      case 'rotor':
        return {...p, r: 6, arm: a, angle: rad(b), rate: rad(c)};
      case 'slider':
        return {...p, ...segment(x, y, a, b), r: 6, sx: c, sy: d, rate: e};
      case 'rail':
      case 'thorn':
      case 'glass':
        return {...p, ...segment(x, y, a, b), r: type === 'glass' ? 4 : type === 'thorn' ? 7 : 6};
      default:
        throw Error('Unknown obstacle ' + type);
    }
  }
  function course(layout) {
    const objects = layout.pieces.map(obstacle);
    const starts = [circle(layout.start)],
      goals = [circle(layout.goal)];
    if (layout.twin) starts.push(circle(layout.twin));
    if (layout.pair) goals.push(circle(layout.pair));
    const split = objects.some((o) => o.type === 'fork');
    const join = (starts.length === 2 || split) && goals.length === 1;
    for (const key of objects)
      if (key.type === 'key') {
        for (const gate of objects)
          if (gate.type === 'gate' && gate.channel === key.channel) key.opens |= gate.bit;
      }
    return {
      start: starts[0],
      goal: goals[0],
      starts,
      opposed: !!layout.opposed,
      goals,
      split,
      join,
      radius: starts.length === 2 ? TWIN : R,
      trace: !!layout.trace,
      threaded: objects.some((o) => o.type === 'thread'),
      life: layout.life || (split || starts.length > 1 ? 4.25 : LIFE),
      spark: layout.spark ? circle(layout.spark) : null,
      hint: rad(layout.angle || 0),
      gravity: layout.gravity || 0,
      objects,
      flows: objects.filter((o) => o.type === 'flow'),
      colliders: objects.filter((o) => o.type !== 'flow'),
      wells: objects.filter((o) => o.type === 'well'),
      moving: objects.filter((o) => o.type === 'rotor' || o.type === 'slider'),
    };
  }
  function at(o, t) {
    if (o.type === 'rotor') {
      const a = o.angle + o.rate * t,
        dx = o.arm * Math.cos(a),
        dy = o.arm * Math.sin(a);
      return segment(o.x - dx, o.y - dy, o.x + dx, o.y + dy);
    }
    if (o.type === 'slider') {
      const s = Math.sin(o.rate * t),
        dx = o.sx * s,
        dy = o.sy * s;
      return segment(o.x + dx, o.y + dy, o.u + dx, o.v + dy);
    }
    return o;
  }
  function closest(line, x, y) {
    const k = clamp(((x - line.x) * line.dx + (y - line.y) * line.dy) * line.inv, 0, 1);
    return {x: line.x + k * line.dx, y: line.y + k * line.dy};
  }
  // Signed squared clearance of the moving center. A portal accepts the
  // center itself, while a solid is expanded by the traveler's radius.
  function clearance(o, x, y, time, radius = R) {
    const a = o.type === 'slider' || o.type === 'rotor' ? at(o, time) : o;
    let dx = x - a.x,
      dy = y - a.y;
    if (a.inv) {
      const u = clamp((dx * a.dx + dy * a.dy) * a.inv, 0, 1);
      dx -= u * a.dx;
      dy -= u * a.dy;
    }
    const d2 = dx * dx + dy * dy;
    if (o.type === 'portal') return Math.min(d2, (x - o.u) ** 2 + (y - o.v) ** 2) - o.r * o.r;
    if (o.type === 'well' || o.type === 'key' || o.type === 'pinch' || o.type === 'fork')
      return d2 - o.r * o.r;
    return d2 - (o.r + radius) ** 2;
  }

  function inFlow(o, p) {
    return p.x >= o.x && p.x <= o.u && p.y >= o.y && p.y <= o.v;
  }
  function clampSpeed(p) {
    const v2 = p.vx * p.vx + p.vy * p.vy;
    if (v2 > MAX_SPEED * MAX_SPEED) {
      const k = MAX_SPEED / Math.sqrt(v2);
      p.vx *= k;
      p.vy *= k;
    }
  }
  // Each live drop shares a clock and the same mutable table. Resolve the
  // earliest event for *either* drop before moving on, so a passing key can
  // release the other drop's gate even within the same physics tick.
  function simulate(stage, angle, record = true, limit = Infinity, stopAtContact = false) {
    let t = 0,
      frame = 0,
      removed = 0,
      contacts = 0,
      jumps = 0,
      used = 0,
      bend = 0;
    let spark = false,
      strummed = false,
      status = 'spent',
      minGoal = Infinity,
      filled = 0;
    let canJoin = stage.join && stage.starts.length === 2,
      fused = false;
    const events = [],
      bodies = [],
      tracks = [];
    const all = (1 << stage.goals.length) - 1;
    function spawn(x, y, r, vx, vy) {
      const id = bodies.length;
      bodies.push({id, x, y, r, vx, vy, gate: -1, cut: false, done: false, lastHit: -1, pass: 0, wind: 0});
      tracks.push({id, start: frame, end: Infinity, dock: -1, samples: record ? new Array(frame) : null});
    }
    function capture() {
      if (!record) return;
      for (const p of bodies) {
        if (tracks[p.id].end < t) continue;
        tracks[p.id].samples.push({x: p.x, y: p.y, r: p.r, cut: p.cut});
      }
    }
    for (const p of stage.starts) {
      const speed = stage.opposed && bodies.length ? -SPEED : SPEED;
      spawn(p.x, p.y, stage.radius, speed * Math.cos(angle), speed * Math.sin(angle));
    }
    capture();
    function emit(p, kind, o = null, nx = 0, ny = 0, fromX = p.x, fromY = p.y, target = -1) {
      if (o) used |= o.bit;
      events.push({
        kind,
        t,
        id: p.id,
        x: p.x,
        y: p.y,
        r: p.r,
        nx,
        ny,
        i: o ? o.i : -1,
        fromX,
        fromY,
        target,
        removed,
      });
    }
    function reflect(p, nx, ny, o = null, ux = 0, uy = 0) {
      const relative = (p.vx - ux) * nx + (p.vy - uy) * ny;
      if (relative >= 0) return;
      const gain = o?.type === 'pad' ? 1.24 : o?.type === 'glass' ? 0.94 : 0.982;
      p.vx = (p.vx - 2 * relative * nx) * gain;
      p.vy = (p.vy - 2 * relative * ny) * gain;
      clampSpeed(p);
      contacts++;
      if (o?.type === 'glass') removed |= o.bit;
      const firstNote = o?.type === 'thread' && !strummed;
      if (firstNote) strummed = true;
      if (t - p.lastHit > 0.032 || o?.type === 'glass' || stage.trace || firstNote) {
        emit(p, o ? o.type : 'wall', o, nx, ny);
        p.lastHit = t;
      }
    }
    function target(p) {
      if (
        !spark &&
        stage.spark &&
        (stage.spark.x - p.x) ** 2 + (stage.spark.y - p.y) ** 2 <= (p.r + 5) ** 2
      ) {
        spark = true;
        emit(p, 'spark');
      }
      if ((stage.threaded && !strummed) || (stage.join && !fused) || (stage.split && bodies.length === 1))
        return;
      for (let i = 0; i < stage.goals.length; i++) {
        if (filled & (1 << i)) continue;
        const g = stage.goals[i];
        const d = (p.x - g.x) ** 2 + (p.y - g.y) ** 2;
        minGoal = Math.min(minGoal, d);
        if (d > GOAL * GOAL) continue;
        filled |= 1 << i;
        p.done = true;
        tracks[p.id].end = t;
        tracks[p.id].dock = i;
        emit(p, filled === all ? 'goal' : 'dock', null, 0, 0, p.x, p.y, i);
        if (filled === all) status = 'goal';
        return;
      }
    }
    function forces(p) {
      for (const well of stage.wells) {
        const dx = well.x - p.x,
          dy = well.y - p.y;
        const d2 = dx * dx + dy * dy + 22 * 22;
        const f = (well.strength * STEP) / (d2 * Math.sqrt(d2));
        bend += Math.abs((p.vx * dy - p.vy * dx) * f) / (p.vx * p.vx + p.vy * p.vy + 1);
        p.vx += dx * f;
        p.vy += dy * f;
      }
      for (const flow of stage.flows) {
        if (!inFlow(flow, p)) {
          p.wind &= ~flow.bit;
          continue;
        }
        if (!(p.wind & flow.bit)) emit(p, 'flow', flow);
        p.wind |= flow.bit;
        p.vx += flow.ax * STEP;
        p.vy += flow.ay * STEP;
      }
      p.vy += stage.gravity * STEP;
      if (stage.wells.length || stage.flows.length || stage.gravity) clampSpeed(p);
      const loss = t > stage.life - 0.48 ? slow : drag;
      p.vx *= loss;
      p.vy *= loss;
    }
    function interact(p, o, now) {
      const {type} = o;
      const oldX = p.x,
        oldY = p.y;
      if (type === 'well' || type === 'thorn') {
        status = type;
        emit(p, type, o);
      } else if (type === 'portal') {
        const first = (p.x - o.x) ** 2 + (p.y - o.y) ** 2 < (p.x - o.u) ** 2 + (p.y - o.v) ** 2;
        p.x = first ? o.u : o.x;
        p.y = first ? o.v : o.y;
        p.gate = o.i;
        p.cut = true;
        jumps++;
        emit(p, type, o, 0, 0, oldX, oldY);
      } else if (type === 'fork') {
        const a = Math.atan2(p.vy, p.vx),
          v = Math.hypot(p.vx, p.vy);
        removed |= o.bit;
        p.r = Math.min(p.r, TWIN);
        p.x = o.x;
        p.y = o.y;
        p.cut = true;
        p.vx = v * Math.cos(a - o.spread);
        p.vy = v * Math.sin(a - o.spread);
        spawn(p.x, p.y, p.r, v * Math.cos(a + o.spread), v * Math.sin(a + o.spread));
        emit(p, type, o, 0, 0, oldX, oldY);
      } else if (type === 'pinch') {
        p.r = SMALL;
        removed |= o.bit;
        emit(p, type, o);
      } else if (type === 'key') {
        removed |= o.bit | o.opens;
        emit(p, type, o);
      } else if (type === 'veil' && p.vx * o.nx + p.vy * o.ny > 0) {
        p.pass |= o.bit;
        emit(p, 'pass', o, o.nx, o.ny);
      } else {
        const m = at(o, now);
        const q = m.inv ? closest(m, p.x, p.y) : m;
        const d = Math.hypot(p.x - q.x, p.y - q.y) || 1;
        const nx = (p.x - q.x) / d,
          ny = (p.y - q.y) / d;
        if (type === 'relay') {
          const speed = Math.hypot(p.vx, p.vy);
          removed |= o.bit;
          p.x = o.x;
          p.y = o.y;
          p.vx = -nx * speed;
          p.vy = -ny * speed;
          p.cut = true;
          emit(p, type, o, nx, ny, oldX, oldY);
        } else if (type === 'slider') {
          const rate = Math.cos(o.rate * now) * o.rate;
          reflect(p, nx, ny, o, o.sx * rate, o.sy * rate);
        } else if (type === 'rotor') {
          reflect(p, nx, ny, o, -(q.y - o.y) * o.rate, (q.x - o.x) * o.rate);
        } else reflect(p, nx, ny, o);
      }
    }
    function reunite(a, b) {
      // Combine the incoming momenta. Preserve most of the speed, but
      // a perfectly head-on collision leaves the joined drop at rest.
      const d = Math.hypot(a.x - b.x, a.y - b.y);
      if (!canJoin) {
        if (d > a.r + b.r + 6) canJoin = true;
        return;
      }
      if (d > a.r + b.r + 3) return;
      // The larger circle can reach a rail neither small drop touches.
      // Seat it against that face first. In a gap too narrow for the
      // new radius the drops stay separate until there is room to join.
      const r = Math.min(R, Math.hypot(a.r, b.r));
      let x = clamp((a.x + b.x) / 2, r, W - r),
        y = clamp((a.y + b.y) / 2, r, H - r);
      const pass = a.pass | b.pass;
      for (let attempt = 0; attempt < 4; attempt++) {
        let free = true;
        for (const o of stage.colliders) {
          if ((removed | pass) & o.bit || !solids.has(o.type) || clearance(o, x, y, t, r) >= 0) continue;
          if (attempt === 3) return;
          const line = at(o, t);
          const q = line.inv ? closest(line, x, y) : line;
          const distance = Math.hypot(x - q.x, y - q.y);
          if (distance < 1e-4) return;
          const f = (o.r + r + 0.001) / distance;
          x = clamp(q.x + (x - q.x) * f, r, W - r);
          y = clamp(q.y + (y - q.y) * f, r, H - r);
          free = false;
        }
        if (free) break;
      }
      const oldX = a.x,
        oldY = a.y;
      const dx = a.vx + b.vx,
        dy = a.vy + b.vy;
      const len = Math.hypot(dx, dy);
      const speed = (Math.hypot(a.vx, a.vy) + Math.hypot(b.vx, b.vy)) * 0.485;
      const k = len > 1e-4 ? Math.min(4, speed / len) : 0;
      a.r = r;
      a.x = x;
      a.y = y;
      a.pass = pass;
      if (a.gate < 0) a.gate = b.gate;
      a.vx = dx * k;
      a.vy = dy * k;
      a.cut = b.done = fused = true;
      tracks[1].end = t;
      emit(a, 'join', null, b.x, b.y, oldX, oldY);
      target(a);
    }
    const steps = Math.min(stage.life * HZ, limit);
    for (frame = 1; frame <= steps; frame++) {
      t = frame * STEP;
      for (const p of bodies)
        if (!p.done) {
          p.cut = false;
          forces(p);
        }
      let left = STEP,
        iterations = 0;
      while (left > 1e-9 && iterations++ < 12 && status === 'spent') {
        let who = null,
          hit = null,
          dt = left,
          wallX = 0,
          wallY = 0;
        const start = t - left;
        for (const p of bodies) {
          if (p.done) continue;
          const {x, y, vx, vy, r} = p;
          const tx = vx > 0 ? (W - r - x) / vx : vx < 0 ? (r - x) / vx : Infinity;
          const ty = vy > 0 ? (H - r - y) / vy : vy < 0 ? (r - y) / vy : Infinity;
          if (tx <= dt || ty <= dt) {
            dt = Math.max(0, Math.min(tx, ty));
            who = p;
            hit = null;
            wallX = tx <= ty ? (vx > 0 ? -1 : 1) : 0;
            wallY = ty <= tx ? (vy > 0 ? -1 : 1) : 0;
          }
          for (const o of stage.colliders) {
            if (removed & o.bit || p.gate === o.i || p.pass & o.bit) continue;
            if (clearance(o, x + vx * dt, y + vy * dt, start + dt, r) >= 0) continue;
            let lo = 0,
              hi = dt;
            for (let i = 0; i < 15; i++) {
              const mid = (lo + hi) * 0.5;
              if (clearance(o, x + vx * mid, y + vy * mid, start + mid, r) < 0) hi = mid;
              else lo = mid;
            }
            dt = lo;
            hit = o;
            who = p;
          }
        }
        left -= dt;
        for (const p of bodies) {
          if (p.done) continue;
          p.x = clamp(p.x + p.vx * dt, p.r, W - p.r);
          p.y = clamp(p.y + p.vy * dt, p.r, H - p.r);
          if (p.gate >= 0) {
            const exit = stage.objects[p.gate];
            if (clearance(exit, p.x, p.y, t - left, p.r) > (exit.r + 4) ** 2 - exit.r ** 2) p.gate = -1;
          }
          if (p.pass) {
            for (const o of stage.colliders)
              if (p.pass & o.bit && clearance(o, p.x, p.y, t - left, p.r) > 1) p.pass &= ~o.bit;
          }
          target(p);
        }
        if (status !== 'spent') break;
        if (!who || who.done) continue;
        if (hit) interact(who, hit, t - left);
        else {
          if (wallX) reflect(who, wallX, 0);
          if (wallY) reflect(who, 0, wallY);
        }
      }
      if (status === 'spent' && stage.join && !fused && bodies.length === 2) reunite(bodies[0], bodies[1]);
      capture();
      if (stopAtContact && events.length && events.at(-1).kind !== 'flow') break;
      if (status !== 'spent' || iterations > 12 || contacts > 26 * bodies.length || jumps > 7 * bodies.length)
        break;
    }
    return {
      samples: tracks[0].samples,
      tracks,
      events,
      status,
      spark,
      strummed,
      contacts,
      time: t,
      angle,
      used,
      bend,
      near: Math.sqrt(minGoal),
      filled,
      fused,
      removed,
    };
  }
  // A short look ahead uses exactly the same integration and contacts as
  // a shot. In particular, never shorten stage.life to limit a preview:
  // that would bring the end-of-flight drag forward and change the curve.
  function preview(stage, angle, style, precision) {
    if (style === 'off') return null;
    const short = style !== 'long';
    const steps = short ? 45 : Math.ceil(HZ * (precision ? 1.45 : 1.04));
    return simulate(stage, angle, true, steps, short);
  }
  function position(shot, t, id = 0) {
    const track = shot.tracks?.[id] || shot;
    const v = clamp(t * HZ, track.start || 0, track.samples.length - 1),
      i = Math.floor(v);
    const a = track.samples[i],
      b = track.samples[i + 1];
    if (!b || b.cut) return a;
    return {x: a.x + (b.x - a.x) * (v - i), y: a.y + (b.y - a.y) * (v - i), r: a.r + (b.r - a.r) * (v - i)};
  }
  const solids = new Set(['rail', 'slider', 'rotor', 'pad', 'gate', 'glass', 'veil', 'thread']);
  return {
    W,
    H,
    R,
    TWIN,
    SMALL,
    GOAL,
    SPARK,
    HZ,
    LIFE,
    SPEED,
    MAX_SPEED,
    rad,
    clamp,
    course,
    at,
    closest,
    clearance,
    offset,
    simulate,
    preview,
    position,
    inFlow,
    solids,
  };
})();
if (typeof module !== 'undefined' && module.exports) module.exports = KinMotion;

/* Directions live in the rotated table's coordinate system. A gesture
   supplies a bearing and a visual extension, never a launch speed. */
const KinPull = (() => {
  'use strict';
  const {offset, clamp, rad} =
    typeof module !== 'undefined' && module.exports ? require('./motion.js') : KinMotion;
  // Blend through the edges of an assist without a hard angular jump.
  function steer(angle, target, center, edge, gain = 0) {
    const d = offset(angle, target);
    if (Math.abs(d) >= rad(edge)) return angle;
    const k = clamp((Math.abs(d) - rad(center)) / rad(edge - center), 0, 1);
    return target + d * (gain + (1 - gain) * k * k * (3 - 2 * k));
  }
  function assisted(state, angle) {
    const target = state.stage.hint;
    if (state.guide) return steer(angle, target, 6, 15);
    if (state.precision) return angle;
    const cardinal = Math.round(angle / (Math.PI / 2)) * (Math.PI / 2);
    if (state.intro) angle = steer(angle, target, 8, 22, 0.34);
    else if (state.kind === 'fold' && !state.first)
      angle = steer(angle, target, 2, state.idx < 3 ? 12 : 7, 0.22);
    else if (state.kind === 'practice' && !state.rival) angle = steer(angle, target, 3, 9, 0.1);
    return steer(angle, cardinal, 0.9, 3.1);
  }
  // Consume one sample. Avoid an angle change from the last few pixels
  // of a touch lifting off the glass. Keep fine aim relative to its anchor.
  function read(state, p, q, scale, lift) {
    const dx = q.x - p.x,
      dy = q.y - p.y;
    const distance = Math.hypot(dx, dy) * scale;
    if (distance < 9) {
      state.stretch = 0;
      p.last = p.mark = undefined;
      return null;
    }
    p.waiting = undefined;
    if (lift && state.aim && p.last && Math.hypot(q.x - p.last.x, q.y - p.last.y) * scale < 3.5) return;
    p.last = q;
    const reverse = state.control === 'pull';
    // The spring gets stiffer at the end so a short thumb travel works
    // even on tables where the drop starts close to the bottom edge.
    const extension = clamp((distance - 9) / 132, 0, 1);
    state.stretch = reverse ? 1 - (1 - extension) ** 2 : 0;
    p.raw = reverse ? Math.atan2(-dy, -dx) : Math.atan2(dy, dx);
    let angle = p.raw;
    if (state.precision && p.origin !== undefined) {
      const d = offset(angle, p.origin);
      const k = clamp((Math.abs(d) - 0.22) / 0.54, 0, 1);
      angle = p.anchor + 0.21 * d + k * k * (3 - 2 * k) * offset(p.raw, p.anchor + 0.21 * d);
      if (k >= 1) {
        state.precision = false;
        p.mark = undefined;
      }
    }
    if (p.mark === undefined || Math.abs(offset(p.rest, p.raw)) > 0.043) {
      p.rest = p.raw;
      p.mark = state.clock;
    }
    return angle;
  }
  function hint(rotated, reverse) {
    if (!reverse) return rotated ? 'Swipe right to split the drop.' : 'Swipe up to split the drop.';
    return rotated ? 'Pull left anywhere. Release.' : 'Pull down anywhere. Release.';
  }
  return {read, assisted, hint};
})();
if (typeof module !== 'undefined' && module.exports) module.exports = KinPull;

/* A pocket version of Bloom. The first obstacle catches the light,
 * two little rails answer the drop, and the halves meet in the ring. */
const KinArrival = (() => {
  'use strict';
  const {sin, cos, PI, round} = Math;
  const tau = PI * 2;
  const night = '#0d0d0d';
  const key = 'kin-arrival-v1';
  const tilt = 0.54,
    reach = 163,
    bank = 153;
  function position(x, y) {
    return {x: 200 + x * cos(tilt) - y * sin(tilt), y: 226 + x * sin(tilt) + y * cos(tilt)};
  }
  function route(u, sign) {
    return position(sign * bank * (1 - Math.abs(1 - 2 * u)), reach * (1 - 2 * u));
  }
  // A four-ink print on the dark face of the striped bumper. Grain and
  // the faint registration marks only need to be drawn once.
  function print() {
    const {ring, glow} = KinMarks;
    const layer = document.createElement('canvas');
    layer.width = 800;
    layer.height = 920;
    const g = layer.getContext('2d');
    g.scale(2, 2);
    let seed = 89653;
    const rng = () => (seed = (Math.imul(seed, 1664525) + 1013904223) >>> 0) / 4294967296;
    g.fillStyle = night;
    g.fillRect(0, 0, 400, 460);
    glow(g, 160, 186, 150, 0.14);
    glow(g, 200, 226, 156, 0.084);
    for (let j = 0; j < 640; j++) {
      const x = round(400 * rng()),
        y = round(446 * rng());
      const edge = Math.min(1, x / 30, (400 - x) / 30, y / 45, (446 - y) / 51);
      g.globalAlpha = (0.04 + 0.52 * rng() ** 3) * edge;
      const d = rng() > 0.89 ? 1.2 : 0.67;
      g.fillRect(x, y, d, d);
    }
    g.globalAlpha = 1;
    g.save();
    g.translate(200, 226);
    for (const [r, a, b] of [
      [158, 3.82, 4.78],
      [159, 0.98, 1.76],
      [168, 1.47, 1.77],
      [164, 3.77, 4.16],
    ]) {
      g.strokeStyle = '#585858';
      g.lineWidth = 0.65;
      g.beginPath();
      g.arc(0, 0, r, a, b);
      g.stroke();
    }
    for (let i = 0; i < 137; i++) {
      const a = (tau * i) / 137;
      g.globalAlpha = i % 5 ? 0.32 : 0.6;
      ring(g, 150 * cos(a), 150 * sin(a), i % 5 ? 0.58 : 0.95, true);
    }
    g.restore();
    const r = 82,
      disc = document.createElement('canvas');
    const n = (disc.width = disc.height = 4 * r);
    const ctx = disc.getContext('2d'),
      pixels = ctx.createImageData(n, n);
    for (let j = 0; j < n; j++) {
      const y = ((j + 0.5) * 2) / n - 1;
      for (let i = 0; i < n; i++) {
        const x = ((i + 0.5) * 2) / n - 1,
          dd = x * x + y * y;
        if (dd >= 1) continue;
        const z = Math.sqrt(1 - dd);
        const day = Math.max(0, -0.66 * x - 0.72 * y - 0.19 * z);
        const stripe = ((x + y + 2) * 8.5) % 1 < 0.18;
        const light = Math.min(
          1,
          0.025 + day ** 0.87 * 0.96 + (stripe ? 0.29 * (1 - day) ** 1.3 : 0) + 0.29 * Math.max(0, 1 - z * 6)
        );
        const tone = [13, 54, 144, 248][Math.min(3, Math.floor(light * 3 + rng()))];
        const k = 4 * (j * n + i);
        pixels.data[k] = pixels.data[k + 1] = pixels.data[k + 2] = tone;
        pixels.data[k + 3] = 255;
      }
    }
    ctx.putImageData(pixels, 0, 0);
    g.drawImage(disc, 200 - r, 226 - r, 2 * r, 2 * r);
    g.strokeStyle = '#939393';
    g.lineWidth = 0.9;
    ring(g, 200, 226, r - 0.2);
    g.beginPath();
    g.arc(200, 226, r - 0.35, 2.88, 5.18);
    g.strokeStyle = '#fff';
    g.lineWidth = 1.35;
    g.stroke();
    return {layer};
  }
  // On the third reunion the bumper becomes a window into Drift. Its
  // silhouette comes from the same inverse-square field as the first demo.
  function inside(g, scene, t, strength) {
    const {ring, glow} = KinMarks;
    const gap = 26 + 9 * sin(t * 1.8);
    const a = t * 0.64 - 0.44;
    const pair = [-1, 1].map((sign) => ({
      x: 200 + sign * gap * cos(a),
      y: 226 + sign * gap * sin(a),
      r: sign === 1 ? 16 : 22,
    }));
    g.save();
    g.globalAlpha = strength;
    g.fillStyle = night;
    ring(g, 200, 226, 81, true);
    glow(g, 200, 226, 80, 0.095);
    scene.field.sample(pair, null, []);
    scene.field.trace();
    g.strokeStyle = '#fff';
    g.lineCap = 'round';
    g.lineWidth = 1.9;
    scene.field.draw(g);
    for (const b of pair) ring(g, b.x, b.y, b.r * 0.2, true);
    g.restore();
  }
  function reunion(scene) {
    scene.meetings++;
    scene.voice.play(scene.meetings === 3 ? 'thread' : 'spark', 0, 3);
  }
  function paint(g, scene, t) {
    const {ring, glow, spark, goal, line} = KinMarks;
    g.setTransform(2, 0, 0, 2, 0, 0);
    g.drawImage(scene.layer, 0, 0, 400, 460);
    const f = scene.flight,
      active = scene.active;
    const u = f ? Math.min(1, Math.max(0, (scene.now - f.at) / 1740)) : 0;
    const travel = Math.min(1, u / 0.71);
    const arrival = Math.max(0, (u - 0.71) / 0.29);
    const hit = Math.max(0, 1 - Math.abs(travel - 0.5) * 9);
    const target = route(1, 0);
    const echo = active ? scene.drag.strength : 0;
    for (const [x, y, r] of [
      [94, 89, 4.8],
      [327, 361, 3.6],
      [177, 50, 2.3],
      [53, 290, 1.9],
      [218, 414, 2.8],
    ]) {
      const z = 0.86 + 0.14 * sin(t * 2 + x);
      glow(g, x, y, r * 4.8, 0.2 * z);
      spark(g, x, y, r * z);
    }
    // A tiny record of this chapter, in the same order as the top bar.
    for (let i = 0; i < scene.marks.length; i++) {
      const a = 3.83 + i * 0.115,
        x = 200 + 159 * cos(a),
        y = 226 + 159 * sin(a);
      glow(g, x, y, 9, scene.marks[i] ? 0.35 : 0.055);
      if (scene.marks[i] === 2) spark(g, x, y, 4.6);
      else {
        g.strokeStyle = scene.marks[i] ? '#eee' : '#555';
        g.lineWidth = 1;
        g.fillStyle = night;
        ring(g, x, y, 1.8, true);
        ring(g, x, y, 1.8);
      }
    }
    for (const sign of [-1, 1]) {
      g.save();
      g.translate(200, 226);
      g.rotate(tilt);
      g.lineCap = 'round';
      const x = sign * (bank + 19 + hit * 4);
      glow(g, x, 0, 47, 0.06 + 0.25 * hit);
      g.lineWidth = 6;
      g.strokeStyle = '#eee';
      line(g, x, -31, x, 31);
      g.fillStyle = '#161616';
      ring(g, x, -30, 1.1, true);
      ring(g, x, 30, 1.1, true);
      g.restore();
      g.fillStyle = '#fafafa';
      for (let i = 4; i < 46; i++) {
        const v = i / 49,
          q = route(v, sign);
        const trail = travel - v;
        const strength = trail >= 0 && trail < 0.24 ? (1 - trail / 0.24) * (1 - arrival) : 0;
        g.globalAlpha = 0.16 + 0.17 * (1 + sin(6 * v - 1.2 * t)) * 0.5 + 0.19 * echo + 0.46 * strength;
        ring(g, q.x, q.y, 0.85 + strength * 1.9, true);
      }
      g.globalAlpha = 1;
    }
    g.fillStyle = night;
    ring(g, target.x, target.y, 26, true);
    goal(g, target, t, arrival > 0, false, true);
    if (arrival > 0) {
      g.strokeStyle = 'rgba(255,255,255,' + (1 - arrival) + ')';
      g.lineWidth = 1.4;
      ring(g, target.x, target.y, 29 + arrival * 45);
      glow(g, target.x, target.y, 65, (1 - arrival) * 0.43);
      spark(g, target.x, target.y, 18 * sin(PI * arrival));
    }
    const wink = active ? Math.min(echo * 1.7, 1) : f ? Math.min(1, (1 - u) * 5) : scene.known ? 0.26 : 0;
    if (scene.meetings >= 3) {
      inside(g, scene, t, scene.meetings === 3 && f?.met ? Math.min(1, arrival * 2.5) : 1);
    } else if (wink > 0) {
      g.save();
      g.translate(216, 241);
      g.scale(1, wink);
      g.globalAlpha = wink;
      g.strokeStyle = '#fff';
      g.lineWidth = 1.25;
      g.fillStyle = night;
      g.beginPath();
      g.moveTo(-17, 0);
      g.quadraticCurveTo(0, -15, 17, 0);
      g.quadraticCurveTo(0, 15, -17, 0);
      g.fill();
      g.stroke();
      g.fillStyle = '#fafafa';
      ring(g, (scene.drag?.x || 0) * 0.085, (scene.drag?.y || 0) * 0.06, 3.5, true);
      g.restore();
    }
    const drag = active ? scene.drag : f;
    const k = active ? 1 : f ? Math.exp(-u * 28) * cos(u * 26) : 0;
    const dx = (drag?.x || 0) * k,
      dy = (drag?.y || 0) * k,
      d = Math.hypot(dx, dy);
    const a = Math.atan2(dy, dx),
      beads = [];
    if (f && travel < 1) {
      for (const sign of [-1, 1]) {
        const p = route(travel, sign);
        beads.push({
          x: p.x + 0.57 * dx,
          y: p.y + 0.57 * dy,
          r: 20.5 * Math.min(1, 0.15 + (1 - travel) * 14),
          dx: cos(a),
          dy: sin(a),
          stretch: 1 + d * 0.012,
        });
      }
    } else {
      const scale = f ? (1 - cos(PI * arrival)) * 0.5 : 1;
      const home = position(2 * sin(t * 0.7), reach + 3 * sin(t * 1.25));
      const p = {
        x: home.x + dx * 0.6,
        y: home.y + dy * 0.6,
        r: 29 * scale,
        dx: cos(a),
        dy: sin(a),
        stretch: 1 + d * 0.012,
      };
      if (scale > 0.03) {
        beads.push(p);
        if (d > 1) beads.push({x: home.x + dx * 1.89, y: home.y + dy * 1.89, r: 3 + d * 0.17});
        else {
          const l = (31 + 2 * sin(1.6 * t)) * scale;
          beads.push({x: p.x + l * cos(0.92 * t - 0.8), y: p.y + l * sin(0.92 * t - 0.8), r: 6 * scale});
        }
      }
    }
    if (beads.length) {
      const field = scene.field;
      field.sample(beads, null, []);
      field.trace();
      const split = f && travel < 1;
      for (const b of beads) {
        if (b !== beads[0] && !split) continue;
        glow(g, b.x, b.y, b.r * 1.98, 0.34);
        g.fillStyle = night;
        g.beginPath();
        g.ellipse(b.x, b.y, b.r * b.stretch, b.r / b.stretch, a, 0, tau);
        g.fill();
      }
      g.strokeStyle = '#fff';
      g.lineWidth = 2.6;
      g.lineCap = 'round';
      field.draw(g);
      g.fillStyle = '#fff';
      for (const b of beads) {
        if (b !== beads[0] && !split) continue;
        ring(g, b.x + sin(t) * 1.6, b.y - 1, 0.242 * b.r, true);
      }
    }
    if (f && arrival > 0 && !f.met) {
      f.met = true;
      reunion(scene);
    }
    if (f && u >= 1) scene.flight = null;
  }
  function begin(root, {voice, onBegin, toggleSound, returning = false, marks = [], known = false}) {
    const title = document.createElement('section');
    title.id = 'arrival';
    title.setAttribute('role', 'dialog');
    title.setAttribute('aria-label', 'Kin');
    title.setAttribute('aria-modal', 'true');
    const mark = root.querySelector('h1 svg').cloneNode(true);
    mark.classList.add('arrival-mark');
    mark
      .querySelector('.pupil')
      .setAttribute('transform', 'translate(24.8 3.2) scale(.58) translate(-24.8 -3.2)');
    const board = document.createElement('canvas');
    board.width = 800;
    board.height = 920;
    board.setAttribute('aria-hidden', 'true');
    const start = document.createElement('button');
    start.id = 'begin';
    start.type = 'button';
    start.textContent = returning ? 'Continue' : 'Begin';
    const audio = root.querySelector('#sound').cloneNode(true);
    audio.id = 'arrival-sound';
    audio.onclick = (e) => {
      e.stopPropagation();
      toggleSound();
      for (const k of ['aria-label', 'aria-pressed'])
        audio.setAttribute(k, root.querySelector('#sound').getAttribute(k));
    };
    const pictureFrame = document.createElement('div');
    pictureFrame.className = 'arrival-art';
    pictureFrame.append(board);
    title.append(mark, pictureFrame, start, audio);
    const siblings = [...root.children].filter((x) => !x.inert);
    for (const node of siblings) node.inert = true;
    root.append(title);
    root.dataset.opening = 'true';
    const reduced = matchMedia('(prefers-reduced-motion: reduce)');
    const picture = Object.assign(print(), {
      marks,
      known,
      voice,
      meetings: 0,
      field: new KinField(400, 460, 2, 2),
    });
    const g = board.getContext('2d', {alpha: false});
    let id,
      previous = 0,
      origin = performance.now(),
      done = false;
    let finger = null,
      skipClick = false;
    function stop() {
      finger = null;
      picture.active = false;
      picture.drag = null;
      voice.relax();
      if (reduced.matches) motion();
    }
    board.onpointerdown = (event) => {
      if (finger || event.button !== 0) return;
      voice.wake();
      skipClick = false;
      const rect = board.getBoundingClientRect();
      finger = {
        x: event.clientX,
        y: event.clientY,
        id: event.pointerId,
        scale: Math.min(rect.width / 400, rect.height / 460),
      };
      board.setPointerCapture(event.pointerId);
    };
    board.onpointermove = (event) => {
      if (!finger || event.pointerId !== finger.id) return;
      const dx = event.clientX - finger.x,
        dy = event.clientY - finger.y;
      const distance = Math.hypot(dx, dy);
      if (distance > 9) skipClick = true;
      if (!skipClick) return;
      const strength = Math.min(1, Math.max(0, (distance - 9) / (100 * finger.scale)));
      const gain = (31 * strength) / Math.max(1, distance);
      picture.active = true;
      picture.flight = null;
      picture.drag = {x: dx * gain, y: dy * gain, strength};
      if (reduced.matches) motion();
    };
    board.onpointerup = (event) => {
      if (event.pointerId !== finger?.id) return;
      if (picture.active && picture.drag.strength > 0.11) {
        voice.play('fork', 0);
        if (!reduced.matches) picture.flight = {...picture.drag, at: performance.now()};
        else reunion(picture);
      }
      stop();
    };
    board.onpointercancel = board.onlostpointercapture = (event) => {
      if (event.pointerId === finger?.id) stop();
    };
    const pause = () => {
      if (finger) stop();
      picture.flight = null;
    };
    window.addEventListener('blur', pause);
    function render(now) {
      picture.now = now;
      if (!previous || picture.flight || picture.active || now - previous >= 1000 / 30 || reduced.matches) {
        if (picture.active && picture.drag.strength) voice.wind(picture.drag.strength);
        paint(g, picture, reduced.matches ? 0 : (now - origin) / 1000);
        previous = now;
      }
      if (!reduced.matches) id = requestAnimationFrame(render);
    }
    function motion() {
      cancelAnimationFrame(id);
      previous = 0;
      if (reduced.matches) picture.flight = null;
      render(performance.now());
    }
    function close(e) {
      if (done || audio.contains(e.target)) return;
      if (skipClick && e.target === board) {
        skipClick = false;
        return;
      }
      done = true;
      voice.relax();
      window.removeEventListener('blur', pause);
      cancelAnimationFrame(id);
      reduced.removeEventListener?.('change', motion);
      document.removeEventListener('keydown', keys, true);
      for (const node of siblings) node.inert = false;
      root.dataset.opening = 'false';
      title.inert = true;
      title.style.pointerEvents = 'none';
      try {
        localStorage.setItem(key, '1');
      } catch {}
      voice.wake();
      voice.play('thread', 0, 0);
      if (reduced.matches || !title.animate) title.remove();
      else
        title
          .animate([{opacity: 1}, {opacity: 0}], {duration: 285, easing: 'ease-out', fill: 'forwards'})
          .finished.then(
            () => title.remove(),
            () => title.remove()
          );
      onBegin();
    }
    function keys(e) {
      if (e.key === 'Tab' || e.key === 'Shift') return;
      if (e.target === audio && (e.key === ' ' || e.key === 'Enter')) return;
      if (!['Enter', ' ', 'Escape'].includes(e.key)) return;
      e.preventDefault();
      e.stopImmediatePropagation();
      close(e);
    }
    title.onclick = close;
    document.addEventListener('keydown', keys, true);
    reduced.addEventListener?.('change', motion);
    motion();
    title.tabIndex = -1;
    title.focus({preventScroll: true});
  }
  function visited() {
    try {
      return localStorage.getItem(key) === '1';
    } catch {
      return false;
    }
  }
  return {begin, visited};
})();

/* Each shot plays a phrase. Two drops pan independently, then meet on
   the same chord. No samples, downloads or autoplay on page load. */
const KinVoice = (() => {
  'use strict';
  const notes = [0, 2, 4, 7, 9, 12, 14, 16, 19, 21];
  const roots = [0, 5, 2, 7, 4, 0, 9, 5, 0];
  const ratio = (n) => 2 ** (n / 12);
  class Voice {
    constructor(enabled) {
      this.enabled = enabled;
      this.ambience = false;
      this.haptic = true;
      this.ctx = null;
      this.chord = 0;
      this.lastTouch = -100;
      // A web view may return to the foreground without a visibility change.
      const recover = () => {
        if (this.ctx) this.wake();
      };
      window.addEventListener('kin-active', recover);
      window.addEventListener('pageshow', recover);
      window.addEventListener('focus', recover);
      // A touch release can authorize audio even if touch-down could not.
      document.addEventListener('pointerup', recover, true);
      document.addEventListener('click', (e) => {
        if (e.isTrusted) this.wake();
      }, true);
    }
    discard() {
      clearTimeout(this.check);
      this.check = null;
      const c = this.ctx;
      this.ctx = this.pad = this.bow = this.bus = this.mixer = null;
      if (c && c.state !== 'closed') c.close().catch(() => {});
    }
    verify(c) {
      clearTimeout(this.check);
      // WebKit can report "running" while the audio clock is stalled.
      const start = c.currentTime;
      this.check = setTimeout(() => {
        this.check = null;
        if (this.ctx !== c || document.hidden || !this.enabled) return;
        if (c.state === 'running' && c.currentTime > start) return;
        // One repair per interaction. Never loop on a system interruption.
        this.discard();
        this.wake(false);
      }, 450);
    }
    wake(check = true) {
      if (!this.enabled || document.hidden) return;
      try {
        if (this.ctx?.state === 'closed') this.discard();
        if (!this.ctx) {
          const Audio = window.AudioContext || window.webkitAudioContext;
          if (!Audio) return;
          const c = (this.ctx = new Audio());
          this.bus = c.createGain();
          this.bus.gain.value = 0.64;
          const limiter = c.createDynamicsCompressor();
          limiter.threshold.value = -15;
          limiter.knee.value = 9;
          limiter.ratio.value = 8;
          limiter.attack.value = 0.004;
          limiter.release.value = 0.12;
          this.bus.connect(limiter);
          limiter.connect(c.destination);
          this.mixer = c.createGain();
          this.mixer.connect(this.bus);
          const echo = c.createDelay(),
            repeat = c.createGain(),
            filter = c.createBiquadFilter();
          echo.delayTime.value = 0.179;
          repeat.gain.value = 0.19;
          filter.type = 'lowpass';
          filter.frequency.value = 1550;
          this.mixer.connect(echo);
          echo.connect(filter);
          filter.connect(repeat);
          repeat.connect(echo);
          repeat.connect(this.bus);
          this.update();
        }
        const c = this.ctx;
        if (check) this.verify(c);
        if (c.state !== 'running') c.resume().catch(() => {
          // Keep a newer context intact if an old request finishes late.
          if (this.ctx === c && c.state === 'closed') this.discard();
        });
      } catch {
        this.discard();
      }
    }
    tune(index) {
      const k = roots[Math.floor(index / 9) % 9] || 0;
      if (this.chord !== k) {
        this.chord = k;
        this.update();
      }
    }
    update() {
      if (!this.enabled) this.relax();
      const c = this.ctx;
      if (!c) return;
      const t = c.currentTime;
      this.bus.gain.setTargetAtTime(this.enabled ? 0.64 : 0, t, 0.01);
      const play = this.enabled && this.ambience;
      if (this.pad && (!play || this.pad.chord !== this.chord)) {
        this.pad.g.gain.setTargetAtTime(0, t, 0.17);
        for (const o of this.pad.nodes) o.stop(t + 1.1);
        this.pad = null;
      }
      if (!play || this.pad) return;
      const bed = (this.pad = {chord: this.chord, g: c.createGain(), nodes: []});
      bed.g.connect(this.bus);
      bed.g.gain.setValueAtTime(0, t);
      bed.g.gain.linearRampToValueAtTime(0.052, t + 1.45);
      // Independent slow tremolos make the chord breathe. Retuning a
      // chapter crossfades the old oscillators out, including their LFOs.
      for (const [i, degree] of [0, 7, 14, 19].entries()) {
        const o = c.createOscillator(),
          v = c.createGain(),
          lfo = c.createOscillator(),
          depth = c.createGain();
        o.frequency.value = 98 * ratio(degree + this.chord);
        v.gain.value = 0.55 - 0.09 * i;
        lfo.frequency.value = 0.044 + 0.017 * i;
        depth.gain.value = v.gain.value * 0.77;
        lfo.connect(depth);
        depth.connect(v.gain);
        o.connect(v);
        v.connect(bed.g);
        lfo.start(t);
        o.start(t);
        bed.nodes.push(lfo, o);
      }
    }
    tactile(kind) {
      if (!this.haptic || document.hidden) return;
      const now = performance.now();
      if (kind !== 'one' && kind !== 'launch' && now - this.lastTouch < 53) return;
      this.lastTouch = now;
      try {
        const device = window.webkit?.messageHandlers?.kinFeedback ?? window.kinFeedback;
        if (device) device.postMessage(kind);
        else navigator.vibrate?.({one: 14, click: 3, wind1: 2, wind2: 4, wind3: 6, launch: 9}[kind] || 6);
      } catch {}
    }
    // One breath of sound follows a contact. Moving the thumb bends the
    // same oscillator. A motionless hold falls silent without losing aim.
    wind(amount) {
      if (document.hidden || !(amount > 0)) return;
      const band = amount >= 0.9 ? 3 : amount >= 0.58 ? 2 : amount >= 0.2 ? 1 : 0;
      if (band > (this.band || 0)) {
        this.tactile('wind' + band);
        this.band = band;
      }
      const c = this.ctx;
      if (!this.enabled || !c) return;
      const t = c.currentTime;
      if (!this.bow) {
        const tone = c.createOscillator(),
          volume = c.createGain();
        volume.gain.value = 0;
        tone.frequency.value = 132 * ratio(this.chord);
        tone.connect(volume);
        volume.connect(this.bus);
        tone.start();
        this.bow = {tone, volume, last: -1};
      }
      const b = this.bow;
      if (Math.abs(b.last - amount) < 0.009) return;
      b.last = amount;
      const gain = b.volume.gain;
      b.tone.frequency.setTargetAtTime(132 * ratio(this.chord + 12 * amount), t, 0.033);
      gain.cancelScheduledValues(t);
      gain.setTargetAtTime(0.018 + 0.033 * amount, t, 0.024);
      gain.setTargetAtTime(0, t + 0.1, 0.23);
    }
    relax() {
      this.band = 0;
      if (!this.bow) return;
      const {tone, volume} = this.bow;
      this.bow = null;
      const t = this.ctx.currentTime;
      volume.gain.cancelScheduledValues(t);
      volume.gain.setTargetAtTime(0, t, 0.011);
      tone.stop(t + 0.07);
    }
    tick() {
      this.tactile('click');
    }
    output(pan) {
      const c = this.ctx;
      if (!pan || !c.createStereoPanner) return this.mixer;
      const p = c.createStereoPanner();
      p.pan.value = Math.min(1, Math.max(-1, pan));
      p.connect(this.mixer);
      return p;
    }
    note(freq, duration, volume, delay = 0, attack = 0.977, pan = 0, body = 0) {
      const c = this.ctx,
        t = c.currentTime + delay,
        out = this.output(pan);
      const partials =
        body === 1
          ? [
              [1, 1, 1],
              [1.51, 0.12, 0.52],
              [3.07, 0.11, 0.42],
            ]
          : body === 2
            ? [
                [1, 1, 1],
                [2.69, 0.13, 0.84],
                [4.73, 0.055, 0.45],
              ]
            : [
                [1, 1, 1],
                [2.003, 0.23, 0.6],
                [3.02, 0.076, 0.29],
              ];
      for (const [partial, gain, decay] of partials) {
        const o = c.createOscillator(),
          v = c.createGain(),
          stop = t + duration * decay;
        o.type = 'sine';
        o.frequency.setValueAtTime(freq * partial * attack, t);
        o.frequency.exponentialRampToValueAtTime(freq * partial, t + Math.min(0.069, duration * 0.27));
        v.gain.setValueAtTime(0.00001, t);
        v.gain.exponentialRampToValueAtTime(gain * volume, t + Math.min(0.009, duration * 0.06));
        v.gain.exponentialRampToValueAtTime(0.00001, stop);
        o.connect(v);
        v.connect(out);
        o.start(t);
        o.stop(stop + 0.018);
      }
    }
    play(kind, level = 0, n = 0, x = 180, replay = false) {
      if (document.hidden) return;
      if (!replay && !['flow', 'touch', 'pass', 'glint'].includes(kind)) {
        const pattern = {
          goal: 'one',
          spark: 'spark',
          fork: 'split',
          join: 'split',
          launch: 'launch',
          thorn: 'loss',
          well: 'loss',
          thread: 'spark',
          unfold: 'split',
          release: 'one',
        };
        this.tactile(pattern[kind] || 'join');
      }
      if (!this.enabled || !this.ctx) return;
      const base = 196 * ratio(roots[Math.floor(level / 9) % 9] || 0);
      const tone = (i) => base * ratio(notes[i]);
      const pitch = tone(1 + (n % 6));
      const pan = (x / 180 - 1) * 0.79;
      const note = (freq, time, volume, delay = 0, attack = 0.977, p = pan, body = 0) =>
        this.note(freq, time, volume, delay, attack, p, body);
      switch (kind) {
        case 'thread':
          note(tone(n % 7), 1.5, 0.152, 0, 1.024, pan, 2);
          note(tone(n % 7) * 2, 0.93, 0.062, 0.012, 0.988, -pan);
          break;
        case 'unfold':
          for (const [i, k] of [7, 4, 1, 0].entries())
            note(tone(k) / 1.5, 1.8, 0.082, i * 0.115, 1.109, i % 2 ? 0.54 : -0.54, 2);
          break;
        case 'release':
          for (const [i, k] of [0, 1, 4, 7, 6, 9].entries())
            note(tone(k), 2.65, 0.12, i * 0.205, 0.986, Math.sin(i * 1.7) * 0.7, i % 3);
          break;
        case 'launch':
        case 'touch':
          note(base * 0.73, 0.32, 0.146, 0, 1.58, pan, 1);
          break;
        case 'relay':
          note(pitch, 0.42, 0.14);
          note(pitch * 1.5, 0.46, 0.1, 0.034);
          break;
        case 'spark':
          note(tone(7) * 1.5, 0.98, 0.076, 0, 1, pan, 2);
          note(tone(8) * 1.5, 0.7, 0.056, 0.061);
          break;
        case 'glass':
          for (let i = 0; i < 4; i++) note(1.8 * tone(8 - i), 0.53, 0.051, i * 0.026, 1, pan, 2);
          break;
        case 'portal':
          note(pitch, 0.48, 0.12, 0, 1.65, -pan);
          note(pitch * 2, 0.55, 0.102, 0.068, 0.59);
          break;
        case 'well':
        case 'thorn':
          note(base / 2, 0.37, 0.133, 0, 1.81, pan, 1);
          break;
        case 'pad':
          note(pitch, 0.64, 0.196, 0, 0.58, pan, 1);
          break;
        case 'wall':
          note(pitch * 0.5, 0.33, 0.13, 0, 1.34, pan, 1);
          break;
        case 'key':
          note(tone(4), 0.52, 0.138);
          note(tone(6), 0.72, 0.093, 0.055);
          break;
        case 'gate':
          note(base, 0.32, 0.136, 0, 0.97, pan, 2);
          break;
        case 'pass':
        case 'flow':
          note(base * 1.5, 0.43, 0.052, 0, 0.6);
          break;
        case 'pinch':
          note(tone(8), 0.47, 0.088, 0, 0.24);
          break;
        case 'fork':
          note(tone(3), 0.69, 0.13, 0, 0.74, -0.68);
          note(tone(5), 0.74, 0.128, 0.029, 0.71, 0.68);
          break;
        case 'join':
          note(tone(0), 1.12, 0.155, 0, 1.32);
          note(tone(5), 0.92, 0.099, 0.028, 0.83);
          break;
        case 'dock':
          note(tone(5), 0.65, 0.12);
          note(tone(7), 0.56, 0.087, 0.043);
          break;
        case 'chapter':
          for (const [j, i] of [3, 4, 5, 7, 8, 9].entries())
            note(tone(i), 1.06, 0.076, 0.072 * j, 1, j / 5 - 0.5, 2);
          break;
        case 'glint':
          note(tone(8), 0.75, 0.069, 0, 1, 0, 2);
          break;
        case 'goal':
          note(tone(0) / 2, 1.87, 0.175, 0, 0.95, 0);
          note(tone(2), 1.67, 0.115, 0.058, 1, -0.25);
          note(tone(3), 1.36, 0.112, 0.14, 1, 0.23);
          note(tone(5), 1.72, 0.11, 0.24, 1, 0);
          break;
        default:
          note(pitch, 0.45, 0.14);
      }
    }
    hide() {
      clearTimeout(this.check);
      this.check = null;
      const c = this.ctx;
      if (!c || c.state === 'closed') return;
      // A quick app switch can finish suspending after the foreground wake.
      c.suspend().then(() => {
        if (this.ctx === c && !document.hidden) this.wake();
      }).catch(() => {});
    }
  }
  return Voice;
})();

/* The table and the miniature course maps share the same drawing code.
   Shape carries every distinction, even on a monochrome display. */
const KinMarks = (() => {
  'use strict';
  const {at, GOAL, W, H} = KinMotion;
  const ink = '#0d0d0d',
    white = '#fafafa',
    tau = Math.PI * 2;
  function ring(g, x, y, r, fill = false) {
    if (r <= 0) return;
    g.beginPath();
    g.arc(x, y, r, 0, tau);
    if (fill) g.fill();
    else g.stroke();
  }
  function line(g, x, y, u, v) {
    g.beginPath();
    g.moveTo(x, y);
    g.lineTo(u, v);
    g.stroke();
  }
  function poly(g, points, fill = false) {
    g.beginPath();
    g.moveTo(points[0], points[1]);
    for (let i = 2; i < points.length; i += 2) g.lineTo(points[i], points[i + 1]);
    if (fill) g.fill();
    else g.stroke();
  }
  function spark(g, x, y, r) {
    const d = r * 0.29;
    poly(
      g,
      [x, y - r, x + d, y - d, x + r, y, x + d, y + d, x, y + r, x - d, y + d, x - r, y, x - d, y - d],
      true
    );
  }
  function glow(g, x, y, r, a) {
    if (a <= 0) return;
    const f = g.createRadialGradient(x, y, 0, x, y, r);
    f.addColorStop(0, 'rgba(255,255,255,' + a + ')');
    f.addColorStop(1, 'rgba(255,255,255,0)');
    g.fillStyle = f;
    ring(g, x, y, r, true);
    g.fillStyle = white;
  }
  function goal(g, p, clock, winning, mini = false, waiting = false) {
    g.save();
    g.translate(p.x, p.y);
    const r = GOAL - 2;
    if (!mini) {
      if (!winning) {
        const wave = (clock * 0.64 + 0.18) % 1;
        glow(g, 0, 0, 48, 0.065 + 0.027 * Math.sin(clock * 3));
        g.strokeStyle = 'rgba(255,255,255,' + 0.38 * (1 - wave) + ')';
        g.lineWidth = 1.2;
        ring(g, 0, 0, r + 5 + wave * 11);
      }
      g.lineWidth = 1.5;
      g.lineCap = 'round';
      g.strokeStyle = winning ? white : '#b3b3b3';
      const a = clock * 0.52;
      for (let i = 0; i < 4; i++) {
        const theta = a + (i * Math.PI) / 2;
        g.beginPath();
        g.arc(0, 0, r + 6, theta - 0.095, theta + 0.095);
        g.stroke();
      }
      if (waiting && !winning) {
        // Two lights orbit a waiting ring until its halves are reunited.
        g.fillStyle = white;
        for (const q of [-1, 1]) ring(g, q * 32 * Math.cos(a), q * 32 * Math.sin(a), 2.55, true);
      }
    }
    g.strokeStyle = white;
    g.lineWidth = mini ? 10 : 4;
    ring(g, 0, 0, r);
    g.restore();
  }
  function stripes(g, p, r) {
    g.save();
    g.translate(p.x, p.y);
    if (p.stretch) {
      const a = Math.atan2(p.dy, p.dx);
      g.rotate(a);
      g.scale(p.stretch, 1 / p.stretch);
      g.rotate(-a);
    }
    g.rotate(-Math.PI / 4);
    g.strokeStyle = '#969696';
    g.lineWidth = 1.45;
    g.beginPath();
    for (let y = 0; y < r; y += 6.5) {
      const x = Math.sqrt(r * r - y * y);
      g.moveTo(-x, y);
      g.lineTo(x, y);
      if (y) {
        g.moveTo(-x, -y);
        g.lineTo(x, -y);
      }
    }
    g.stroke();
    g.restore();
  }
  function well(g, o, clock, mini) {
    g.save();
    g.translate(o.x, o.y);
    g.rotate(clock * 0.82);
    g.fillStyle = mini ? '#999' : '#232323';
    ring(g, 0, 0, o.r, true);
    if (!mini) {
      // The dot is lost inside the dark core. Outside, the arms suggest
      // the direction of curvature without imposing an orbit on the player.
      for (let i = 0; i < 3; i++) {
        g.rotate(tau / 3);
        for (let j = 0; j < 9; j++) {
          const d = j / 9,
            a = d * 1.68,
            r = o.r + 4 + 24 * d * d;
          g.fillStyle = 'rgba(255,255,255,' + (0.87 - 0.7 * d) + ')';
          ring(g, r * Math.cos(a), r * Math.sin(a), 1.9 - d * 0.7, true);
        }
      }
    }
    g.strokeStyle = white;
    g.lineWidth = mini ? 7 : 2;
    g.beginPath();
    g.arc(0, 0, o.r - 3, 0, tau * 0.8);
    g.stroke();
    g.restore();
  }
  function portal(g, x, y, clock, pair, mini) {
    g.save();
    g.translate(x, y);
    g.rotate(clock * 0.62);
    g.lineWidth = mini ? 8 : 2.5;
    g.lineCap = 'round';
    for (let i = 0; i < 2; i++) {
      g.rotate(Math.PI);
      g.beginPath();
      g.arc(0, 0, 24, -1.08, 1.08);
      g.stroke();
      if (!mini) {
        g.strokeStyle = '#939393';
        g.beginPath();
        g.arc(0, 0, 18, -0.83, 0.83);
        g.stroke();
        g.strokeStyle = white;
      }
    }
    g.fillStyle = white;
    if (pair === 0) ring(g, 0, 0, mini ? 7 : 3.1, true);
    else {
      ring(g, 0, -5, mini ? 4.4 : 2.7, true);
      ring(g, 0, 5, mini ? 4.4 : 2.7, true);
    }
    g.restore();
  }
  function arrow(g, x, y, a, size) {
    g.save();
    g.translate(x, y);
    g.rotate(a);
    poly(g, [-size, -size, 0, 0, -size, size]);
    g.restore();
  }
  // Filled diamonds are switches. The same one- or two-diamond figure
  // appears in the missing section of every plate they operate.
  function jewels(g, channel, mini, hollow = false) {
    const d = channel ? (mini ? 9 : 5.7) : 0;
    const r = channel ? (mini ? 8 : 5) : mini ? 13 : 8.4;
    for (const x of channel ? [-d, d] : [0]) {
      poly(g, [x - r, 0, x, -r, x + r, 0, x, r, x - r, 0], !hollow);
    }
  }
  function key(g, o, clock, mini) {
    g.save();
    g.translate(o.x, o.y);
    g.fillStyle = white;
    const phase = clock * 1.8;
    g.lineWidth = mini ? 5 : 1.6;
    g.strokeStyle = mini ? white : '#aaa';
    if (!mini) {
      g.rotate(0.07 * Math.cos(phase));
      for (let j = 0; j < 4; j++) {
        g.rotate(tau / 4);
        const d = 20 + 1.6 * Math.cos(phase);
        poly(g, [d - 6, -6, d, 0, d - 6, 6]);
      }
    }
    jewels(g, o.channel, mini);
    g.restore();
  }
  function gate(g, length, channel, mini, amount = 1) {
    const d = length / 2;
    g.lineCap = 'butt';
    g.lineWidth = mini ? 12 : 8;
    const step = 11;
    const limit = Math.max(0, (d - (mini ? 0 : 16)) * amount);
    for (let x = 0; x < limit; x += step) {
      const u = Math.min(limit, x + 7.4);
      line(g, x, 0, u, 0);
      line(g, length - x, 0, length - u, 0);
    }
    g.lineCap = 'round';
    g.lineWidth = mini ? 7 : 3;
    line(g, 0, -5, 0, 5);
    line(g, length, -5, length, 5);
    if (amount === 1) {
      g.translate(d, 0);
      g.lineWidth = mini ? 4 : 1.8;
      jewels(g, channel, mini, true);
    }
  }
  function membrane(g, length, mini) {
    g.strokeStyle = mini ? white : '#999';
    g.lineWidth = mini ? 9 : 1.6;
    line(g, 0, 4, length, 4);
    const count = Math.max(2, Math.round(length / 23));
    const step = length / count;
    g.lineWidth = mini ? 6 : 2.1;
    g.strokeStyle = white;
    for (let i = 0; i < count; i++) {
      const x = step * (i + 0.5);
      poly(g, [x - 4.5, -0.5, x, -5, x + 4.5, -0.5]);
    }
  }
  function pinch(g, o, clock, mini) {
    g.save();
    g.translate(o.x, o.y);
    g.strokeStyle = g.fillStyle = white;
    if (mini) {
      ring(g, 0, 0, 12, true);
      g.restore();
      return;
    }
    g.lineWidth = 2;
    ring(g, 0, 0, 3.6, true);
    g.lineCap = g.lineJoin = 'round';
    for (let k = 0; k < 4; k++) {
      g.rotate(tau / 4);
      const u = 10 + 2 * Math.cos(clock * 3.3);
      poly(g, [u + 5, -5, u, 0, u + 5, 5]);
      g.fillRect(21, -1, 2, 2);
    }
    g.restore();
  }
  function current(g, o, clock, mini) {
    g.save();
    const w = o.u - o.x,
      h = o.v - o.y;
    g.translate(o.x, o.y);
    g.fillStyle = mini ? '#3a3a3a' : '#191919';
    g.fillRect(0, 0, w, h);
    g.beginPath();
    g.rect(0, 0, w, h);
    g.clip();
    g.translate(w / 2, h / 2);
    g.rotate(Math.atan2(o.ay, o.ax));
    const reach = Math.hypot(w, h) / 2 + 22,
      step = 36;
    g.lineWidth = mini ? 6 : 1.3;
    g.lineCap = 'round';
    g.lineJoin = 'round';
    const offset = (clock * 29) % step;
    g.beginPath();
    for (let i = -Math.ceil(reach / 26); i <= Math.ceil(reach / 26); i++) {
      const y = i * 26;
      for (let x = -Math.ceil(reach / step) * step + offset + (i % 2) * 15; x <= reach; x += step) {
        g.moveTo(x - 4, y - 3.5);
        g.lineTo(x, y);
        g.lineTo(x - 4, y + 3.5);
        g.moveTo(x - 10, y);
        g.lineTo(x - 16, y);
      }
    }
    g.strokeStyle = mini ? '#999' : '#565656';
    g.stroke();
    g.restore();
  }
  function forkCores(o, clock, angle = -Math.PI / 2, merge = 0) {
    const d = (13.5 + 2.1 * Math.sin(3.8 * clock)) * (1 - merge);
    const nx = -Math.sin(angle),
      ny = Math.cos(angle);
    return [-1, 1].map((q) => ({
      x: o.x + q * nx * d,
      y: o.y + q * ny * d,
      dx: nx,
      dy: ny,
      r: 13.5 * Math.sqrt(1 - merge),
      stretch: 1 - 0.06 * Math.cos(3.8 * clock),
    }));
  }
  function fork(g, o, clock, mini, angle, merge = 0) {
    g.save();
    g.lineJoin = g.lineCap = 'round';
    g.strokeStyle = white;
    g.lineWidth = mini ? 6.5 : 1.9;
    if (mini) {
      for (const s of [-1, 1]) ring(g, o.x + s * 16, o.y, 13);
    } else {
      const cores = forkCores(o, clock, angle, merge);
      g.globalAlpha *= 1 - merge;
      for (let i = 0; i < 2; i++) {
        const b = cores[i];
        ring(g, b.x, b.y, 4.3);
        const a = angle + (i ? 1 : -1) * o.spread;
        const d = 26 + 1.4 * Math.sin(clock * 3.8);
        arrow(g, b.x + Math.cos(a) * d, b.y + Math.sin(a) * d, a, 4.4);
      }
    }
    g.restore();
  }
  function rail(g, o, time, mini, contact) {
    const m = at(o, time);
    const length = Math.hypot(m.dx, m.dy);
    g.save();
    g.lineJoin = g.lineCap = 'round';
    if (o.type === 'slider' && !mini) {
      const x = (o.x + o.u) / 2,
        y = (o.y + o.v) / 2;
      g.strokeStyle = '#737373';
      g.setLineDash([1, 5.5]);
      g.lineWidth = 1.5;
      line(g, x - o.sx, y - o.sy, x + o.sx, y + o.sy);
      g.setLineDash([]);
      g.fillStyle = '#838383';
      for (const i of [-1, 1]) ring(g, x + i * o.sx, y + i * o.sy, 2.15, true);
    }
    g.translate(m.x, m.y);
    g.rotate(Math.atan2(m.dy, m.dx));
    g.strokeStyle = g.fillStyle = white;
    if (o.type === 'gate') gate(g, length, o.channel, mini);
    else if (o.type === 'veil') membrane(g, length, mini);
    else if (o.type === 'thorn') {
      const count = Math.ceil(length / 12);
      const span = length / count;
      g.lineWidth = mini ? 12 : 1.7;
      line(g, 0, 0, length, 0);
      for (let i = 0; i < count; i++) {
        const x = i * span;
        poly(g, [x, 0, x + span / 2, -8, x + span, 0, x + span / 2, 8], true);
      }
    } else if (o.type === 'glass') {
      g.lineWidth = mini ? 13 : 8;
      line(g, 0, 0, length, 0);
      g.strokeStyle = ink;
      g.lineWidth = 5;
      line(g, 0, 0, length, 0);
      g.lineWidth = mini ? 7 : 3.2;
      const n = Math.max(2, Math.round(length / 28));
      for (let i = 1; i < n; i++) {
        const x = (i * length) / n;
        line(g, x - 3, 5, x + 3, -5);
      }
    } else {
      g.lineWidth = mini ? 15 : 12;
      if (contact && o.type === 'rail') {
        // The pins stay put. Only the span around the impact flexes.
        const {e, k} = contact;
        const along = ((e.x - m.x) * m.dx + (e.y - m.y) * m.dy) / length;
        const normal = (e.ny * m.dx - e.nx * m.dy) / length;
        const center = KinMotion.clamp(along, 0, length);
        const d = -normal * k * Math.min(6, center * 0.36, (length - center) * 0.36);
        g.beginPath();
        g.moveTo(0, 0);
        g.bezierCurveTo(0.32 * center, 0, 0.69 * center, d, center, d);
        g.bezierCurveTo(
          center + 0.31 * (length - center),
          d,
          center + 0.68 * (length - center),
          0,
          length,
          0
        );
        g.stroke();
      } else line(g, 0, 0, length, 0);
      if (!mini) {
        g.fillStyle = g.strokeStyle = ink;
        if (o.type === 'rotor') {
          ring(g, length / 2, 0, 4.2, true);
          g.fillStyle = white;
          ring(g, length / 2, 0, 1.55, true);
          g.lineWidth = 1.45;
          const a = o.rate > 0 ? 1 : -1;
          for (const [x, d] of [
            [9, -a],
            [length - 9, a],
          ])
            arrow(g, x, d * 3, (Math.PI / 2) * d, 4);
        } else if (o.type === 'slider') {
          const a =
            Math.atan2(o.sy, o.sx) -
            Math.atan2(m.dy, m.dx) +
            (o.rate * Math.cos(time * o.rate) < 0 ? Math.PI : 0);
          g.lineWidth = 1.65;
          for (const x of [length / 2 - 3, length / 2 + 3])
            arrow(g, x + 2 * Math.cos(a), 2 * Math.sin(a), a, 3.7);
        } else {
          ring(g, 1, 0, 1.6, true);
          ring(g, length - 1, 0, 1.6, true);
        }
      }
    }
    g.restore();
  }
  function pieces(g, stage, removed, time, clock, mini = false, direction = -Math.PI / 2, contacts = []) {
    let pair = 0;
    for (const o of stage.objects) {
      if (removed & o.bit) continue;
      switch (o.type) {
        case 'key':
          key(g, o, clock, mini);
          break;
        case 'thread':
        case 'flow':
          break;
        case 'fork':
          fork(g, o, clock, mini, direction, contacts[o.i]?.merge);
          break;
        case 'pinch':
          pinch(g, o, clock, mini);
          break;
        case 'pad':
        case 'relay':
          if (mini) {
            g.lineWidth = 7;
            ring(g, o.x, o.y, o.r, o.type === 'pad');
          } else if (o.type === 'pad') stripes(g, contacts[o.i]?.body || o, o.r - 5);
          else {
            g.lineWidth = 2;
            ring(g, o.x, o.y, 5);
          }
          break;
        case 'well':
          well(g, o, clock, mini);
          break;
        case 'portal':
          portal(g, o.x, o.y, clock, pair, mini);
          portal(g, o.u, o.v, clock, pair++, mini);
          break;
        default:
          rail(g, o, time, mini, contacts[o.i]);
      }
    }
  }
  function map(canvas, stage, rot = false) {
    const g = canvas.getContext('2d');
    canvas.width = rot ? H : W;
    canvas.height = rot ? W : H;
    if (rot) {
      g.translate(H, 0);
      g.rotate(Math.PI / 2);
    }
    for (const o of stage.flows) current(g, o, 0, true);
    g.fillStyle = g.strokeStyle = white;
    pieces(g, stage, 0, 0, 0, true);
    for (const p of stage.goals) goal(g, p, 0, 0, true);
    for (const p of stage.starts) ring(g, p.x, p.y, stage.radius + 3, true);
    if (stage.spark) spark(g, stage.spark.x, stage.spark.y, 14);
  }
  return {
    ink,
    white,
    tau,
    ring,
    line,
    poly,
    arrow,
    spark,
    goal,
    pieces,
    map,
    glow,
    current,
    forkCores,
    gate,
    jewels,
  };
})();

/* The same tracks feed the preview, the flight, the last try and the replay.
   All marks are evaluated at the playhead so a scrubbed shot has no history. */
const KinInk = (() => {
  'use strict';
  const {W, H, HZ, at, position, clamp} = KinMotion;
  const {tau, white, ring, line, poly, spark, arrow, gate} = KinMarks;
  const pi = Math.PI;
  const ease = (n) => 1 - (1 - clamp(n, 0, 1)) ** 3;
  const mix = (a, b, f) => a + (b - a) * f;
  const rebounds = new Set(['wall', ...KinMotion.solids]);
  const turns = new Set([...rebounds, 'fork', 'portal', 'relay', 'join']);
  function frame(g, s, train, aiming) {
    g.save();
    // A sparse film of registration dots helps judge a long bank.
    const unit = Math.max(0.86, 1 / s);
    g.lineCap = 'butt';
    // Only Studio needs a continuous edge for placing pieces.
    if (train) {
      g.strokeStyle = '#444';
      g.lineWidth = unit;
      g.strokeRect(0, 0, W, H);
    }
    g.fillStyle = train ? '#414141' : '#292929';
    const step = train ? 20 : 40;
    const size = Math.max(1.4, 1.1 / s);
    for (let x = 20; x < W; x += step)
      for (let y = 20; y < H; y += step) {
        g.fillRect(x - size / 2, y - size / 2, size, size);
      }
    if (!train && !aiming) {
      g.restore();
      return;
    }
    const corner = train ? 11 : 4;
    g.lineWidth = unit * (train ? 1.3 : 1);
    g.strokeStyle = train ? '#a0a0a0' : '#585858';
    for (const x of [0, W])
      for (const y of [0, H]) poly(g, [x + (x ? -corner : corner), y, x, y, x, y + (y ? -corner : corner)]);
    g.fillStyle = train ? '#6c6c6c' : '#606060';
    const ticks = train ? 1 : 0;
    const length = train ? 5 : 3;
    for (let j = 0; j < 2; j++) {
      g.translate(W, H);
      g.rotate(pi);
      for (let i = -ticks; i <= ticks; i++) {
        g.fillRect(W / 2 + i * 6 - 0.65, 0, 1.3, i ? 2 : length);
        g.fillRect(0, H / 2 + i * 6 - 0.65, i ? 2 : length, 1.3);
      }
    }
    g.restore();
  }
  // Equal arc-length samples. The escape from a portal, birth of a
  // twin and hand-off to a relay each start a fresh stretch of marks.
  function follow(shot, from, to, gap, phase, visit) {
    for (const track of shot.tracks) {
      const a = track.samples;
      let left = phase;
      const start = Math.max(track.start + 1, Math.floor(from * HZ) + 1);
      const end = Math.min(a.length - 1, Math.floor(to * HZ));
      for (let i = start; i <= end; i++) {
        const q = a[i - 1],
          p = a[i];
        if (p.cut) {
          left = gap;
          continue;
        }
        const vx = p.x - q.x,
          vy = p.y - q.y,
          d = Math.sqrt(vx * vx + vy * vy);
        if (d <= 0) continue;
        while (d >= left) {
          const t = left / d;
          visit(q.x + vx * t, q.y + vy * t, vx / d, vy / d, (i - 1 + t) / HZ, i);
          left += gap;
        }
        left -= d;
      }
    }
  }
  function trail(g, shot, from, to, gap, radius, color, phase = 0) {
    g.save();
    g.fillStyle = color;
    g.beginPath();
    follow(shot, 0, to, gap, phase, (x, y, dx, dy, t) => {
      if (t < from) return;
      g.moveTo(x + radius, y);
      g.arc(x, y, radius, 0, tau);
    });
    g.fill();
    g.restore();
  }
  // Use a dashed silhouette so the player's solid dot and the jagged
  // outline remain legible when the two shots take nearly the same line.
  function ghost(g, shot, stage, time, quiet) {
    if (time > shot.time + 0.53) return;
    g.save();
    if (!quiet) trail(g, shot, Math.max(0, time - 0.4), Math.min(time, shot.time), 5, 1, '#767676');
    g.strokeStyle = '#cacaca';
    g.lineWidth = 1.8;
    g.lineCap = 'round';
    g.setLineDash([1.2, 5.1]);
    for (const track of shot.tracks) {
      if (time * HZ < track.start) continue;
      if (track.end <= time) {
        if (track.dock < 0) continue;
        const q = stage.goals[track.dock];
        g.globalAlpha = 0.82 * (1 - ease((time - track.end) / 0.49));
        ring(g, q.x, q.y, 33 + 14 * ease((time - track.end) / 0.49));
        continue;
      }
      const p = position(shot, time, track.id);
      g.globalAlpha = 0.78;
      ring(g, p.x, p.y, p.r);
      g.setLineDash([]);
      ring(g, p.x, p.y, 3.5);
      g.setLineDash([1.2, 5.1]);
    }
    g.restore();
  }
  function wake(g, shot, time, finish) {
    const life = [0.36, 0.49, 0.42, 0.45, 0.45, 0.6, 0.57][finish] || 0.36;
    const step = [6.2, 13, 3.8, 20, 4.7, 12, 19][finish] || 6;
    g.save();
    g.strokeStyle = g.fillStyle = white;
    g.lineCap = 'round';
    // Measure from the launch, fading out old marks in place. Restarting
    // from a moving time window shifts every dot by a sample each frame.
    follow(shot, 0, time, step, 0, (x, y, dx, dy, t, i) => {
      const f = 1 - (time - t) / life;
      if (f < 0) return;
      g.globalAlpha = (0.075 + 0.65 * f * f) * Math.min(1, f * 9);
      const u = (i * 984.651) % 11;
      switch (finish) {
        case 1:
          g.lineWidth = 1.4;
          ring(g, x, y, 2 + 4 * f);
          break;
        case 2:
          for (const q of [-1, 1]) {
            const d = q * (3 + 5 * Math.sin(f * pi));
            const a = x + d * dy,
              b = y - d * dx;
            g.lineWidth = 0.7 + 1.65 * f;
            line(g, a, b, a + dx * 3.55, b + dy * 3.55);
          }
          break;
        case 3:
          g.lineWidth = 1.35;
          poly(g, [
            x - dx * 13 * f - dy * 10 * f,
            y - dy * 13 * f + dx * 10 * f,
            x,
            y,
            x - dx * 13 * f + dy * 10 * f,
            y - dy * 13 * f - dx * 10 * f,
          ]);
          break;
        case 4:
          for (const side of [-1, 1]) {
            const d = side * Math.sin(t * 42) * (4 + 6 * f);
            ring(g, x + d * dy, y - d * dx, 0.85 + 1.15 * f, true);
          }
          break;
        case 5: {
          const off = (u - 5.5) * (1 - f) * 9;
          g.globalAlpha = 0.04 + 0.77 * f;
          spark(g, x + off * dy, y - off * dx, (2 + u * 0.66) * f);
          break;
        }
        case 6: {
          // Little lunar phases. The oldest mark dwindles to a line.
          const radius = 1.6 + 4.7 * f,
            tilt = Math.atan2(dy, dx) - 0.5;
          const edge = Math.acos(0.18 + 0.58 * f);
          g.beginPath();
          g.arc(x, y, radius, tilt + edge, tilt - edge);
          const shift = 2 * radius * Math.cos(edge);
          g.arc(
            x + shift * Math.cos(tilt),
            y + shift * Math.sin(tilt),
            radius,
            tilt + pi + edge,
            tilt + pi - edge,
            true
          );
          g.fill();
          break;
        }
        default:
          ring(g, x, y, 0.75 + 1.9 * f, true);
      }
    });
    g.restore();
  }
  function dial(g, p, angle, precision, short) {
    g.save();
    g.translate(p.x, p.y);
    g.rotate(angle);
    g.lineWidth = 1.35;
    g.strokeStyle = '#979797';
    const r = short ? 34 : 40;
    if (precision) {
      for (let i = -9; i <= 9; i++) {
        const a = (i * 5 * pi) / 180,
          d = i % 3 ? 3 : 6;
        const x = Math.cos(a),
          y = Math.sin(a);
        line(g, x * r, y * r, x * (r + d), y * (r + d));
      }
    }
    g.strokeStyle = white;
    g.lineWidth = 2.1;
    g.lineJoin = g.lineCap = 'round';
    arrow(g, precision ? r + 7 : r, 0, 0, 4.8);
    g.restore();
  }
  function heading(g, aim, stage, precision) {
    // Stationary marks stay registered to the thumb while fine-tuning.
    // A taper leaves the rebound, exit direction or fork to be discovered.
    const shot = aim.path;
    if (shot) {
      const stop = shot.events.find((event) => event.kind !== 'flow');
      const end = Math.min(shot.time, stop ? stop.t - 1 / HZ : 0.25);
      g.save();
      g.fillStyle = white;
      follow(shot, 0.105, end, 11.5, 0, (x, y, dx, dy, t) => {
        const k = clamp((0.253 - t) / 0.15, 0, 1);
        const fade = clamp((end - t) * 31, 0, 1);
        g.globalAlpha = (0.32 + 0.68 * k) * fade;
        ring(g, x, y, 0.84 + 1.67 * k, true);
      });
      g.restore();
    }
    for (const [id, p] of stage.starts.entries())
      dial(g, p, aim.angle + (stage.opposed && id ? pi : 0), precision, stage.starts.length === 2);
  }
  // Events record the drop center. Place the mark at the tangent on the wall.
  function bankMark(g, e, color) {
    const x = e.x - e.nx * (e.r - 1);
    const y = e.y - e.ny * (e.r - 1);
    const dx = 7 * e.ny, dy = 7 * e.nx;
    g.save();
    g.lineWidth = 2;
    g.strokeStyle = color;
    g.lineCap = 'round';
    line(g, x - dx, y - dy, x + dx, y + dy);
    g.restore();
  }
  function aimLine(g, shot, stage, clock, guide, precision) {
    const events = shot.events.filter((e) => turns.has(e.kind));
    const first = events[0],
      second = events.find((e) => e.t > first.t + 0.06);
    const end = guide
      ? shot.time
      : Math.min(
          shot.time,
          precision ? 1.45 : 1.04,
          precision ? (second ? second.t + 0.17 : 1.45) : first ? first.t + 0.3 : 1.04
        );
    const gap = guide ? 10 : 9.75;
    trail(g, shot, 0.105, end, gap, guide ? 1.45 : 1.95, guide ? '#a2a2a2' : white, (clock * 29) % gap);
    g.save();
    g.lineWidth = 1.35;
    g.strokeStyle = guide ? '#ababab' : white;
    for (const e of events) {
      if (e.t > end) break;
      if (!rebounds.has(e.kind)) continue;
      if (e.kind === 'wall') bankMark(g, e, g.strokeStyle);
      ring(g, e.x, e.y, 4.9);
      if (e.kind === 'rotor' || e.kind === 'slider') {
        const m = at(stage.objects[e.i], e.t);
        g.setLineDash([3, 4]);
        line(g, m.x, m.y, m.u, m.v);
        g.setLineDash([]);
      }
    }
    for (const [id, p] of stage.starts.entries())
      dial(g, p, shot.angle + (stage.opposed && id ? pi : 0), !guide && precision, stage.starts.length === 2);
    if (!guide && precision && end <= shot.time) {
      g.strokeStyle = '#a8a8a8';
      g.setLineDash([1.5, 4]);
      for (const t of shot.tracks) {
        if (t.start > end * HZ || t.end < end) continue;
        const p = position(shot, end, t.id);
        ring(g, p.x, p.y, p.r);
      }
    }
    g.restore();
  }
  function opening(g, origin, clock, reverse) {
    const {x, y} = origin;
    if (reverse) {
      // A hollow fingertip travels down. The outgoing chevron always
      // points at the splitter, in the opposite direction.
      const phase = (clock * 0.67 + 0.12) % 1;
      const hand = 0.5 - 0.5 * Math.cos(Math.min(1, phase * 1.37) * pi);
      g.save();
      g.lineWidth = 1.75;
      g.lineCap = g.lineJoin = 'round';
      g.globalAlpha = 0.58 + 0.32 * hand;
      arrow(g, x, y - 37 - 4 * hand, -pi / 2, 5.2);
      g.globalAlpha = 0.24 + 0.66 * Math.sin(phase * pi);
      g.lineWidth = 1.3;
      for (let j = 0; j < 4; j++) if (j / 4 < hand) ring(g, x, y + 34 + j * 7, 1.15, true);
      ring(g, x, y + 35 + 30 * hand, 5.6);
      g.restore();
      return;
    }
    const t = (clock * 0.82 + 0.15) % 1;
    const d = 13 * ease(t);
    g.lineWidth = 2;
    g.lineCap = g.lineJoin = 'round';
    g.globalAlpha = 0.44 + 0.5 * Math.sin(t * pi);
    for (let i = 0; i < 3; i++) ring(g, x, y - 37 - i * 9 - d, 1.45, true);
    arrow(g, x, y - 70 - d, -pi / 2, 5.5);
    g.globalAlpha = 1;
  }
  // Freefall has a uniform pull in table space. Keep the direction
  // visible at the edges when the device turns or a hint is on screen.
  function gravity(g, clock, sign) {
    g.save();
    g.lineCap = g.lineJoin = 'round';
    g.strokeStyle = '#bdbdbd';
    g.lineWidth = 1.5;
    for (const x of [7, W - 7]) {
      for (let i = 0; i < 3; i++) {
        g.globalAlpha = 0.62 + 0.31 * Math.sin(clock * 4 - i * 1.4);
        arrow(g, x, H / 2 - 6 + i * 8, (sign * pi) / 2, 3.5);
      }
    }
    g.restore();
  }
  function pulse(g, x, y, from, to, t, opacity = 1) {
    if (t < 0 || t >= 1) return;
    g.globalAlpha = opacity * (1 - t) ** 1.65;
    g.lineWidth = 1.7;
    ring(g, x, y, mix(from, to, ease(t)));
    g.globalAlpha = 1;
  }
  function scatter(g, x, y, t, size, n, angle = 0, arc = tau) {
    if (t < 0 || t >= 1) return;
    g.save();
    g.globalAlpha = (1 - t) ** 1.5;
    g.lineWidth = 1.95;
    g.lineCap = 'round';
    g.beginPath();
    for (let i = 0; i < n; i++) {
      const a = angle + ((i + 0.5) * arc) / n - arc / 2;
      const d = size * (0.8 + 0.2 * Math.sin(i * 7.28)) * (0.3 + 0.7 * ease(t));
      const dx = Math.cos(a),
        dy = Math.sin(a),
        len = (1 - t) * size * 0.19;
      g.moveTo(x + dx * d, y + dy * d);
      g.lineTo(x + dx * (d + len), y + dy * (d + len));
    }
    g.stroke();
    g.restore();
  }
  function scatterGlass(g, o, t) {
    const n = Math.round(Math.hypot(o.dx, o.dy) / 10);
    g.save();
    g.lineWidth = 1.6;
    g.globalAlpha = (1 - t) ** 1.35;
    g.beginPath();
    for (let i = 0; i < n; i++) {
      const a = i * 12.355;
      const d = 34 * ease(t) * (0.75 + 0.25 * Math.cos(i * 8.24));
      const x = o.x + (o.dx * i) / n + Math.cos(a) * d,
        y = o.y + (o.dy * i) / n + Math.sin(i * 5.35) * d + 16 * t * t;
      g.moveTo(x, y);
      g.lineTo(x + 7 * Math.sin(a + t * 10), y + 7 * Math.cos(a + t * 10));
    }
    g.stroke();
    g.restore();
  }
  function impact(g, e, stage, age) {
    const o = stage.objects[e.i],
      {x, y, r} = e;
    if (age < 0 || age > 0.6) return;
    g.save();
    g.strokeStyle = g.fillStyle = white;
    g.lineCap = g.lineJoin = 'round';
    if (e.kind === 'glass' && age < 0.48) scatterGlass(g, o, age / 0.48);
    else if (e.kind === 'pad') pulse(g, o.x, o.y, o.r - 10, o.r * 0.15, age / 0.42);
    else if (e.kind === 'spark') {
      const m = stage.spark;
      scatter(g, m.x, m.y, age / 0.45, 42, 8, pi / 8);
      pulse(g, m.x, m.y, 5, 25, age / 0.41);
      g.globalAlpha = 1 - ease(age / 0.3);
      spark(g, m.x, m.y, 8 + 18 * ease(age / 0.3));
    } else if (e.kind === 'portal' || e.kind === 'relay') {
      pulse(g, e.fromX, e.fromY, r, 3, age / 0.28);
      pulse(g, x, y, 6, 38, age / 0.36);
    } else if (e.kind === 'key') {
      pulse(g, o.x, o.y, 17, 41, age / 0.34);
      scatter(g, o.x, o.y, age / 0.41, 40, 4);
      if (age < 0.24)
        for (const target of stage.objects) {
          if (!(o.opens & target.bit)) continue;
          g.save();
          g.translate(target.x, target.y);
          g.rotate(Math.atan2(target.dy, target.dx));
          g.globalAlpha = 1 - age / 0.24;
          gate(g, Math.hypot(target.dx, target.dy), target.channel, false, 1 - ease(age / 0.24));
          g.restore();
        }
    } else if (e.kind === 'join') {
      pulse(g, x, y, 18, 51, age / 0.47, 0.58);
    } else if (e.kind === 'fork') {
      pulse(g, x, y, 21, 46, age / 0.34, 0.53);
    } else if (e.kind === 'pinch') {
      pulse(g, o.x, o.y, 38, 4, age / 0.28);
    } else if (e.kind === 'pass') {
      pulse(g, x + o.nx * (r + 4), y + o.ny * (r + 4), 5, r + 14, age / 0.35);
    } else if (e.kind === 'dock' || e.kind === 'goal') {
      const target = stage.goals[e.target];
      pulse(g, target.x, target.y, 27, 66, age / 0.61);
      scatter(g, target.x, target.y, age / 0.58, 59, 12);
    } else if (rebounds.has(e.kind)) {
      const a = x - e.nx * r,
        b = y - e.ny * r,
        angle = Math.atan2(e.ny, e.nx);
      if (e.kind === 'wall' && age < 0.34) {
        // Two short ripples skim the edge outward from the bank.
        const f = age / 0.34;
        g.save();
        g.translate(a, b);
        g.rotate(angle);
        g.lineWidth = 2.5;
        g.globalAlpha = (1 - f) ** 1.42;
        for (const sign of [-1, 1]) {
          const y = sign * 62 * ease(f);
          line(g, 0, sign * 52 * f, 0, y + sign * 8);
          ring(g, 0, y + sign * 14, 1.5, true);
        }
        g.restore();
      }
      scatter(g, a, b, age / 0.31, 31, 5, angle, pi);
      const t = age / 0.25;
      if (t < 1) {
        g.lineWidth = 2 * (1 - t) + 0.8;
        g.globalAlpha = (1 - t) ** 1.5;
        g.beginPath();
        g.arc(a, b, r * 0.45 + 20 * ease(t), angle - 0.84, angle + 0.84);
        g.stroke();
      }
    }
    g.restore();
  }
  return {
    frame,
    trail,
    ghost,
    wake,
    heading,
    bankMark,
    aimLine,
    opening,
    gravity,
    impact,
    pulse,
    scatter,
    rebounds,
    ease,
    mix,
  };
})();

/* One local 360 by 560 drawing surface for every device, preview and mode. */
const KinView = (() => {
  'use strict';
  const {W, H, HZ, clamp, position} = KinMotion;
  const {ink, white, ring, spark, goal, pieces, current, forkCores, glow} = KinMarks;
  const {frame, trail, wake, aimLine, opening, gravity, impact, pulse, scatter, rebounds, ease, mix} = KinInk;
  const pi = Math.PI;

  function smooth(t) {
    t = clamp(t, 0, 1);
    return t * t * (3 - 2 * t);
  }
  // Keep the fork facing the player. An eventual bank into its back must
  // never make it flip while the thumb is still choosing a heading.
  function facing(stage, fork, aim, shot, time) {
    const dx = fork.x - stage.start.x,
      dy = fork.y - stage.start.y;
    const rest = Math.atan2(dy, dx);
    const delta = KinMotion.offset((shot || aim)?.angle ?? rest, rest);
    const cone = clamp(Math.atan2(83, Math.hypot(dx, dy)), 0.29, 1.1);
    const a = rest + delta * (1 - smooth(Math.abs(delta) / cone));
    if (!shot) return a;
    const split = shot.events.find((e) => e.kind === 'fork');
    if (!split || split.t - time > 0.16) return a;
    const from = position(shot, split.t - 2 / HZ);
    const travel = Math.atan2(split.fromY - from.y, split.fromX - from.x);
    return a + KinMotion.offset(travel, a) * smooth(1 - (split.t - time) / 0.16);
  }
  // The solver transfers a drop from a fork's rim to its center in one
  // tick. Ease those few samples toward the handoff once per flight. Keep
  // this drawing track separate from the shot the game scores and saves.
  // The drop, its wake and a racing ghost all follow the same curve.
  const drawings = new WeakMap();
  function drawing(shot) {
    if (!shot || shot.tracks.length < 2) return shot;
    if (drawings.has(shot)) return drawings.get(shot);
    let result = shot,
      start = 0;
    for (const e of shot.events) {
      if (e.kind === 'spark' || e.kind === 'flow') continue;
      const split = e.kind === 'fork';
      const span = Math.min(e.t - start, split ? 0.092 : 0.062);
      start = e.t;
      if ((!split && e.kind !== 'join') || span <= 1 / HZ) continue;
      const frame = Math.round(e.t * HZ),
        end = position(shot, e.t);
      const a = split ? position(shot, e.t - 2 / HZ) : end;
      const b = split ? position(shot, e.t - 1 / HZ) : position(shot, e.t + 1 / HZ);
      let vx = b.x - a.x,
        vy = b.y - a.y;
      if (vx * vx + vy * vy > 16) vx = vy = 0;
      if (result === shot) {
        const tracks = shot.tracks.map((tr) => ({...tr, samples: tr.samples.slice()}));
        result = {...shot, tracks, samples: tracks[0].samples, transfers: []};
      }
      result.transfers.push({e, split, span});
      for (const tr of result.tracks) {
        if (tr.start >= frame || tr.end < e.t) continue;
        const path = tr.samples;
        path[frame] = {...end, cut: false};
        for (let n = 1; n < span * HZ && frame - n > tr.start; n++) {
          const p = path[frame - n],
            k = smooth(1 - n / (span * HZ));
          path[frame - n] = {...p, x: mix(p.x, end.x - vx * n, k), y: mix(p.y, end.y - vy * n, k)};
        }
      }
    }
    drawings.set(shot, result);
    return result;
  }
  function intake(shot, time) {
    if (!shot?.transfers) return;
    for (const {e, split, span} of shot.transfers) {
      const left = e.t - time;
      if (left > 0 && left < span) return {e, split, k: smooth(1 - left / span)};
    }
  }
  function travelers(state, shot, clock, elapsed, taken, last, bodies, dots, pull) {
    const {stage, aim, mode, quiet, time, since} = state;
    const miss = mode === 'miss';
    const count = shot ? shot.tracks.length : stage.starts.length;
    for (let id = 0; id < count; id++) {
      const track = shot?.tracks[id];
      if (track && (time * HZ < track.start - 1e-5 || (time >= track.end && track.dock < 0))) continue;
      const p = shot ? position(shot, time, id) : stage.starts[id];
      let {x, y} = p;
      let r = p.r || stage.radius;
      const blend = pull?.k || 0;
      // Conserve the apparent area as the two fields overlap.
      if (pull) r = mix(r, pull.e.r * (pull.split ? Math.SQRT2 : Math.SQRT1_2), blend);
      const hit = last[id],
        age = hit ? elapsed - hit.t : 1;
      let dx = 1,
        dy = 0,
        scale = 1,
        stretch = 1;
      if (track && time >= track.end && track.dock >= 0) {
        const socket = stage.goals[track.dock];
        const t = quiet ? 1 : ease((elapsed - track.end) / 0.32);
        x = mix(x, socket.x, t);
        y = mix(y, socket.y, t);
        scale = 1 - t;
      } else if (miss) {
        const t = quiet ? 1 : ease(since / 0.26);
        if (hit?.kind === 'well') {
          const o = stage.objects[hit.i];
          x = mix(x, o.x, t);
          y = mix(y, o.y, t);
        }
        scale = 1 - t;
      } else if (!shot && aim && state.stretch > 0) {
        // Keep the front of the drop near the actual departure point.
        // Stretch the back toward the finger, thinning the neck. The
        // visible core moves with the skin while the solver stays put.
        const a = aim.angle + (stage.opposed && id ? pi : 0);
        dx = Math.cos(a);
        dy = Math.sin(a);
        const along = (pos, dir, max) =>
          Math.abs(dir) < 0.001 ? Infinity : (dir > 0 ? pos : max - pos) / Math.abs(dir);
        const room = Math.min(along(x, dx, W), along(y, dy, H));
        const k = Math.min(state.stretch, clamp((room / r - 1.08) / 1.69, 0, 1));
        stretch = 1.05 + 0.35 * k;
        x -= dx * r * k * 0.72;
        y -= dy * r * k * 0.72;
        bodies.push({
          x: x - dx * r * (0.86 + 0.81 * k),
          y: y - dy * r * (0.86 + 0.81 * k),
          r: r * (0.22 + 0.1 * k),
          dx,
          dy,
          stretch: 1 + 0.17 * k,
        });
        scale = 1 - 0.09 * k;
      } else if (shot && !quiet) {
        const samples = track.samples;
        const i = clamp(Math.round(time * HZ), track.start, samples.length - 1);
        const a = samples[Math.max(track.start, i - 1)],
          b = samples[i];
        const v = b.cut ? 0 : Math.hypot(b.x - a.x, b.y - a.y);
        if (v > 0) {
          dx = (b.x - a.x) / v;
          dy = (b.y - a.y) / v;
          const speed = clamp((v * HZ) / 550, 0, 1.25);
          stretch = 1 + speed * 0.135;
          const tail = speed * clamp(age / 0.07, 0, 1) * clamp(time / 0.065, 0, 1) * (1 - blend);
          if (tail > 0.18) {
            const back = r * (0.89 + 0.36 * tail);
            bodies.push({x: x - dx * back, y: y - dy * back, r: r * 0.32 * tail});
          }
          if (tail > 0.68) {
            const d = r * (1.72 + 0.14 * Math.sin(30 * time + id * 2));
            bodies.push({x: x - dx * d, y: y - dy * d, r: r * 0.117 * tail});
          }
        }
        if (mode === 'flight' && state.recoil && time < 0.116 && !hit) {
          const a = shot.angle + (stage.opposed && id ? pi : 0);
          const u = Math.min(1, time / 0.047);
          const k = state.recoil * (1 - u) ** 2;
          const fx = Math.cos(a),
            fy = Math.sin(a);
          x -= fx * r * 0.72 * k;
          y -= fy * r * 0.72 * k;
          if (k > 0.02) {
            dx = fx;
            dy = fy;
            bodies.push({
              x: x - fx * r * (0.86 + 0.81 * k),
              y: y - fy * r * (0.86 + 0.81 * k),
              r: r * 0.32 * k,
              dx,
              dy,
              stretch: 1 + 0.17 * k,
            });
          }
          stretch += state.recoil * 0.39 * Math.cos(time * 65) * (1 - time / 0.116) ** 2;
        }
        // A short liquid neck reaches toward the spark and the ring.
        for (const q of [stage.spark, ...stage.goals]) {
          if (!q || (taken && q === stage.spark)) continue;
          const u = q.x - x,
            v = q.y - y,
            d = Math.hypot(u, v);
          if (d > 0 && d < r + 33) {
            const k = Math.min((r * 1.09) / d, 0.8);
            bodies.push({x: x + u * k, y: y + v * k, r: r * 0.32 * ease((r + 33 - d) / 34)});
          }
        }
        // Stretch a single neck toward the closest strand. With a bent
        // line, summing both faces at a knot would double the drop's mass.
        if (stage.threaded) {
          let nearest,
            dist = r + 21;
          for (const o of stage.objects) {
            if (o.type !== 'thread') continue;
            const q = KinMotion.closest(o, x, y),
              d = Math.hypot(x - q.x, y - q.y);
            if (d < dist && d > 0) {
              nearest = q;
              dist = d;
            }
          }
          if (nearest) {
            const f = (r * 1.045) / dist;
            bodies.push({
              x: mix(x, nearest.x, f),
              y: mix(y, nearest.y, f),
              r: r * 0.355 * ease((r + 21 - dist) / 20),
            });
          }
        }
        if (hit && age < 0.16 && rebounds.has(hit.kind)) {
          dx = hit.nx;
          dy = hit.ny;
          stretch = 1 - 0.32 * Math.cos(age * 35) * Math.exp(-age * 18);
        } else if (hit?.kind === 'relay' && age < 0.19) {
          bodies.push({x: hit.fromX, y: hit.fromY, r: r * (1 - ease(age / 0.19))});
        } else if (hit?.kind === 'join' && age < 0.19) {
          stretch = 1 + 0.16 * Math.sin(age * 32) * (1 - age / 0.19) ** 2;
        } else if (hit?.kind === 'pinch' && age < 0.14) {
          scale = 1 + (1 - ease(age / 0.14)) * 0.9;
        }
      } else if (!shot && !quiet && mode !== 'edit') {
        const a = aim ? aim.angle + (stage.opposed && id ? pi : 0) : clock * 1.14 + id * pi;
        dx = Math.cos(a);
        dy = Math.sin(a);
        stretch = aim ? 1.115 : 1 + 0.047 * Math.sin(clock * 2.61);
        const reach = aim ? 1.08 : 0.89;
        bodies.push({
          x: x + dx * r * reach,
          y: y + dy * r * reach,
          r: r * (aim ? 0.27 : 0.164 + 0.045 * Math.sin(clock * 3.3)),
        });
        scale = 0.79 + 0.21 * ease(since / 0.19);
      }
      if (scale > 0.025) {
        bodies.push({x, y, r: r * scale, dx, dy, stretch: mix(stretch, 1, blend)});
        const dot = clamp(0.283 * mix(r, pull?.e.r || r, blend), 3.7, 6.4) * Math.min(scale, 1);
        dots.push({x, y, r: dot * (aim ? 1.09 : 1), shadow: stage.opposed && id === 1});
      }
    }
  }
  class View {
    constructor(canvas, header, footer) {
      this.canvas = canvas;
      this.header = header;
      this.footer = footer;
      this.g = canvas.getContext('2d', {alpha: false});
      this.fluid = new KinField(W, H, 2, 6);
      this.base = new Float64Array(this.fluid.values.length);
      this.resize(false);
    }
    resize(drift = this.drift) {
      this.drift = drift;
      this.h = drift ? 500 : H;
      const box = this.canvas.getBoundingClientRect();
      this.bounds = box;
      const w = box.width,
        h = box.height;
      if (!w || !h) return;
      const top = this.header.getBoundingClientRect();
      const bottom = this.footer.getBoundingClientRect();
      this.rot = w >= h;
      const root = this.canvas.parentElement;
      const sideCaption = this.rot && ['edit', 'replay'].includes(root.dataset.mode);
      const cue = getComputedStyle(this.footer.querySelector('#cue'));
      const textTop = sideCaption
        ? bottom.top + 3
        : bottom.bottom - parseFloat(cue.bottom) - parseFloat(cue.lineHeight);
      const above = top.bottom - box.top + 7;
      // Keep the full 44-point invitation target outside the throwing surface.
      // Use stable bounds so dismissing it never shifts the shot.
      const stacked = !this.rot || w < 590;
      const inset = stacked && !drift && this.footer.querySelector('#explore') ? 46 : 6;
      const below = Math.min(bottom.top - inset, textTop - 9) - box.top;
      const margin = drift ? 6 : Math.min(16, w * 0.04);
      const left = Math.max(margin, top.left - box.left - 26);
      const right = w - Math.max(margin, box.right - top.right - 26);
      this.mx = (left + right) / 2;
      this.my = (above + below) / 2;
      let scale;
      if (this.rot) {
        const side = this.header.querySelector('#controls').getBoundingClientRect();
        const gutter = Math.max(top.left - box.left + 56, box.right - side.left + 6);
        const raised = Math.max(12, top.top - box.top);
        const under = Math.min((right - left) / this.h, (below - above) / W);
        const between = Math.min((w - gutter * 2) / this.h, (below - raised) / W);
        if (between > under) this.my = (raised + below) / 2;
        scale = Math.max(under, between);
      } else {
        scale = Math.min((below - above) / this.h, (right - left) / W);
      }
      this.s = clamp(scale, 0.1, 2.35);
      // Wide phones have space beside the table. Use a measured column
      // for captions and the editor name, clear of the surface and notch.
      const column = this.mx - (this.s * this.h) / 2 - (top.left - box.left) - 12;
      root.dataset.side = String(this.rot && column >= 80 && bottom.top - top.bottom >= 155);
      root.style.setProperty('--column', Math.min(190, Math.max(0, column)) + 'px');
      const dpr = Math.min(window.devicePixelRatio || 1, 3, Math.sqrt(5400000 / (w * h)));
      const rw = Math.round(w * dpr),
        rh = Math.round(h * dpr);
      if (rw !== this.canvas.width || rh !== this.canvas.height) {
        this.canvas.width = rw;
        this.canvas.height = rh;
      }
      this.scaleX = rw / w;
      this.scaleY = rh / h;
    }
    at(e) {
      // The canvas is fixed. A new contact or resize refreshes its origin
      // without forcing layout after a cue change on every pointer move.
      if (e.type === 'pointerdown') this.bounds = this.canvas.getBoundingClientRect();
      const rect = this.bounds;
      const u = (e.clientX - rect.left - this.mx) / this.s;
      const v = (e.clientY - rect.top - this.my) / this.s;
      return this.rot ? {x: W / 2 + v, y: this.h / 2 - u} : {x: W / 2 + u, y: this.h / 2 + v};
    }
    begin() {
      const g = this.g;
      g.setTransform(1, 0, 0, 1, 0, 0);
      g.fillStyle = ink;
      g.fillRect(0, 0, this.canvas.width, this.canvas.height);
      g.setTransform(this.scaleX, 0, 0, this.scaleY, 0, 0);
      g.translate(this.mx, this.my);
      if (this.rot) g.rotate(pi / 2);
      g.scale(this.s, this.s);
      g.translate(-W / 2, -this.h / 2);
      g.fillStyle = g.strokeStyle = white;
      g.lineCap = 'butt';
      g.lineWidth = Math.max(1.3 / this.s, 1.95);
      return g;
    }
    driftFrame(drift) {
      const g = this.begin();
      drift.field.draw(g);
      if (drift.music) KinSilk.music(g, drift);
    }
    // Leave table space so the same spark can land on a chapter mark
    // above the board or beside the title on a landscape phone.
    collect(g, stage, arrivals, since) {
      const dest = this.header.querySelector('#sequence .current');
      if (!dest) return;
      let box = dest.getBoundingClientRect();
      if (!box.width) box = this.footer.querySelector('#earned').getBoundingClientRect();
      if (!box.width) return;
      const bounds = this.canvas.getBoundingClientRect();
      const endX = box.left + box.width * 0.5 - bounds.left;
      const endY = box.top + box.height * 0.5 - bounds.top;
      const matrix = g.getTransform();
      g.save();
      g.setTransform(this.scaleX, 0, 0, this.scaleY, 0, 0);
      g.fillStyle = g.strokeStyle = white;
      const time = (since - 0.21) / 0.56;
      for (const [index, goal] of stage.goals.entries()) {
        if (!arrivals[index]) continue;
        const x = (matrix.a * goal.x + matrix.c * goal.y + matrix.e) / this.scaleX;
        const y = (matrix.b * goal.x + matrix.d * goal.y + matrix.f) / this.scaleY;
        const distance = Math.hypot(endX - x, endY - y);
        const bow = Math.min(66, 0.26 * distance) * (index ? -1 : 1);
        for (let i = 9; i >= 0; i--) {
          const f = time - i * 0.021;
          if (f < 0 || f >= 1) continue;
          const t = f * f * (3 - 2 * f);
          const bump = 4 * bow * t * (1 - t);
          const u = mix(x, endX, t) + (this.rot ? 0 : bump);
          const v = mix(y, endY, t) - (this.rot ? bump : 0);
          g.globalAlpha = 1;
          if (i === 0) {
            glow(g, u, v, 20, 0.26);
            spark(g, u, v, mix(this.s * 13, 5.5, t));
          } else {
            g.globalAlpha = (1 - i / 10) * 0.72;
            ring(g, u, v, 2.45 - i * 0.21, true);
          }
        }
      }
      if (time >= 1) pulse(g, endX, endY, 5, 23, (since - 0.77) / 0.28);
      g.restore();
    }
    // Pads and inactive relay drops contribute to the same scalar field as
    // the traveler. Cache the static sum until a transfer changes the table.
    surface(stage, removed, bodies) {
      if (this.stage !== stage) {
        this.fixedMask = 0;
        for (const o of stage.objects) if (o.type === 'pad' || o.type === 'relay') this.fixedMask |= o.bit;
      }
      removed &= this.fixedMask;
      if (this.stage !== stage || this.mask !== removed) {
        this.mask = removed;
        this.stage = stage;
        this.fixed = stage.objects.filter((o) => o.bit & this.fixedMask && !(o.bit & removed));
        this.fluid.sample(this.fixed);
        this.base.set(this.fluid.values);
      }
      this.fluid.sample(bodies, this.base, this.fixed);
      this.fluid.trace();
      const g = this.g;
      g.strokeStyle = white;
      g.lineCap = 'round';
      g.lineWidth = Math.max(1.3 / this.s, 1.84);
      this.fluid.draw(g);
    }
    paint(state) {
      const {stage, time, mode, since, quiet, aim, guide, previous} = state;
      const shot = drawing(state.shot);
      const g = this.begin();
      const clock = quiet ? 0.18 : state.clock;
      const win = mode === 'win',
        miss = mode === 'miss',
        edit = mode === 'edit';
      const elapsed =
        time +
        (win || miss || mode === 'woven' || (mode === 'replay' && time === shot.time)
          ? since
          : mode === 'demo'
            ? state.finishAge || 0
            : 0);
      frame(g, this.s, edit, !!(aim || guide));
      g.save();
      g.beginPath();
      g.rect(0, 0, W, H);
      g.clip();
      let removed = 0,
        sounded = false,
        taken = false,
        joined = false;
      const last = [],
        arrivals = [],
        contacts = [];
      let flexible = 0;
      if (shot)
        for (const e of shot.events) {
          if (e.t > time) break;
          if (e.kind === 'spark') taken = true;
          else if (e.target >= 0) arrivals[e.target] = e;
          else if (e.kind !== 'flow') last[e.id] = e;
          if (e.kind === 'join') joined = true;
          if (e.kind === 'thread') {
            sounded = true;
            contacts[e.i] = {e, age: elapsed - e.t};
          }
          removed = e.removed;
          const age = elapsed - e.t;
          if (!quiet && age < 0.32 && (e.kind === 'rail' || e.kind === 'pad')) {
            const k = 1.31 * Math.sin(38 * age) * Math.exp(-10 * age) * (1 - (age / 0.32) ** 2);
            const part = (contacts[e.i] = {e, k});
            if (e.kind === 'pad') {
              const o = stage.objects[e.i];
              flexible |= o.bit;
              part.body = {x: o.x, y: o.y, r: o.r, dx: e.nx, dy: e.ny, stretch: 1 - 0.17 * k};
            }
          }
        }
      if (stage.trace || stage.threaded || state.kind === 'dawn') KinSilk.shade(g, state, clock);
      if (stage.trace) KinSilk.drawing(g, state);
      for (const o of stage.flows) current(g, o, clock, false);
      if (
        !shot &&
        previous &&
        !guide &&
        (state.aimStyle !== 'off' || state.adjust !== undefined || state.kind === 'practice')
      ) {
        const color = state.adjust !== undefined ? '#949494' : aim ? '#535353' : '#727272';
        trail(g, drawing(previous), 0, previous.time, 8.9, 1.24, color);
        // A recalled shot can still contain events beyond the recall time.
        const bank = previous.events.find((e) => e.kind === 'wall' && e.t <= previous.time);
        if (bank) KinInk.bankMark(g, bank, color);
      }
      if (shot && state.rival) KinInk.ghost(g, drawing(state.rival.shot), stage, elapsed, quiet);
      if (shot && !quiet) wake(g, shot, elapsed, state.trail || 0);
      if (stage.gravity) gravity(g, clock, Math.sign(stage.gravity));
      const split = stage.split && stage.objects.find((o) => o.type === 'fork' && !(o.bit & removed));
      const direction = split ? facing(stage, split, aim || guide, state.shot, time) : -pi / 2;
      const pull = intake(shot, time);
      const merge = pull?.split ? pull.k : 0;
      if (split && merge) contacts[split.i] = {merge};
      pieces(g, stage, removed, time, clock, false, direction, contacts);
      if (stage.threaded)
        for (const o of stage.objects) {
          if (o.type !== 'thread') continue;
          const contact = contacts[o.i];
          const sign = contact ? Math.sign(o.dx * contact.e.ny - o.dy * contact.e.nx) : 1;
          KinSilk.string(
            g,
            o,
            clock,
            quiet
              ? 1
              : (contact?.age ?? (state.pluck?.i === o.i ? state.clock - state.pluck.t : state.clock)),
            sign
          );
        }
      for (let i = 0; i < stage.goals.length; i++) {
        const socket = stage.goals[i],
          arrival = arrivals[i];
        if (state.kind === 'dawn') continue;
        if (stage.trace)
          KinSilk.aperture(g, socket, clock, shot ? position(shot, time) : stage.start, arrival);
        else if (stage.threaded && !sounded) {
          g.save();
          g.setLineDash([11, 5.34]);
          g.lineWidth = 3.3;
          g.strokeStyle = '#d9d9d9';
          g.lineDashOffset = -clock * 4;
          ring(g, socket.x, socket.y, 26);
          g.restore();
        } else goal(g, socket, clock, !!arrival, false, stage.join && !joined);
        if (arrival) {
          const age = elapsed - arrival.t;
          const t = quiet ? 1 : ease(age / 0.21);
          if (taken && win && (!state.celebrate || quiet || since < 0.21)) {
            spark(g, socket.x, socket.y, 13 * t);
          } else ring(g, socket.x, socket.y, 7.4 * t, true);
        }
      }
      if (stage.spark && !taken) {
        const m = stage.spark;
        const w = Math.sin(clock * 3.5);
        if (!quiet) glow(g, m.x, m.y, 26, 0.14 + 0.045 * w);
        g.fillStyle = state.score === 2 ? '#c5c5c5' : white;
        spark(g, m.x, m.y, 10.5 + 0.92 * w);
        if (!quiet) {
          g.globalAlpha = 0.66 + 0.21 * w;
          spark(g, m.x + 9, m.y - 9, 1.85 + 0.41 * w);
          spark(g, m.x - 9, m.y + 7, 1.6 - 0.51 * w);
          g.globalAlpha = 1;
        }
        g.fillStyle = white;
      }
      if (guide) aimLine(g, guide, stage, clock, true, false);
      if (aim && aim !== guide) {
        if (state.aimStyle === 'long') aimLine(g, aim.path, stage, clock, false, state.precision);
        else KinInk.heading(g, aim, stage, state.precision);
      }
      if (state.intro && !shot && !aim && !guide && !previous)
        opening(g, stage.start, clock, state.control === 'pull');
      const bodies = [],
        dots = [];
      if (flexible) for (const contact of contacts) if (contact?.body) bodies.push(contact.body);
      if (split) bodies.push(...forkCores(split, clock, direction, merge));
      travelers(state, shot, clock, elapsed, taken, last, bodies, dots, pull);
      this.surface(stage, removed | flexible, bodies);
      g.fillStyle = white;
      for (const o of dots) {
        if (!quiet) glow(g, o.x, o.y, o.r * 3.8, 0.17);
        ring(g, o.x, o.y, o.r, true);
        if (o.shadow) {
          g.fillStyle = ink;
          ring(g, o.x + o.r * 0.45, o.y - o.r * 0.23, o.r * 0.81, true);
          g.fillStyle = white;
        }
      }
      if (!quiet && shot) {
        for (const e of shot.events) {
          if (e.t > time) break;
          const age = elapsed - e.t;
          if (age < 0.61) impact(g, e, stage, age);
        }
        if (miss) {
          const p = shot.events.at(-1);
          if (shot.status === 'thorn') scatter(g, p.x, p.y, since / 0.34, 48, 11);
          if (shot.status === 'spent')
            for (const tr of shot.tracks) {
              if (tr.end < time) continue;
              const q = position(shot, time, tr.id);
              pulse(g, q.x, q.y, q.r, 2 * q.r, since / 0.3);
            }
        }
      }
      if (!quiet && (win || (state.arrival && mode === 'ready' && !aim && since < 0.24))) {
        g.globalAlpha = win ? clamp((since - state.hold + 0.15) / 0.15, 0, 1) : 1 - ease(since / 0.24);
        g.fillStyle = ink;
        g.fillRect(1, 1, W - 2, H - 2);
      }
      g.restore();
      if (state.seam || state.kind === 'visit' || state.kind === 'dawn') KinSilk.edge(g, state);
      if (win && state.celebrate && !quiet && since >= 0.21 && since < 1.055)
        this.collect(g, stage, arrivals, since);
    }
  }
  return View;
})();

/* A small monochrome sign system. The chapter marks echo the materials
   on the table. All icons are inline, even in a file opened offline. */
const KinArt = (() => {
  'use strict';
  const solid = 'fill="currentColor" stroke="none"';
  const paths = {
    atlas:
      '<g ' +
      solid +
      '><circle cx="5" cy="5" r="2.6"/><circle cx="19" cy="5" r="2.6"/><circle cx="5" cy="19" r="2.6"/><circle cx="19" cy="19" r="2.6"/></g><path d="M12 9v6M9 12h6"/>',
    bell: 'M5 16h14l-2-3V9a5 5 0 0 0-10 0v4zM10 19a2.2 2.2 0 0 0 4 0M12 3V2',
    daily: '<path d="M3 15h18M6 19h12M5 15a7 7 0 0 1 14 0M12 2v2M3.5 6.5 5 8m15.5-1.5L19 8"/>',
    studio: '<path d="m6 16-1 4 4-1 12-12-3-3zM14.5 7.5l3 3M3 6h6M6 3v6"/>',
    drift:
      '<path d="M12 12 9.8 9.4C6.8 5.5 2 7.1 2 12s4.8 6.5 7.8 2.6l4.4-5.2C17.2 5.5 22 7.1 22 12s-4.8 6.5-7.8 2.6Z"/>',
    collection: '<path d="M4 12v6l8 4 8-4v-6M2 7l10 5 10-5L12 2ZM12 12v10"/>',
    back: 'M15 5l-7 7 7 7',
    next: 'M9 5l7 7-7 7',
    close: 'M5 5l14 14M19 5 5 19',
    play:
      '<path ' + solid + ' d="M6 3.7a1 1 0 0 1 1.5-.8L21 11.2a1 1 0 0 1 0 1.6L7.5 21a1 1 0 0 1-1.5-.85Z"/>',
    pause: '<path stroke-width="4.5" d="M7 5v14M17 5v14"/>',
    watch: '<circle cx="12" cy="12" r="9.3"/><path ' + solid + ' d="M9.6 7.2v9.6l7.1-4.8z"/>',
    again: 'M4 3v6h6M4.3 8.7a8.5 8.5 0 1 1-.15 6.15',
    hint: '<circle cx="12" cy="12" r="9.35"/><path d="M9.25 9a2.84 2.84 0 0 1 5.64.1c0 2.1-2.89 2.1-2.89 4.37M12 16.7v.1"/>',
    spark: '<path ' + solid + ' d="m12 .4 3.2 8.4L23.6 12l-8.4 3.2-3.2 8.4-3.2-8.4L.4 12l8.4-3.2Z"/>',
    ring: '<circle cx="12" cy="12" r="8.4" stroke-width="2.8"/>',
    lock: '<path d="M7.2 10V7a4.8 4.8 0 1 1 9.6 0v3M12 14v2.5"/><rect x="4" y="10" width="16" height="11" rx="2.5"/>',
    check: 'M4 12l5 5L20 6',
    plus: 'M4 12h16M12 4v16',
    minus: 'M4 12h16',
    share: 'M12 3v12M7.5 7.5 12 3l4.5 4.5M5 10H3v11h18V10h-2',
    import: 'M12 2v13M7.5 10.5 12 15l4.5-4.5M4 15v6h16v-6',
    trash: 'M4 6h16M9 6V3h6v3M6 7l1 14h10l1-14M10 10l.5 7M14 10l-.5 7',
    undo: 'M3 9h10a6 6 0 1 1 0 12H8M8 4 3 9l5 5',
    redo: 'M21 9H11a6 6 0 0 0 0 12h5M16 4l5 5-5 5',
    options:
      '<circle cx="8" cy="7" r="3"/><circle cx="16" cy="17" r="3"/><path d="M2 7h3m6 0h11M2 17h11m6 0h3"/>',
    rotate: 'M20 3v6h-6m5.7-.5A8.4 8.4 0 1 0 20 16',
    copy: '<rect x="8" y="8" width="13" height="13" rx="2"/><path d="M15 5V3H3v12h2"/>',
    race: '<circle cx="15" cy="12" r="6.6"/><path d="M2 9h3m-1 3h2m-5 3h4"/>',
    practice: '<path d="m5 14 6-8 8 12M14 18h5v-5"/><circle cx="4" cy="18" r="2.4"/>',
    transfer: 'M3 8h17m-5-5 5 5-5 5M21 16H4m5 5-5-5 5-5',
    tool: '<circle cx="12" cy="12" r="8.2"/><path d="M8 12h8M12 8v8"/>',
    gravity: 'M12 3v16m-6-6 6 6 6-6M4 3H2m18 0h2',
  };
  function icon(name) {
    const art = paths[name] || paths.spark;
    return (
      '<svg viewBox="0 0 24 24" aria-hidden="true">' +
      (art[0] === '<' ? art : '<path d="' + art + '"/>') +
      '</svg>'
    );
  }
  const C = (x, y, r, fill = false) =>
    '<circle cx="' + x + '" cy="' + y + '" r="' + r + '"' + (fill ? ' ' + solid : '') + '/>';
  const L = (d, fill = false) => '<path d="' + d + '"' + (fill ? ' ' + solid : '') + '/>';
  const star = (x, y, r) =>
    '<g transform="translate(' +
    x +
    ' ' +
    y +
    ') scale(' +
    r / 10 +
    ')">' +
    L('M0-10 3-3 10 0 3 3 0 10-3 3-10 0-3-3Z', true) +
    '</g>';
  const ball = (x, y) =>
    '<g transform="translate(' +
    x +
    ' ' +
    y +
    ')">' +
    L('M-12-4-9-7V-9L-6-12H-2L0-14H5L9-10H11L14-7V-1L15 0V6L11 10H8L6 12H-6L-10 8H-12L-14 6V-3Z') +
    C(0, 0, 4.3, true) +
    '</g>';
  const plate = (x1, y1, x2, y2, weight = 6) =>
    '<path d="M' + [x1, y1].join(' ') + 'L' + [x2, y2].join(' ') + '" stroke-width="' + weight + '"/>';
  const dashed = (d) => '<path d="' + d + '" stroke-dasharray=".1 7" stroke-width="3.4"/>';
  const diamond = (x, y, n) =>
    L('M' + [x, y - n].join(' ') + 'l' + [n, n, -n, n, -n, -n, n, -n].join(' '), true);
  const swirl = Array.from(
    {length: 3},
    (_, i) =>
      '<g transform="rotate(' +
      i * 120 +
      ' 40 36)">' +
      Array.from({length: 8}, (_, j) =>
        C(
          40 + (18 + j * 1.6) * Math.cos(j * 0.217),
          36 + (18 + j * 1.6) * Math.sin(j * 0.217),
          2.5 - j * 0.19,
          true
        )
      ).join('') +
      '</g>'
  ).join('');
  const chapters = [
    ball(22, 51) + dashed('M30 36Q35 20 43 21') + star(54, 17, 11) + C(58, 47, 11),
    diamond(40, 19, 13) + L('M13 43h7m9 0h5m12 0h5m9 0h7M13 36v14m54-14v14M29 60h22'),
    L('M9 44 19 34l10 10m1 0 10-10 10 10m1 0 10-10 10 10M8 53H72') + C(40, 15, 7, true),
    plate(10, 37, 28, 37) +
      plate(52, 37, 70, 37) +
      C(40, 12, 8, true) +
      L('M20 12l5 5-5 5M60 12l-5 5 5 5') +
      C(40, 54, 4, true),
    L('M7 22h43c14 0 11-17 0-11M16 35h45c14 0 12 22-2 20-8-1-8-8-8-8M8 49h27') + C(19, 60, 3, true),
    ball(21, 43) + ball(59, 43) + dashed('M21 21V9M59 21V9'),
    C(40, 55, 10) + L('M40 45V33L17 14m23 19L63 14') + C(17, 14, 6, true) + C(63, 14, 6, true),
    C(40, 13, 10) + L('M40 30 16 51M40 30 64 51') + C(16, 51, 7) + C(64, 51, 7) + star(40, 35, 7),
    L('M49 8A28 28 0 1 0 67 46Q28 52 49 8Z', true) + star(60, 23, 11) + star(72, 9, 3.5),
    plate(12, 32, 40, 6) + dashed('M18 61V44L54 12') + C(60, 32, 11),
    C(36, 37, 22) +
      [0, 1, 2, 3, 4, 5]
        .map((i) => {
          const x = -15 + i * 6;
          return (
            '<g transform="translate(36 37)rotate(44)">' +
            L('M' + x + ' -' + Math.sqrt(370 - x * x) + 'V' + Math.sqrt(370 - x * x)) +
            '</g>'
          );
        })
        .join('') +
      C(63, 12, 6, true),
    L('M9 55 21 41M28 34 41 20M48 13 55 6M17 61 29 47M36 40 49 26M56 19 63 12') + star(57, 50, 10),
    C(40, 36, 10) + swirl,
    L('M8 16a14 14 0 0 1 24 10M34 29A14 14 0 0 1 9 22M47 43a14 14 0 0 1 25 5M72 53a14 14 0 0 1-25-5') +
      C(21, 22, 3, true) +
      C(59, 48, 3, true),
    ball(18, 36) + L('M41 29l7 7-7 7') + C(65, 36, 12) + C(65, 36, 4),
    plate(20, 56, 60, 16) +
      C(40, 36, 6) +
      L('M28 10a29 29 0 0 0-16 24l-4-8m4 8 7-6M52 62a29 29 0 0 0 16-24l4 7m-4-7-7 6'),
    star(35, 35, 25) + star(61, 15, 9) + star(64, 52, 5),
    dashed('M6 53Q37-28 72 53') + C(9, 50, 6, true) + C(68, 53, 10) + L('M34 37l6 6 6-6M34 49l6 6 6-6'),
  ];
  function emblem(n) {
    return (
      '<svg viewBox="0 0 80 72" class="emblem" stroke-width="2.5" aria-hidden="true">' +
      chapters[n] +
      '</svg>'
    );
  }
  return {icon, emblem};
})();

/* Buttons, accessible sheets and copyable offline text. All user-supplied
 * names and codes enter the document as text. Only built-in art is markup. */
const KinUI = (() => {
  'use strict';
  const {icon} = KinArt;
  const $ = (id) => document.getElementById(id);
  function el(tag, kind = '', text = '') {
    const o = document.createElement(tag);
    if (kind) o.className = kind;
    if (text !== '') o.textContent = text;
    return o;
  }
  function art(name) {
    const wrapper = el('span', 'i');
    wrapper.innerHTML = icon(name);
    return wrapper;
  }
  function button(label, image, click, kind = '', text = false) {
    const b = el('button', kind);
    b.type = 'button';
    b.setAttribute('aria-label', label);
    if (image) b.append(art(image));
    if (text || !image) b.append(el('span', 'label', label));
    if (click) b.addEventListener('click', click);
    return b;
  }
  const row = (kind, ...items) => {
    const r = el('div', kind);
    r.append(...items);
    return r;
  };
  let clearToast;
  function toast(line) {
    const p = $('toast');
    p.textContent = line;
    p.hidden = false;
    clearTimeout(clearToast);
    clearToast = setTimeout(() => (p.hidden = true), 2400);
  }
  const shade = $('shade'),
    panel = $('panel');
  let after = null,
    oldFocus = null;
  // The software keyboard can cover part of a fixed-height WKWebView
  // without resizing its layout viewport. Keep the form in the visible part.
  function fitKeyboard() {
    const v = window.visualViewport;
    const keyboard =
      !!v &&
      !shade.hidden &&
      panel.querySelector('.entry:not([readonly])') &&
      v.scale < 1.08 &&
      window.innerHeight - v.height > 88;
    shade.classList.toggle('typing', !!keyboard);
    shade.style.top = keyboard ? v.offsetTop + 'px' : '';
    shade.style.bottom = keyboard ? Math.max(0, window.innerHeight - v.height - v.offsetTop) + 'px' : '';
  }
  window.visualViewport?.addEventListener('resize', fitKeyboard);
  window.visualViewport?.addEventListener('scroll', fitKeyboard);
  function close() {
    if (shade.hidden) return;
    const done = after;
    after = null;
    shade.hidden = true;
    fitKeyboard();
    for (const node of $('kin').children) node.inert = false;
    panel.replaceChildren();
    if (oldFocus?.isConnected) oldFocus.focus({preventScroll: true});
    oldFocus = null;
    done?.();
  }
  function modal(title, onclose) {
    if (shade.hidden) oldFocus = document.activeElement;
    after = onclose;
    shade.hidden = false;
    for (const node of $('kin').children) if (node !== shade && node !== $('toast')) node.inert = true;
    const h = el('h2', '', title);
    h.id = 'panel-title';
    const x = button('Close', 'close', close);
    panel.replaceChildren(row('panel-head', h, x));
    panel.scrollTop = 0;
    x.focus({preventScroll: true});
    return panel;
  }
  function form(title, options) {
    const {body, action, run, type, value, placeholder, close: cancel} = options;
    const node = modal(title, cancel);
    if (body) node.append(el('p', 'description', body));
    const error = el('p', 'form-error');
    error.setAttribute('role', 'alert');
    let input;
    const submit = () => {
      try {
        const next = run?.(input?.value);
        close();
        if (typeof next === 'function') next();
      } catch (e) {
        error.textContent = e.message || 'Try again.';
      }
    };
    if (type) {
      input = el(type === 'text' ? 'input' : 'textarea', 'entry');
      input.value = value || '';
      input.placeholder = placeholder || '';
      input.setAttribute('aria-label', title);
      input.spellcheck = false;
      input.maxLength = options.maxLength ?? (type === 'text' ? 32 : 6000);
      input.autocomplete = 'off';
      input.autocapitalize = type === 'text' ? 'sentences' : 'off';
      input.addEventListener('keydown', (e) => {
        if (e.key === 'Enter' && type === 'text' && !e.isComposing) {
          e.preventDefault();
          submit();
        }
      });
      node.append(input);
      input.focus();
      input.select();
    }
    node.append(error, button(action, null, submit, 'solid wide'));
    fitKeyboard();
  }
  function exportText(title, text, info) {
    const p = modal(title);
    if (info) p.append(el('p', 'description', info));
    const field = el('textarea', 'entry output');
    field.value = text;
    field.readOnly = true;
    field.setAttribute('aria-label', title);
    field.addEventListener('click', () => field.select());
    const copy = button(
      'Copy',
      'copy',
      async () => {
        let ok = false;
        try {
          await navigator.clipboard.writeText(text);
          ok = true;
        } catch {
          field.focus();
          field.select();
          try {
            ok = document.execCommand('copy');
          } catch {}
        }
        if (!p.contains(field)) return;
        if (ok) {
          copy.replaceChildren(art('check'), el('span', '', 'Copied'));
        } else {
          field.focus();
          field.select();
          toast('Select the code and choose Copy.');
        }
      },
      'solid',
      true
    );
    const actions = row('group', copy);
    const device = window.webkit?.messageHandlers?.kinShare ?? window.kinShare;
    if (device || navigator.share)
      actions.append(
        button(
          'Share',
          'share',
          () => {
            if (device) {
              device.postMessage(text);
              return;
            }
            navigator.share({text}).catch((e) => {
              if (e.name !== 'AbortError') toast('Use Copy to share instead.');
            });
          },
          'soft',
          true
        )
      );
    p.append(field, actions);
  }
  function listen(b, label, image, callback) {
    $(b).setAttribute('aria-label', label);
    $(b).innerHTML = icon(image);
    $(b).onclick = callback;
  }
  shade.addEventListener('click', (e) => {
    if (e.target === shade) close();
  });
  window.addEventListener(
    'keydown',
    (e) => {
      if (shade.hidden) return;
      if (e.key === 'Escape') {
        e.preventDefault();
        close();
      } else if (e.key === 'Tab') {
        const nodes = panel.querySelectorAll('button:not(:disabled),input,textarea,a[href]');
        const first = nodes[0],
          last = nodes[nodes.length - 1];
        if (e.shiftKey && document.activeElement === first) {
          e.preventDefault();
          last.focus();
        } else if (!e.shiftKey && document.activeElement === last) {
          e.preventDefault();
          first.focus();
        }
      }
      e.stopImmediatePropagation();
    },
    true
  );
  return {$, el, art, button, row, toast, modal, close, form, exportText, listen};
})();

const KinSampler = {"levels":[{"chapter":"Prelude","name":"Bloom","start":[180,477],"goal":[180,60],"spark":[180,138],"angle":-90,"pieces":[["fork",180,344,47],["rail",42,176,42,292],["rail",318,176,318,292],["pad",180,234,45]]},{"chapter":"Prelude","name":"Side pocket","start":[72,451],"goal":[96,84],"spark":[260,201],"angle":-35.74,"pieces":[["rail",8,270,185,270],["pad",259,429,39]]},{"chapter":"Prelude","name":"Open sesame","start":[177,456],"goal":[300,106],"spark":[240,106],"angle":-105.6,"pieces":[["key",135,304],["gate",181,14,181,237],["rail",94.4,41.1,20.6,138.3],["pad",276,348,51]]}],"links":[]};
/* Public edition. Only the three opening layouts go into this bundle.
   The field, controller, shot simulation, art and audio are shared with
   the phone game. Save data is scoped to this sampler. */
(() => {
  'use strict';
  const {$, button, art, listen, modal, close, row, el} = KinUI;
  const {simulate, course, preview, rad} = KinMotion;
  const {levels, links} = KinSampler;
  const root = $('kin'),
    water = $('water');
  const view = new KinView(water, $('top'), $('bottom'));
  const reduced = matchMedia('(prefers-reduced-motion: reduce)');
  const key = 'kin-sample-1';
  let raw;
  try {
    raw = JSON.parse(localStorage.getItem(key));
  } catch {}
  const scores = levels.map((_, i) => ([1, 2].includes(raw?.score?.[i]) ? raw.score[i] : 0));
  const prefs = {
    sound: raw?.sound !== false,
    control: raw?.control === 'swipe' ? 'swipe' : 'pull',
    score: scores,
  };
  const voice = new KinVoice(prefs.sound);
  const reached = (i) =>
    Number.isInteger(i) && i >= 0 && i < levels.length && scores.slice(0, i).every(Boolean);
  let state,
    pointer,
    prev = null,
    frameID = null,
    lastDraw = 0,
    dirty = true;
  const pad = (i) => ('0' + (i + 1)).slice(-2);
  const active = () => $('shade').hidden && root.dataset.opening !== 'true' && !document.hidden;
  function save() {
    try {
      localStorage.setItem(key, JSON.stringify(prefs));
    } catch {}
  }
  function soundLabel() {
    $('sound').setAttribute('aria-pressed', voice.enabled);
    $('sound').setAttribute('aria-label', voice.enabled ? 'Mute sound' : 'Enable sound');
  }
  function toggleSound() {
    prefs.sound = voice.enabled = !voice.enabled;
    voice.wake();
    voice.update();
    if (voice.enabled) voice.play('relay', 0);
    save();
    soundLabel();
  }
  function schedule() {
    if (active() && frameID === null) frameID = requestAnimationFrame(frame);
  }
  function repaint() {
    dirty = true;
    schedule();
  }
  function cue() {
    const {mode, idx, aim, guide, precision, misses} = state;
    $('hint').setAttribute('aria-pressed', !!guide);
    $('hint').setAttribute('aria-label', guide ? 'Hide hint' : 'Show hint');
    $('hint').setAttribute('aria-disabled', mode !== 'ready');
    const learned = scores.every(Boolean);
    let text = '';
    if (mode === 'win') text = state.shot.spark ? 'Spark collected' : 'In the ring';
    else if (mode === 'miss' && !learned) text = 'Try another angle.';
    else if (mode === 'ready') {
      if (guide)
        text = guide === aim
          ? 'On target. Release to shoot.'
          : prefs.control === 'pull'
            ? 'Pull away from the dotted path.'
            : 'Swipe along the dotted path.';
      else if (learned) text = aim && precision ? 'Fine aim' : '';
      else if (aim) text = precision ? 'Fine aim. Release to shoot.' : 'Release to shoot.';
      else if (misses >= 2) text = 'Tap ? to see a route.';
      else if (idx === 0) text = KinPull.hint(view.rot, prefs.control === 'pull');
      else text = idx === 1 ? 'Bank off the edge. Catch the spark.' : 'The diamond opens the gate.';
    }
    if ($('cue').textContent !== text) $('cue').textContent = text;
  }
  function label() {
    const {idx} = state;
    $('level').textContent = pad(idx);
    $('title').textContent = levels[idx].name;
    $('earned').hidden = scores[idx] !== 2;
    $('count').setAttribute('aria-label', 'Level ' + pad(idx) + ', ' + levels[idx].name + '. Choose a level');
    water.setAttribute(
      'aria-label',
      (prefs.control === 'pull'
        ? 'Pull back anywhere, then release to shoot in the opposite direction.'
        : 'Swipe in the direction of your shot.') + ' Reach the ring. Use arrows to aim and Space to shoot.'
    );
    const dots = levels.map((_, i) => {
      const dot = el('span', ['', 'clear', 'perfect'][scores[i]] + (idx === i ? ' current' : ''));
      if (scores[i] === 2) dot.append(art('spark'));
      return dot;
    });
    $('sequence').replaceChildren(...dots);
    cue();
  }
  function clear() {
    voice.relax();
    pointer = null;
    if (state) {
      state.aim = null;
      state.stretch = 0;
      state.precision = false;
      cue();
      repaint();
    }
  }
  function mode(name) {
    root.dataset.mode = state.mode = name;
    state.since = 0;
    cue();
    repaint();
  }
  function start(idx, arrival = false) {
    if (!reached(idx)) return;
    clear();
    close();
    prefs.idx = idx;
    save();
    state = {
      idx,
      stage: course(levels[idx]),
      mode: 'ready',
      control: prefs.control,
      kind: 'book',
      aimStyle: 'short',
      intro: idx === 0 && !scores.every(Boolean),
      quiet: reduced.matches,
      clock: 0,
      since: 0,
      time: 0,
      score: scores[idx],
      misses: 0,
      stretch: 0,
      arrival,
    };
    root.dataset.award = '';
    prev = null;
    label();
    mode('ready');
    view.resize(false);
  }
  function retry(keep = true) {
    if (state.mode === 'win' || !keep) {
      start(state.idx);
      return;
    }
    state.previous = state.shot ? {...state.shot, time: state.time} : state.previous;
    state.time = 0;
    state.recoil = 0;
    state.shot = null;
    state.misses++;
    mode('ready');
  }
  function hint() {
    if (state.mode !== 'ready') return;
    clear();
    state.guide = state.guide ? null : simulate(state.stage, state.stage.hint);
    cue();
    repaint();
  }
  function pick(raw) {
    const angle = KinPull.assisted(state, raw);
    if (state.aim?.angle === angle) return;
    state.aim = state.guide?.angle === angle ? state.guide : {angle};
    state.cueDirty = true;
    repaint();
  }
  function shoot() {
    if (!state.aim || state.mode !== 'ready') return;
    voice.relax();
    state.shot = state.aim === state.guide ? state.guide : simulate(state.stage, state.aim.angle);
    state.aim = state.guide = state.previous = null;
    state.precision = false;
    state.recoil = state.stretch;
    state.stretch = 0;
    state.time = state.hit = 0;
    voice.play('launch', state.idx);
    mode('flight');
  }
  function aim(e, lift = false) {
    if (e.pointerId !== pointer?.id) return;
    const q = view.at(e);
    if (pointer.recall) {
      if (Math.hypot(q.x - pointer.x, q.y - pointer.y) * view.s < 10) return;
      retry();
      pointer.recall = false;
    }
    const angle = KinPull.read(state, pointer, q, view.s, lift);
    if (angle === undefined) return;
    if (angle === null) {
      state.precision = false;
      state.aim = null;
      voice.relax();
      cue();
    } else pick(angle);
    repaint();
  }
  function finish() {
    const {idx, shot} = state;
    if (shot.status !== 'goal') {
      mode('miss');
      return;
    }
    state.score = scores[idx] = Math.max(scores[idx], shot.spark ? 2 : 1);
    prefs.idx = Math.min(idx + 1, levels.length - 1);
    save();
    state.celebrate = shot.spark && !state.quiet;
    state.hold = state.quiet ? 0.75 : 1.36;
    root.dataset.award = state.celebrate ? 'rising' : '';
    label();
    mode('win');
  }
  function advance() {
    if (state.idx + 1 < levels.length) start(state.idx + 1, true);
    else {
      start(state.idx);
      menu(true);
    }
  }
  function frame(now) {
    frameID = null;
    if (!active()) {
      prev = null;
      return;
    }
    const dt = prev === null ? 0 : Math.min(0.084, Math.max(0, (now - prev) / 1000));
    prev = now;
    state.since += dt;
    state.clock += dt;
    if (state.mode === 'ready') {
      if (pointer && state.aim && !state.guide && !state.precision && state.clock - pointer.mark > 0.36) {
        state.precision = true;
        pointer.origin = pointer.raw;
        pointer.anchor = state.aim.angle;
        state.cueDirty = true;
        voice.tick();
        dirty = true;
      }
      if (state.cueDirty) {
        cue();
        state.cueDirty = false;
      }
      if (state.aim && state.aim !== state.guide && !state.aim.path)
        state.aim.path = preview(state.stage, state.aim.angle, 'short');
      if (state.stretch) voice.wind(state.stretch);
    } else if (state.mode === 'flight') {
      const {shot} = state;
      state.time = Math.min(shot.time, state.time + dt);
      while (state.hit < shot.events.length && shot.events[state.hit].t <= state.time) {
        const hit = shot.events[state.hit++];
        voice.play(hit.kind, state.idx, state.hit - 1, hit.x);
      }
      if (state.time >= shot.time) {
        pointer = null;
        finish();
      }
    } else if (state.mode === 'miss' && state.since > (state.quiet ? 0.12 : 0.31)) retry();
    else if (state.mode === 'win') {
      if (state.celebrate && state.since > 0.77) root.dataset.award = 'spark';
      if (state.since > state.hold) {
        advance();
        return;
      }
    }
    const playing = state.mode !== 'ready';
    if (dirty || playing || state.aim || now - lastDraw > 1000 / 30) {
      view.paint(state);
      lastDraw = now;
      dirty = false;
    }
    if (!reduced.matches || playing || (pointer && state.aim && !state.precision && !state.guide)) schedule();
    else prev = null;
  }
  function opening() {
    close();
    clear();
    KinArrival.begin(root, {
      voice,
      toggleSound,
      onBegin: resize,
      returning: scores.some(Boolean),
      marks: scores,
    });
  }
  function menu(won = false) {
    clear();
    prev = null;
    $('menu').setAttribute('aria-expanded', 'true');
    const panel = modal(won ? 'Three rings filled' : 'Kin', () => {
      $('menu').setAttribute('aria-expanded', 'false');
      resize();
    });
    const count = scores.filter((s) => s === 2).length;
    const copy = won
      ? count === 3
        ? 'All three sparks. A perfect flight.'
        : count + ' of 3 sparks. Revisit a puzzle to catch its spark.'
      : prefs.control === 'pull'
        ? 'Pull back anywhere. Hold for finer aim. Release to shoot in the opposite direction.'
        : 'Swipe in the direction you want to shoot. Hold for finer aim, then release.';
    panel.append(el('p', 'description', copy));
    const list = el('div', 'sample-list');
    for (const [i, layout] of levels.entries()) {
      if (!reached(i)) continue;
      const tile = button('Level ' + pad(i) + ', ' + layout.name, null, () => start(i), 'sample-tile');
      tile.replaceChildren(
        el('span', 'sample-number', pad(i)),
        el('span', '', layout.name),
        art(scores[i] === 2 ? 'spark' : 'ring')
      );
      tile.setAttribute('aria-current', state.idx === i ? 'step' : 'false');
      list.append(tile);
    }
    panel.append(list);
    if (won) panel.append(button('Play again', null, () => start(0), 'solid wide'));
    else {
      const options = row('aim-choice');
      for (const [control, text] of [
        ['pull', 'Pull back'],
        ['swipe', 'Swipe'],
      ]) {
        const b = button(
          text,
          null,
          () => {
            prefs.control = state.control = control;
            save();
            label();
            menu();
          },
          'aim-style gesture'
        );
        b.setAttribute('aria-pressed', prefs.control === control);
        options.append(b);
      }
      panel.append(row('aim-pref', el('span', '', 'Launch'), options));
      panel.append(button('Opening', null, opening, 'soft wide'));
    }
    const more = row('sample-links');
    for (const [url, name] of [...links, ['support/', 'How to play'], ['privacy/', 'Privacy']]) {
      const a = el('a', '', name);
      a.href = url;
      more.append(a);
    }
    panel.append(more);
  }
  function resize() {
    clear();
    prev = null;
    view.resize(false);
    cue();
    repaint();
  }
  water.onpointerdown = (e) => {
    if (!active() || pointer || e.button !== 0) return;
    if (state.mode === 'win') {
      if (state.since > 0.25) advance();
      return;
    }
    if (state.mode === 'miss') retry();
    clear();
    voice.wake();
    pointer = {...view.at(e), id: e.pointerId, recall: state.mode === 'flight'};
    water.setPointerCapture(e.pointerId);
  };
  water.onpointermove = (e) => aim(e);
  water.onpointerup = (e) => {
    if (pointer?.id !== e.pointerId) return;
    aim(e, true);
    const recall = pointer.recall;
    pointer = null;
    if (recall) retry();
    else shoot();
  };
  water.onpointercancel = water.onlostpointercapture = (e) => {
    if (e.pointerId === pointer?.id) clear();
  };
  $('earned').append(art('spark'));
  $('menu').onclick = $('sequence').onclick = $('count').onclick = () => menu();
  $('sound').onclick = toggleSound;
  listen('hint', 'Show hint', 'hint', hint);
  listen('again', 'Restart level', 'again', () => start(state.idx));
  window.addEventListener('keydown', (e) => {
    if (!active() || pointer || e.ctrlKey || e.altKey || e.metaKey) return;
    const key = e.key.toLowerCase(),
      direction = {arrowleft: 180, arrowright: 0, arrowup: -90, arrowdown: 90};
    if ((key === ' ' || key === 'enter') && e.target.tagName === 'BUTTON' && !state.aim) return;
    voice.wake();
    if (key === 'm') toggleSound();
    else if (key === 'l') menu();
    else if (key === 'r') start(state.idx);
    else if (key === 'h' || key === '?') hint();
    else if (key === 'escape') {
      clear();
      if (state.guide) hint();
    } else if (key === ' ' || key === 'enter') {
      if (e.repeat) return;
      if (state.mode === 'ready') {
        if (!state.aim) pick(state.guide?.angle ?? -Math.PI / 2);
        shoot();
      } else if (state.mode === 'win') advance();
      else retry();
    } else if (state.mode === 'ready' && key in direction) pick(rad(direction[key] - (view.rot ? 90 : 0)));
    else if (state.mode === 'ready' && (key === 'a' || key === 'd')) {
      state.precision = true;
      pick(
        (state.aim?.angle ?? state.guide?.angle ?? -Math.PI / 2) +
          rad((e.shiftKey ? 0.25 : 1) * (key === 'a' ? -1 : 1))
      );
    } else return;
    e.preventDefault();
  });
  window.addEventListener('blur', clear);
  window.addEventListener('resize', resize);
  if (typeof ResizeObserver !== 'undefined') new ResizeObserver(resize).observe(root);
  root.oncontextmenu = (e) => e.preventDefault();
  reduced.addEventListener?.('change', () => {
    state.quiet = reduced.matches;
    resize();
  });
  document.addEventListener('visibilitychange', () => {
    prev = null;
    if (document.hidden) {
      clear();
      voice.hide();
    } else {
      if (voice.ctx) voice.wake();
      repaint();
    }
  });
  start(reached(raw?.idx) ? raw.idx : 0);
  soundLabel();
  if (!KinArrival.visited()) opening();
})();
