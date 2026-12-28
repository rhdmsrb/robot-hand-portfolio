// Human hand -> robot hand retargeting. No dependencies: runs in the page and in node (build/check-retarget.cjs).
//
// Input is 21 hand landmarks (MediaPipe order, metres, x right, y up, z to the viewer, right hand).
// Each finger is described in the palm's own frame, divided by its length, so hands of any size and
// finger count can be compared. Joint angles then come from damped least squares inside the URDF limits.
(function (root) {
  'use strict';
  const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]], add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
  const mul = (a, s) => [a[0] * s, a[1] * s, a[2] * s], dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  const len = a => Math.hypot(a[0], a[1], a[2]), unit = a => mul(a, 1 / (len(a) || 1)), clamp = (v, a, b) => Math.min(b, Math.max(a, v));
  const qmul = (a, b) => [a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1], a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0], a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3], a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2]];
  const spin = (a, t) => { const s = Math.sin(t / 2); return [a[0] * s, a[1] * s, a[2] * s, Math.cos(t / 2)]; };
  const turn = (q, v) => { const t = mul(cross(q, v), 2); return add(add(v, mul(t, q[3])), cross(q, t)); };
  const rpy = r => qmul(qmul(spin([0, 0, 1], r[2]), spin([0, 1, 0], r[1])), spin([1, 0, 0], r[0]));

  /* ---------- human side ---------- */
  const CHAIN = [[1, 2, 3, 4], [5, 6, 7, 8], [9, 10, 11, 12], [13, 14, 15, 16], [17, 18, 19, 20]];
  // Palm frame: y from wrist to middle knuckle, x towards the index side, z out of the palm.
  function palm(p) {
    const y = unit(sub(p[9], p[0])), side = sub(p[5], p[17]), x = unit(sub(side, mul(y, dot(side, y))));
    return [x, y, cross(x, y)];
  }
  const DEG = Math.PI / 180, LEAN = 9;
  // The tracker gives two versions of the hand. Picture landmarks are accurate while a finger is open but
  // misplace the bend in a fist. World landmarks are the reverse: a flat hand reads about 25 degrees bent.
  // RANGE is what the world version reads for [open, fist] at each joint, in degrees; FULL is the real fist.
  const RANGE = [[16, 66], [14, 95], [10, 78]], FULL = [88, 100, 70], ease = v => { v = clamp(v, 0, 1); return v * v * (3 - 2 * v); };
  const stretch = (v, [lo, hi], full) => v < lo ? (v - lo) * .4 : (v - lo) * full / Math.max(20, hi - lo);
  const segs = (p, c, into) => [1, 2, 3].map(k => into(unit(sub(p[c[k]], p[c[k - 1]])))), angle = (a, b) => Math.acos(clamp(dot(a, b), -1, 1));
  const bends = s => { let k = Math.atan2(s[0][2], s[0][1]); if (k < -1.6) k += 2 * Math.PI; return [k, angle(s[0], s[1]), angle(s[1], s[2])]; };
  // Tracker output -> [picture hand, world hand], both as a right hand in metres from the wrist.
  function camera(picture, world, aspect, right) {
    const m = right ? 1 : -1, a = picture.map(v => [m * v.x * aspect, -v.y, -v.z * aspect]), b = world.map(v => [m * v.x, -v.y, -v.z]), s = .095 / (len(sub(a[9], a[0])) || 1);
    return [a.map(v => mul(sub(v, a[0]), s)), b.map(v => sub(v, b[0]))];
  }
  const digit = (bend, seg, size) => {
    const part = seg.map((v, k) => mul(v, size[k])); return { bend, seg, size, reach: add(add(part[0], part[1]), part[2]), last: seg[2], last2: unit(add(part[1], part[2])) };
  };
  // Follows one hand from frame to frame: steadies the points, keeps left and right from swapping in the
  // middle of a turn, and holds the finger shape while the fingers point straight at the lens and hide.
  function tracker() {
    let soft = smoother(), right = null, odd = 0, held = null, pose = null, seen = -1e9, born = 0, wrist = null, face = null, wild = 0, put = smoother(.6, 40, .04), place = null, level = steady(1, .5, 5);
    return (picture, world, aspect, side, score, ms) => {
      const is = side === 'Right', at = [picture[0].x * aspect, picture[0].y, 0], size = len([(picture[9].x - picture[0].x) * aspect, picture[9].y - picture[0].y, picture[9].z * aspect]);
      // A hand cannot change sides while it is being followed, but the tracker often says so as it tips past
      // the lens. So the side is settled in the first half second, and later only by long, clear evidence.
      const edge = held && Math.abs(held.R[2][2]) < .6, back = ms - seen > (edge ? 1500 : 400) || (wrist && len(sub(at, wrist)) > 1.5 * size); seen = ms; wrist = at; if (back || right === null) born = ms;
      odd = is === right || edge ? 0 : odd + 1;
      if (right === null || back || (score > .9 && odd > (ms - born < 700 ? 1 : 150))) { if (is !== right) { held = pose = null; soft = smoother(); } right = is; odd = 0; if (back) { soft = smoother(); held = null; } }
      // Where the hand is in the picture (middle knuckle, 0 to 1, as the preview shows it) and how large its palm is.
      if (back) put = smoother(.6, 40, .04);
      const c = put([[(1 - picture[9].x) * aspect, picture[9].y, size]], ms)[0]; place = { x: c[0] / aspect, y: c[1], size: c[2] };
      // A real hand does not spin 70 degrees between two frames. Wait out such a misread for up to 0.4 s.
      const now = camera(picture, world, aspect, right), R = palm(now[0]), spun = held && face && (dot(R[2], face[2]) < .34 || dot(R[1], face[1]) < .34);
      if (spun && ++wild < 12) return { ...held, right, pose: pose && level(pose, ms), place };
      if (wild >= 12) { soft = smoother(); held = null; } wild = 0; face = R;
      const p = soft(now.flat(), ms), h = features(p.slice(0, 21), p.slice(21));
      const hidden = ease((Math.abs(h.R[1][2]) - .78) / .17), k = 1 - .92 * hidden;
      if (held && k < 1) {
        h.f = h.f.map((a, i) => { const b = held.f[i], mix = (u, v) => u.map((c, n) => c + (v[n] - c) * k); return digit(mix(b.bend, a.bend), b.seg.map((v, n) => unit(mix(v, a.seg[n]))), a.size); });
        h.pinch = h.pinch.map((v, i) => held.pinch[i] + (v - held.pinch[i]) * k); h.over = h.over.map((v, i) => held.over[i] + (v - held.over[i]) * k);
      }
      if (back || !pose) level = steady(1, .5, 5);
      held = h; pose = follow(h.R, pose);
      return { ...h, right, pose: level(pose, ms), place };
    };
  }
  // With a world hand the two are merged. Without one the landmarks are taken as they are.
  function features(p, world) {
    const W = world && palm(world), intoW = v => W.map(a => dot(a, v));
    let R = palm(p);
    // How far each finger is folded, from the picture: 0 open, 1 folded, and shut for a finger held in a fist.
    const total = CHAIN.map((c, n) => { if (!world || !n) return 0; const b = bends(segs(p, c, v => R.map(a => dot(a, v)))); return (b[0] + b[1]) / DEG; });
    const fold = total.map(v => ease((v - 35) / 75)), shut = total.map(v => ease((v - 125) / 35)), grip = (fold[1] + fold[2] + fold[3]) / 3;
    // The wrist landmark sits towards the thumb, so straight fingers lean about LEAN degrees in this frame.
    if (world) { const [x, y, z] = R, a = LEAN * (1 - grip) * DEG, c = Math.cos(a), s = Math.sin(a); R = [add(mul(x, c), mul(y, s)), sub(mul(y, c), mul(x, s)), z]; }
    const into = v => R.map(a => dot(a, v));
    let sure = !!world;
    const f = CHAIN.map((c, n) => {
      const L = len(sub(p[c[1]], p[c[0]])) + len(sub(p[c[2]], p[c[1]])) + len(sub(p[c[3]], p[c[2]]));
      let s = segs(p, c, into), bend = bends(s);
      const size = [1, 2, 3].map(k => len(sub(p[c[k]], p[c[k - 1]])) / L);
      if (world && n) {
        // Rebuild the finger as three hinges in one plane, which also drops the tracker's sideways noise.
        const w = bends(segs(world, c, intoW)), curl = fold[n];
        // The little finger hides in a fist and reads up to 20 degrees too open. So next to a shut ring finger it closes by that much more.
        const more = n === 4 ? 20 * ease((total[n] - 80) / 60) * shut[3] : 0;
        bend = bend.map((v, k) => {
          let a = clamp((1 - curl) * v / DEG + curl * stretch(w[k] / DEG, RANGE[k], FULL[k]), k ? 0 : -25, FULL[k] + 8); a += .75 * shut[n] * (FULL[k] - a);
          return Math.max(a, Math.min(FULL[k], a + more * [.4, .4, .2][k])) * DEG;
        });
        const side = Math.asin(clamp(s[0][0], -.5, .5)) * (1 - .9 * curl); let t = 0;
        bend.forEach((b, k) => { t += b; s[k] = [Math.sin(side), Math.cos(side) * Math.cos(t), Math.cos(side) * Math.sin(t)]; });
      }
      else if (world) { const w = segs(world, c, intoW); sure = s.every((v, k) => dot(v, w[k]) > .5) || grip > .6; if (sure) s = s.map((v, k) => unit(add(mul(v, .5 - .5 * grip), mul(w[k], .5 + .5 * grip)))); }
      return digit(bend, s, size);
    });
    // 1 when the thumb touches that fingertip, 0 from 3.4 cm away. In a fist the tips are also close
    // together, so a finger that is curled right in does not count.
    const pinch = CHAIN.map((c, i) => {
      if (!i) return 0; const gap = Math.min(len(sub(p[4], p[c[3]])), sure ? len(sub(world[4], world[c[3]])) : 1), near = clamp((.034 - gap) / .018, 0, 1), curl = (f[i].bend[0] + f[i].bend[1]) / DEG;
      return near * clamp((165 - curl) / 30, 0, 1);
    });
    // Where the thumb tip is from the index and middle knuckles, in lengths of those fingers.
    const [q, see] = world && sure ? [world, intoW] : [p, into], long = c => [1, 2, 3].reduce((s, k) => s + len(sub(q[c[k]], q[c[k - 1]])), 0), over = mul(see(sub(q[4], mul(add(q[5], q[9]), .5))), 2 / (long(CHAIN[1]) + long(CHAIN[2])));
    return { R, f, pinch, over };
  }
  // Yaw, pitch, roll in degrees, matching the sliders (order YXZ, roll measured clockwise).
  function euler(R) {
    const [x, y, z] = R;
    return { yaw: Math.atan2(z[0], z[2]) * 180 / Math.PI, pitch: Math.asin(clamp(-z[1], -1, 1)) * 180 / Math.PI, roll: -Math.atan2(x[1], y[1]) * 180 / Math.PI };
  }

  // The same angles, but carried on from the last ones. Tipping a hand over the top passes pitch 90, where
  // yaw and roll swap sides; staying near the last pose lets pitch run on past 90 instead of flipping.
  function follow(R, last) {
    if (!last) return euler(R);
    const wrap = v => ((v + 180) % 360 + 360) % 360 - 180, k = ['yaw', 'pitch', 'roll'], b = euler(R);
    const build = v => { const q = qmul(qmul(spin([0, 1, 0], v[0] * DEG), spin([1, 0, 0], v[1] * DEG)), spin([0, 0, 1], -v[2] * DEG)); return [[1, 0, 0], [0, 1, 0], [0, 0, 1]].flatMap(a => turn(q, a)); };
    const goal = R.flat(), from = k.map(n => last[n]), miss = v => build(v).reduce((s, c, i) => s + (c - goal[i]) ** 2, 0);
    const near = v => v.map((c, i) => from[i] + wrap(c - from[i])), far = v => miss(v) + 2e-5 * v.reduce((s, c, i) => s + (c - from[i]) ** 2, 0);
    let x = [near([b.yaw, b.pitch, b.roll]), near([b.yaw + 180, 180 - b.pitch, b.roll + 180]), from].sort((p, q) => far(p) - far(q))[0], f = far(x);
    for (let n = 0; n < 12; n++) {
      const r = build(x), J = [0, 1, 2].map(i => { const y = x.slice(); y[i] += .01; return build(y).map((c, m) => (c - r[m]) / .01); });
      const A = J.map((a, i) => J.map((c, j) => a.reduce((s, v, m) => s + v * c[m], 0) + (i === j ? 2e-5 : 0)).concat(-(a.reduce((s, v, m) => s + v * (r[m] - goal[m]), 0) + 2e-5 * (x[i] - from[i]))));
      for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) if (j !== i) { const c = A[j][i] / A[i][i]; for (let m = i; m < 4; m++) A[j][m] -= c * A[i][m]; }
      const y = x.map((v, i) => v + clamp(A[i][3] / A[i][i], -40, 40)), g = far(y); if (g >= f - 1e-9) break; x = y; f = g;
    }
    return { yaw: x[0], pitch: x[1], roll: x[2] };
  }

  /* ---------- robot side ---------- */
  // tuck: in a fist, lay the thumb over the robot's own fingers. It helps some hands and spoils others, so it is a choice per hand.
  // A hand whose thumb cannot lie flat over its shut fingers gives thumb joint angles instead, { joint: radians }, for the thumb to rest at.
  function rig(data, raw, { tuck: tucks = false } = {}) {
    const N = data.nodes, name = {}; N.forEach((n, i) => { if (n.j) name[n.j] = i; });
    const p0 = N.map(n => n.xyz || [0, 0, 0]), q0 = N.map(n => n.xyz ? rpy(n.rpy) : [0, 0, 0, 1]), ax = N.map(n => n.j ? unit(n.a) : null);
    const P = [], Q = [], rest = {}; N.forEach(n => { if (n.j && !n.mimic) rest[n.j] = n.rest; });
    const val = (n, q) => n.mimic ? n.mimic[1] * val(N[name[n.mimic[0]]], q) + n.mimic[2] : q[n.j];
    function fk(q) {
      for (let i = 0; i < N.length; i++) {
        const n = N[i], up = n.p < 0, qp = up ? data.canon : Q[n.p]; let l = p0[i], r = q0[i];
        if (n.j) { const v = val(n, q); if (n.t === 'p') l = add(l, turn(r, mul(ax[i], v))); else r = qmul(r, spin(ax[i], v)); }
        P[i] = up ? turn(qp, l) : add(P[n.p], turn(qp, l)); Q[i] = qmul(qp, r);
      }
    }
    fk(rest);
    const under = (i, top) => { while (i >= 0) { if (i === top) return true; i = N[i].p; } return false; };
    const fingers = [];
    for (let f = 0; f < 5; f++) {
      const act = N.map((n, i) => i).filter(i => N[i].l && N[i].f === f); if (!act.length) continue;
      const base = f && act.find(i => /bend/i.test(N[i].l) && !N[i].l.startsWith('Palm')) || act[0], from = P[base];
      // Fingertip: the far end of the meshes that hang off the first joint.
      const pts = []; let far = 0;
      N.forEach((n, i) => { if (under(i, base)) for (const v of n.v) {
        const m = data.meshes[v.m], a = new Uint16Array(raw, m.p, m.n * 3), qv = rpy(v.rpy);
        for (let k = 0; k < a.length; k += 9) {
          const local = add(v.xyz, turn(qv, [0, 1, 2].map(c => v.s[c] * (m.lo[c] + a[k + c] / 65535 * m.size))));
          const d = len(sub(add(P[i], turn(Q[i], local)), from)); far = Math.max(far, d); pts.push([d, i, local]);
        }
      } });
      if (!pts.length) continue;
      const top = pts.reduce((a, b) => b[0] > a[0] ? b : a)[1], near = pts.filter(p => p[1] === top && p[0] > far * .97);
      const tip = mul(near.reduce((s, p) => add(s, p[2]), [0, 0, 0]), 1 / near.length);
      const line = []; for (let i = top; i >= 0; i = N[i].p) { if (N[i].j) line.unshift(i); if (i === base) break; }
      const at = add(P[top], turn(Q[top], tip)); let L = 0, prev = from, last = base;
      for (const i of line) { const d = len(sub(P[i], prev)); L += d; if (d > .004) last = i; prev = P[i]; }
      const end = len(sub(at, prev)); L += end;
      // Bones of this finger: joints far enough apart, then the tip.
      const bones = [base]; for (const i of line) if ((!f || /bend/i.test(N[i].l || 'bend')) && len(sub(P[i], P[bones[bones.length - 1]])) > .14 * L) bones.push(i);
      if (bones.length > 1 && len(sub(at, P[bones[bones.length - 1]])) < .1 * L) bones.pop();
      fingers.push({ f, bones, base, top, tip, last, L, long: len(sub(at, P[last])) / L > .42 });
    }
    const vars = N.filter(n => n.l && n.f < 5 && fingers.some(g => g.f === n.f));
    const baseOf = g => g.from ? add(P[g.base], turn(Q[g.base], g.from)) : P[g.base];
    const tipOf = g => add(P[g.top], turn(Q[g.top], g.tip));

    const REACH = root.W?.[0] ?? .6, SHAPE = root.W?.[1] ?? .5;
    // Which way each finger joint curls: the sign that brings the fingertip towards the palm side.
    const curls = {};
    for (const g of fingers) if (g.f) {
      const js = vars.map((n, i) => i).filter(i => vars[i].f === g.f && /bend/i.test(vars[i].l) && !vars[i].l.startsWith('Palm'));
      js.forEach((i, k) => { fk(rest); const z = tipOf(g)[2]; fk({ ...rest, [vars[i].j]: rest[vars[i].j] + .05 }); curls[i] = { f: g.f, k, n: js.length, s: Math.sign(tipOf(g)[2] - z) || 1 }; });
    }
    // First guess from the human joint angles. It also settles poses that several joint sets could reach.
    const guess = h => vars.map((v, i) => {
      const c = curls[i]; if (!c) return v.rest; const b = h.f[c.f].bend;
      return clamp((v.lo <= 0 && v.hi >= 0 ? 0 : v.rest) + c.s * (c.n === 1 ? (b[0] + b[1]) / 2 : b[c.k]), v.lo, v.hi);
    });
    // Human direction for each robot bone: one to one with three bones, otherwise by position along the finger.
    const aim = (g, t) => {
      const n = g.bones.length; if (n === 3) return t.seg; if (n === 2) return [t.seg[0], t.last2]; if (n === 1) return [unit(t.reach)];
      return g.bones.map((_, i) => t.seg[Math.min(2, Math.floor((i + .5) / n * 3))]);
    };
    // Bones start at bend joints only: a sideways joint further along (LEAP Hand) does not begin a new bone.
    // Length is the straight distance to the tip, as joints off the centre line make the joint path longer.
    // On many hands the joints sit off the finger's centre line. So for fingers, a bone's direction is the
    // line of the whole finger when straight, carried along by that bone.
    { const q = { ...rest }; for (const n of vars) if (n.f && n.lo <= 0 && n.hi >= 0) q[n.j] = 0; fk(q);
      for (const g of fingers) if (g.f) {
        // A joint may sit beside the finger (LEAP Hand: 1.6 cm). That sideways step runs along the bend axis and is no lean of
        // the finger, so the finger is measured from the point on the axis that lies on its centre line.
        const a = ax[g.base], to = sub(tipOf(g), P[g.base]), A = turn(Q[g.base], a), off = dot(to, A); g.from = mul(a, off); g.off = off;
        const v = sub(to, mul(A, off)), d = unit(v); g.S = len(v); if (g.S > .8 * g.L) g.L = g.S; g.axis = g.bones.map(b => turn([-Q[b][0], -Q[b][1], -Q[b][2], Q[b][3]], d)); } }
    const dirs = (g, tip) => g.bones.map((b, i) => g.axis ? turn(Q[b], g.axis[i]) : unit(sub(i + 1 < g.bones.length ? P[g.bones[i + 1]] : tip, P[b])));
    function residual(x, h, prev, out) {
      const q = { ...rest }; vars.forEach((n, i) => q[n.j] = x[i]); fk(q);
      const tips = {}; let k = 0; for (const g of fingers) tips[g.f] = tipOf(g);
      const most = Math.max(...h.pinch);
      for (const g of fingers) {
        const t = h.f[g.f], w = (1 - .88 * (g.f ? h.pinch[g.f] : most)) * (1 - (t.laid || 0)), r = mul(sub(tips[g.f], baseOf(g)), 1 / g.L), d = dirs(g, tips[g.f]), want = aim(g, t), loose = t.loose || 0;
        for (let c = 0; c < 3; c++) { out[k++] = REACH * w * (1 + 2 * loose) * (r[c] - t.reach[c]); for (let b = 0; b < d.length; b++) out[k++] = SHAPE * w * (1 - .9 * loose) * (d[b][c] - want[b][c]); }
        if (g.f) { const s = tips[0] ? 1.6 * h.pinch[g.f] / g.L : 0; for (let c = 0; c < 3; c++) out[k++] = s ? s * (tips[0][c] - tips[g.f][c]) : 0; }
      }
      // Staying near the last pose matters most for the thumb: several poses reach the same point, and it would hop between them. A pinch loosens this, so the tips can still meet.
      for (let i = 0; i < x.length; i++) { out[k++] = (curls[i] ? .06 : .03) * (x[i] - h.guess[i]); out[k++] = (vars[i].f ? .5 - .3 * most : 1 - .75 * most) * (x[i] - prev[i]); }
      if (lay) for (const i of own) out[k++] = 1.5 * (h.f[0].laid || 0) * (x[i] - lay[vars[i].j]);
      return out;
    }
    const cost = r => { let s = 0; for (const v of r) s += v * v; return s; };
    // A thumb can fit the same fist in two far-apart ways, and small steps from the last pose never leave the worse one.
    // So 500 poses spread over its range are kept, and when one fits clearly better for a few frames the thumb heads there.
    const lay = typeof tucks === 'object' && tucks, thumb = tucks && fingers.find(g => !g.f), own = vars.map((v, i) => i).filter(i => !vars[i].f), PRIME = [2, 3, 5, 7, 11, 13], poses = [];
    const look = x => { const q = { ...rest }; own.forEach((i, k) => q[vars[i].j] = x[k]); fk(q); const tip = tipOf(thumb); return { x, parts: [mul(sub(tip, baseOf(thumb)), 1 / thumb.L), ...dirs(thumb, tip)] }; };
    const misfit = (s, goal, loose = 0) => { let c = 0; s.parts.forEach((v, n) => { const d = sub(v, goal[n]); c += (n ? SHAPE * (1 - .9 * loose) : REACH * (1 + 2 * loose)) ** 2 * dot(d, d); }); return c; };
    const part = (n, b) => { let r = 0, f = 1; for (; n; n = Math.floor(n / b)) r += (f /= b) * (n % b); return r; };
    if (thumb && !lay) for (let n = 1; n <= 500; n++) poses.push(look(own.map((i, k) => vars[i].lo + part(n, PRIME[k]) * (vars[i].hi - vars[i].lo))));
    // In a fist the thumb lies over the fingers. Robot thumbs start elsewhere and differ in length, so there the thumb aims for the
    // same place over the robot's own index and middle fingers, a little further out, and its own direction counts less.
    fk(rest); const near = fingers.filter(g => g.f === 1 || g.f === 2), mean = v => mul(v.reduce(add), 1 / v.length), root0 = thumb && baseOf(thumb), knuckle = near.length && mean(near.map(baseOf)), long = near.reduce((s, g) => s + g.L, 0) / near.length;
    const tuck = h => {
      const shut = near.length && thumb ? ease((Math.min(...(lay ? [3, 4] : [1, 2, 3, 4]).map(f => h.f[f].bend[0] + h.f[f].bend[1])) - 1.2) / .7) : 0, free = clamp(1 - 3 * Math.max(...h.pinch), 0, 1), k = shut * free; if (!(lay ? shut : k)) return h;
      // Also with the index or middle finger still up. Only while the human thumb rests on the fist: held up or out to the side, it is followed as usual.
      if (lay) return { ...h, shut, f: [{ ...h.f[0], laid: k * (1 - ease(Math.max(h.over[0] - .25, h.over[1] - .05) / .3)) }, ...h.f.slice(1)] };
      const t = h.f[0], to = mul(sub(add(add(knuckle, mul(h.over, long)), [0, 0, .2 * long]), root0), 1 / thumb.L); return { ...h, f: [{ ...t, loose: k, reach: add(mul(t.reach, 1 - k), mul(to, k)) }, ...h.f.slice(1)] };
    };
    const fist = h => Math.max(...h.pinch) < .3 && [1, 2, 3, 4].every(f => h.f[f].bend[0] + h.f[f].bend[1] > 1.9);
    let state = null, lam = 1e-3, better = 0;
    // While a hand shuts or opens, a fingertip passes the thumb and reads as a pinch. So with the ring and little finger folded, no pinch
    // may begin while those two or the finger itself still move; one that is already held stays. Folding is compared over the last 0.4 s.
    let past = [], held = null, rested = [];
    const passing = (h, ms) => {
      const b = [1, 2, 3, 4].map(f => h.f[f].bend[0] + h.f[f].bend[1]), c = [(b[2] + b[3]) / 2, ...b]; if (past.length && ms - past[past.length - 1][0] > 400) { past = []; held = null; }
      past.push([ms, c]); while (ms - past[0][0] > 400) past.shift();
      const now = past.filter(p => ms - p[0] <= 200), old = past.filter(p => ms - p[0] > 200), then = past.find(p => ms - p[0] <= 140)[1];
      const block = c.map((v, k) => {
        const avg = a => a.reduce((s, p) => s + p[1][k], 0) / a.length, moved = old.length ? Math.abs(avg(now) - avg(old)) : 0;
        // A quick move that has clearly ended lets go at once.
        rested[k] = moved > .3 && Math.abs(v - then[k]) < .2 * moved ? (rested[k] || 0) + 1 : 0;
        return rested[k] > 2 ? 0 : ease((moved - .025) / .025) * ease((c[0] - 1) / .4);
      });
      // A finger bent much less than those two is not passing by with them, so then only its own movement counts.
      held = h.pinch.map((v, i) => held && i ? Math.min(v, held[i] + 1 - Math.max(block[i], block[0] * (1 - ease((Math.abs(c[i] - c[0]) - .6) / .3)))) : v); return { ...h, pinch: held };
    };
    // ms: the time of this frame, needed only for a hand with a thumb rest pose.
    function solve(h, rounds = 4, ms) {
      if (lay && ms != null) h = passing(h, ms);
      h = tuck(h); const n = vars.length, prev = state ? state.slice() : vars.map(v => v.rest);
      if (thumb && !lay && fist(h)) {
        const goal = [h.f[0].reach, ...aim(thumb, h.f[0])]; let best = null, c = .85 * misfit(look(own.map(i => prev[i])), goal, h.f[0].loose);
        for (const s of poses) { const e = misfit(s, goal, h.f[0].loose); if (e < c) { c = e; best = s; } }
        better = best ? better + 1 : 0; if (better > 3) own.forEach((i, k) => prev[i] = best.x[k]);
      }
      let x = prev.slice(), r, e; h = { ...h, guess: guess(h) };
      r = residual(x, h, prev, []); e = cost(r);
      { const y = x.map((v, i) => curls[i] ? h.guess[i] : v), b = residual(y, h, prev, []), c = cost(b); if (c < e) { x = y; r = b; e = c; } }
      for (let it = 0; it < rounds; it++) {
        const J = vars.map((v, i) => { const s = x[i] + 1e-4 > v.hi ? -1e-4 : 1e-4, y = x.slice(); y[i] += s; const b = residual(y, h, prev, []); return b.map((c, k) => (c - r[k]) / s); });
        const g = J.map(c => { let s = 0; for (let k = 0; k < r.length; k++) s += c[k] * r[k]; return s; });
        // A joint resting on a limit and pushed outwards sits this round out.
        const free = vars.map((v, i) => i).filter(i => !(x[i] <= vars[i].lo + 1e-9 && g[i] > 0) && !(x[i] >= vars[i].hi - 1e-9 && g[i] < 0)), m = free.length;
        const A = free.map(i => free.map(j => { let s = 0; for (let k = 0; k < r.length; k++) s += J[i][k] * J[j][k]; return s; }).concat(-g[i]));
        for (let i = 0; i < m; i++) A[i][i] += lam;
        for (let i = 0; i < m; i++) for (let j = i + 1; j < m; j++) { const c = A[j][i] / A[i][i]; if (c) for (let k = i; k <= m; k++) A[j][k] -= c * A[i][k]; }
        const dx = Array(m); for (let i = m - 1; i >= 0; i--) { let s = A[i][m]; for (let k = i + 1; k < m; k++) s -= A[i][k] * dx[k]; dx[i] = s / A[i][i]; }
        const y = x.slice(); free.forEach((i, k) => y[i] = clamp(x[i] + clamp(dx[k], -.6, .6), vars[i].lo, vars[i].hi));
        const b = residual(y, h, prev, []), c = cost(b);
        if (c < e) { const gain = e - c; x = y; r = b; e = c; lam = Math.max(1e-4, lam / 4); if (gain < 1e-7) break; } else lam = Math.min(10, lam * 6);
      }
      // No joint may jump: at most 0.3 rad per solve. A closing hand passes through what looks like a pinch, so a thumb with a place to rest moves slower then.
      if (state) x = x.map((v, i) => { const most = lay && !vars[i].f ? .3 - .2 * (h.shut || 0) : .3; return clamp(v, state[i] - most, state[i] + most); });
      state = x; return Object.fromEntries(vars.map((v, i) => [v.j, x[i]]));
    }
    // How far each fingertip direction is off, in degrees, and the pinch gap over finger length.
    function measure(q, h) {
      fk({ ...rest, ...q }); const tips = {}; for (const g of fingers) tips[g.f] = tipOf(g);
      return fingers.map(g => ({ f: g.f, deg: Math.acos(clamp(dot(unit(sub(tips[g.f], baseOf(g))), unit(h.f[g.f].reach)), -1, 1)) * 180 / Math.PI, off: len(sub(mul(sub(tips[g.f], baseOf(g)), 1 / g.L), h.f[g.f].reach)), gap: g.f && tips[0] ? len(sub(tips[0], tips[g.f])) : null, L: g.L }));
    }
    // Mean angle in degrees between each finger's bones and the human ones.
    function shape(q, h) {
      fk({ ...rest, ...q });
      return fingers.map(g => { const d = dirs(g, tipOf(g)), w = aim(g, h.f[g.f]); return { f: g.f, deg: d.reduce((s, v, i) => s + Math.acos(clamp(dot(v, w[i]), -1, 1)) / DEG, 0) / d.length }; });
    }
    return { solve, measure, shape, fingers, vars, reset: () => { state = null; past = []; held = null; } };
  }

  /* ---------- scripted hand, for visitors without a camera ---------- */
  const KNUCKLE = [[.022, .02, .008], [.026, .09, 0], [.004, .094, 0], [-.017, .088, 0], [-.035, .077, 0]];
  const BONES = [[.046, .034, .029], [.04, .025, .022], [.045, .028, .023], [.041, .027, .023], [.032, .02, .02]];
  const O = [.05, .08, .05], C = [1.45, 1.75, 1.1], K = [.95, .95, .5]; // open, closed, pinching
  const SPREAD = [0, .13, .02, -.09, -.2];
  // thumb: a point to reach, or the number of the finger it meets
  const POSES = [
    { f: [O, O, O, O], thumb: [.1, .085, .012], turn: [0, 0, 0] },
    { f: [C, C, C, C], thumb: [.004, .062, .052], turn: [0, 0, 0] },
    { f: [O, C, C, C], thumb: [.0, .06, .052], turn: [-28, 8, 0] },
    { f: [O, O, C, C], thumb: [-.006, .058, .05], turn: [-10, 4, 0], wide: 1.6 },
    { f: [O, O, O, O], thumb: [.1, .085, .012], turn: [24, 0, 8] },
    { f: [K, O, O, O], thumb: 1, turn: [-34, 6, 0] },
    { f: [O, K, O, O], thumb: 2, turn: [-34, 6, 0] },
    { f: [O, O, K, O], thumb: 3, turn: [-34, 6, 0] },
    { f: [O, O, O, K], thumb: 4, turn: [-34, 6, 0] },
  ];
  const HOLD = 1.5, LOOP = POSES.length * HOLD;
  function shape(p) {
    const pts = [[0, 0, 0]], fingers = p.f.map((a, i) => {
      const c = [KNUCKLE[i + 1]], s = SPREAD[i + 1] * (p.wide || 1) * Math.max(0, 1 - a[0]); let t = 0;
      BONES[i + 1].forEach((b, k) => { t += a[k]; c.push(add(c[k], mul(unit([s, Math.cos(t), Math.sin(t)]), b))); });
      return c;
    });
    const at = v => Array.isArray(v) ? v : add(fingers[v - 1][3], [.004, -.004, .006]), goal = p.next ? add(at(p.thumb), mul(sub(at(p.next), at(p.thumb)), p.k)) : at(p.thumb);
    let c = [KNUCKLE[0]]; [[.7, .6, .35], [.5, .75, .4], [.3, .8, .45]].forEach((d, k) => c.push(add(c[k], mul(unit(d), BONES[0][k]))));
    for (let n = 0; n < 24; n++) { // FABRIK
      c[3] = goal; for (let k = 2; k >= 0; k--) c[k] = add(c[k + 1], mul(unit(sub(c[k], c[k + 1])), BONES[0][k]));
      c[0] = KNUCKLE[0]; for (let k = 0; k < 3; k++) c[k + 1] = add(c[k], mul(unit(sub(c[k + 1], c[k])), BONES[0][k]));
    }
    return pts.concat(c, ...fingers);
  }
  function demo(sec) {
    const u = (sec / HOLD) % POSES.length, i = Math.floor(u), j = (i + 1) % POSES.length, s = clamp((u - i - .45) / .55, 0, 1), k = s * s * (3 - 2 * s);
    // Blend joint angles, not points: an open and a closed finger point opposite ways, so points would flip.
    const mix = (a, b) => a.map((v, c) => v + (b[c] - v) * k), a = POSES[i], b = POSES[j];
    const p = shape({ f: a.f.map((v, n) => mix(v, b.f[n])), thumb: a.thumb, next: b.thumb, k, wide: mix([a.wide || 1], [b.wide || 1])[0] });
    const [y, x, z] = mix(POSES[i].turn, POSES[j].turn).map(d => d * Math.PI / 180), q = qmul(qmul(spin([0, 1, 0], y), spin([1, 0, 0], x)), spin([0, 0, 1], -z));
    return p.map(v => turn(q, v));
  }
  // One Euro filter: steady while the hand is still, quick when it moves. Speed is averaged with its
  // direction, so shaking back and forth cancels out; what is left below `slack` counts as noise too.
  function smoother(still = .9, quick = 120, slack = .04) {
    let x = null, v, was, at; const f = (c, dt) => 1 / (1 + 1 / (2 * Math.PI * c * dt));
    return (p, ms) => {
      const dt = clamp((ms - at) / 1000, .005, .1); at = ms;
      if (!x) { x = p.map(a => a.slice()); v = p.map(() => [0, 0, 0]); was = x; return x; }
      x = x.map((a, i) => { v[i] = add(v[i], mul(sub(mul(sub(p[i], was[i]), 1 / dt), v[i]), f(1.5, dt))); return add(a, mul(sub(p[i], a), f(still + quick * Math.max(0, len(v[i]) - slack), dt))); });
      was = p.map(a => a.slice());
      return x;
    };
  }
  // The same filter for a set of named numbers, such as joint angles in radians.
  function steady(still = .9, quick = 14, slack = .3) {
    const each = {}; return (o, ms) => Object.fromEntries(Object.entries(o).map(([k, v]) => [k, (each[k] ??= smoother(still, quick, slack))([[v, 0, 0]], ms)[0][0]]));
  }
  root.RETARGET = { tracker, steady, camera, rig, follow, features, euler, demo, pose: shape, LOOP, HOLD, POSES: POSES.length, CHAIN };
})(typeof window === 'undefined' ? globalThis : window);
