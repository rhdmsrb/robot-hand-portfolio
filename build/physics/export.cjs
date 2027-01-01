// Writes one JSON per hand for the MuJoCo grasp test: bodies, joints, collision points and the closing motion.
// The hand is the same one the page shows (data/*.js) and the motion comes from retarget.js.
// Frame: x towards the thumb side, y along the fingers, z out of the palm. Metres and radians.
const fs = require('fs'), path = require('path'), at = p => path.join(__dirname, '..', '..', p), out = process.argv[2]; fs.mkdirSync(out, { recursive: true });
global.window = {}; require(at('data/index.js')); require(at('retarget.js')); const R = window.RETARGET;
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]], add = (a, b) => a.map((v, i) => v + b[i]);
const qmul = (a, b) => [a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1], a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0], a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3], a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2]];
const spin = (a, t) => { const s = Math.sin(t / 2); return [a[0] * s, a[1] * s, a[2] * s, Math.cos(t / 2)]; }, rpy = r => qmul(qmul(spin([0, 0, 1], r[2]), spin([0, 1, 0], r[1])), spin([1, 0, 0], r[0]));
const turn = (q, v) => { const t = cross(q, v).map(c => c * 2); return add(add(v, t.map(c => c * q[3])), cross(q, t)); };
// Human closing motions as key poses: joint bends per finger and a point for the thumb tip.
// In a power grasp the thumb starts beside the palm, swings round the object, then squeezes.
const mix = (a, b, k) => Array.isArray(a) ? a.map((v, i) => mix(v, b[i], k)) : a + (b - a) * k;
const four = v => [v, v, v, v];
const MOVES = {
  power: [{ f: four([.15, .2, .15]), thumb: [.1, .06, .03] }, { f: four([.75, .8, .5]), thumb: [.05, .06, .1] }, { f: four([1.4, 1.6, 1]), thumb: [.004, .075, .045] }],
  pinch: [{ f: four([.35, .4, .2]), thumb: [.06, .06, .08] }, { f: four([1.0, 1.05, .6]), thumb: [.012, .09, .062] }],
};
// People never close a hand the same way twice, so each motion comes in twelve versions: number 0 is the one
// above, the others move the thumb by up to 15 mm, change how far the fingers curl and who arrives first.
let seed = 7; const rnd = () => { seed = (seed * 1664525 + 1013904223) % 4294967296; return seed / 4294967296 * 2 - 1; };
const VERSIONS = Array.from({ length: 12 }, (_, n) => n ? { thumb: [rnd() * .015, rnd() * .015, rnd() * .015], curl: 1 + rnd() * .15, lead: rnd() * .2 } : { thumb: [0, 0, 0], curl: 1, lead: 0 });
for (const h of window.HANDS) {
  require(at('data/' + h.id + '.js')); const d = window.HAND_DATA[h.id], raw = Uint8Array.from(Buffer.from(d.bin, 'base64')).buffer, rig = R.rig(d, raw);
  if (!rig.fingers.some(g => g.f) || !rig.fingers.some(g => !g.f)) continue; // only the thumb can be driven
  const bodies = d.nodes.map(n => {
    const b = { p: n.p, xyz: n.xyz || [0, 0, 0], quat: n.xyz ? rpy(n.rpy) : [0, 0, 0, 1], geoms: [] };
    if (n.p < 0) { b.xyz = turn(d.canon, b.xyz); b.quat = qmul(d.canon, b.quat); }
    if (n.j) Object.assign(b, { j: n.j, t: n.t, a: n.a, lo: n.lo, hi: n.hi, rest: n.rest, mimic: n.mimic, f: n.f });
    for (const v of n.v) {
      const m = d.meshes[v.m], a = new Uint16Array(raw, m.p, m.n * 3), q = rpy(v.rpy), pts = [], step = Math.max(1, Math.floor(m.n / 1500));
      for (let k = 0; k < m.n; k += step) pts.push(...add(v.xyz, turn(q, [0, 1, 2].map(c => v.s[c] * (m.lo[c] + a[k * 3 + c] / 65535 * m.size)))).map(x => +x.toFixed(6)));
      b.geoms.push(pts);
    }
    return b;
  });
  const moves = {}, error = {}; // error: mean distance from the human fingertip over the motion, % of finger length
  for (const [name, keys] of Object.entries(MOVES)) {
    const off = { fingers: [], thumb: [] };
    moves[name] = VERSIONS.map(ver => { rig.reset(); const q = [], N = 60;
    const along = (part, k) => { const u = Math.min(1, Math.max(0, k)) * (keys.length - 1), i = Math.min(Math.floor(u), keys.length - 2); return mix(keys[i][part], keys[i + 1][part], u - i); };
    const key = k => ({ f: along('f', k * (1 + ver.lead)).map(a => a.map(v => v * (1 + (ver.curl - 1) * k))), thumb: add(along('thumb', k * (1 - ver.lead) + Math.max(0, ver.lead) * k), ver.thumb) });
    for (let i = -40; i <= N; i++) { const k = Math.max(0, i) / N, f = R.features(R.pose(key(k))), s = rig.solve(f); if (i < 0) continue; q.push(rig.vars.map(v => +s[v.j].toFixed(5))); for (const m of rig.measure(s, f)) off[m.f ? 'fingers' : 'thumb'].push(m.off * 100); }
    return q; });
    for (const k in off) (error[k] ||= {})[name] = +(off[k].reduce((a, v) => a + v, 0) / off[k].length).toFixed(1);
  }
  fs.writeFileSync(path.join(out, h.id + '.json'), JSON.stringify({ id: h.id, name: h.name, dof: h.dof, bodies, vars: rig.vars.map(v => v.j), fingers: rig.fingers.map(g => ({ f: g.f, base: g.base, top: g.top, tip: g.tip, L: g.L })), moves }));
  console.log(h.id, JSON.stringify(error));
}
