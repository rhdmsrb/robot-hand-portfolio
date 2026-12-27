// Turns the output of grasp.py into web files: data/grasp.js (scores) and data/grasp/<hand>.js (three replays per object and the result from every start).
//   node pack.cjs COPIED.json FEEL.json REGRASP.json REPLAYS.json
const fs = require('fs'), path = require('path'), at = p => path.join(__dirname, '..', '..', p), [copied, feel, regrasp, replays] = process.argv.slice(2).map(f => JSON.parse(fs.readFileSync(f)));
global.window = {}; require(at('data/index.js')); fs.mkdirSync(at('data/grasp'), { recursive: true }); const scores = {};
for (const h of window.HANDS) {
  if (!copied[h.id]) continue; require(at('data/' + h.id + '.js')); const free = new Set(window.HAND_DATA[h.id].nodes.filter(n => n.j && !n.mimic).map(n => n.j)), out = {};
  scores[h.id] = {};
  for (const name of Object.keys(copied[h.id])) {
    const a = copied[h.id][name], b = feel[h.id][name], c = regrasp[h.id][name], all = replays[h.id]?.[name];
    scores[h.id][name] = { of: a.of, copied: a.held, feel: b.held, regrasp: c.held, newtons: [a.squeeze, b.squeeze, c.squeeze] }; if (!all) continue; const { test, ...ways } = all; out[name] = { test };
    for (const [mode, r] of Object.entries(ways)) {
      const cols = r.joints.map((j, i) => [j, i]).filter(([j]) => free.has(j)), n = r.joints.length;
      // Per frame, in thousandths: joints, then object x y z (tenths of a millimetre), then its quaternion w x y z. f: total force on the object in N.
      // s: 0 closing, 1 tightening, 2 letting go and moving. a: how far the hand has moved, in tenths of a millimetre.
      out[name][mode] = { level: r.level, j: cols.map(c => c[0]), q: r.q.map(f => [...cols.map(([, i]) => Math.round(f[i] * 1e3)), ...f.slice(n, n + 3).map(v => Math.round(v * 1e4)), ...f.slice(n + 3).map(v => Math.round(v * 1e3))]), g: r.g, f: r.f.map(Math.round), s: r.s, ...(r.a.some(v => v.some(Math.abs)) && { a: r.a.map(v => v.map(c => Math.round(c * 1e4))) }) };
    }
  }
  fs.writeFileSync(at('data/grasp/' + h.id + '.js'), '(window.GRASPS??={})[' + JSON.stringify(h.id) + ']=' + JSON.stringify(out) + ';\n');
}
fs.writeFileSync(at('data/grasp.js'), 'window.GRASP=' + JSON.stringify(scores).replace(/\}\},/g, '}},\n') + ';\n');
