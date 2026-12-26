// Turns the output of grasp.py into web files: data/grasp.js (scores) and data/grasp/<hand>.js (one replay per object).
//   node pack.cjs OUT.json
const fs = require('fs'), path = require('path'), at = p => path.join(__dirname, '..', '..', p), all = JSON.parse(fs.readFileSync(process.argv[2]));
global.window = {}; require(at('data/index.js')); fs.mkdirSync(at('data/grasp'), { recursive: true }); const scores = {};
for (const h of window.HANDS) {
  const r = all[h.id]; if (!r) continue; require(at('data/' + h.id + '.js')); const free = new Set(window.HAND_DATA[h.id].nodes.filter(n => n.j && !n.mimic).map(n => n.j)), out = {};
  scores[h.id] = {};
  for (const [name, o] of Object.entries(r)) {
    scores[h.id][name] = { held: o.held, best: o.best, of: o.of, level: o.level }; if (!o.replay) continue;
    const cols = o.replay.joints.map((j, i) => [j, i]).filter(([j]) => free.has(j)), n = o.replay.joints.length;
    // Per frame, in thousandths: joints, then object x y z (tenths of a millimetre), then its quaternion w x y z.
    out[name] = { j: cols.map(c => c[0]), q: o.replay.q.map(f => [...cols.map(([, i]) => Math.round(f[i] * 1e3)), ...f.slice(n, n + 3).map(v => Math.round(v * 1e4)), ...f.slice(n + 3).map(v => Math.round(v * 1e3))]), g: o.replay.g };
  }
  fs.writeFileSync(at('data/grasp/' + h.id + '.js'), '(window.GRASPS??={})[' + JSON.stringify(h.id) + ']=' + JSON.stringify(out) + ';\n');
}
fs.writeFileSync(at('data/grasp.js'), 'window.GRASP=' + JSON.stringify(scores).replace(/\}\},/g, '}},\n') + ';\n');
