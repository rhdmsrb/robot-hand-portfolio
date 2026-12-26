// Scores every hand on the scripted motion and writes data/compare.js for the comparison table.
//   tip:  fingertip position error of the four fingers in the poses without a pinch, mean, % of finger length
//   gap:  thumb-to-fingertip distance while pinching each finger, mm (null when the hand has no such finger)
//   best: the smallest distance any joint angles inside the limits can reach, mm, found by search
const fs = require('fs'), path = require('path'), at = p => path.join(__dirname, '..', p);
global.window = {}; require(at('data/index.js')); require(at('retarget.js')); const R = window.RETARGET;
let seed = 1; const rnd = () => { seed = (seed * 1664525 + 1013904223) % 4294967296; return seed / 4294967296; };
const avg = a => a.length ? a.reduce((s, v) => s + v, 0) / a.length : null, mid = a => a.length ? [...a].sort((x, y) => x - y)[a.length >> 1] : null, r1 = v => v == null ? null : +v.toFixed(1);
// Random starts, then a shrinking coordinate search on the thumb and that finger only.
function closest(rig, dummy, f, start) {
  const vars = rig.vars.filter(v => v.f === 0 || v.f === f), gap = q => rig.measure(q, dummy).find(m => m.f === f).gap * 1000; let top = 1e9;
  for (let s = 0; s < 40; s++) {
    let q = { ...start }; if (s) for (const v of vars) q[v.j] = v.lo + rnd() * (v.hi - v.lo); let g = gap(q);
    for (let step = .25; step > .0005; step *= .6) for (let n = 0; n < 6; n++) { let moved = false; for (const v of vars) for (const d of [step, -step]) { const c = { ...q, [v.j]: Math.min(v.hi, Math.max(v.lo, q[v.j] + d * (v.hi - v.lo))) }, e = gap(c); if (e < g - 1e-4) { q = c; g = e; moved = true; } } if (!moved) break; }
    top = Math.min(top, g); if (top < .5) break;
  }
  return top;
}
const out = {};
for (const h of window.HANDS) {
  require(at('data/' + h.id + '.js')); const d = window.HAND_DATA[h.id], rig = R.rig(d, Uint8Array.from(Buffer.from(d.bin, 'base64')).buffer);
  const tip = [], gaps = [[], [], [], [], []], deg = [], q0 = {}; let dummy;
  for (let t = 0; t < R.LOOP; t += 1 / 60) {
    const f = R.features(R.demo(t)), q = rig.solve(f), u = (t / R.HOLD) % 1, pose = Math.floor(t / R.HOLD); dummy = f;
    if (u < .3 || u > .45) continue; const pinch = pose - 4; // poses 5 to 8 pinch fingers 1 to 4
    if (pinch < 1) { rig.measure(q, f).forEach(m => m.f && tip.push(m.off * 100)); rig.shape(q, f).forEach(m => m.f && deg.push(m.deg)); }
    else { const m = rig.measure(q, f).find(m => m.f === pinch); if (m && m.gap != null) { gaps[pinch].push(m.gap * 1000); q0[pinch] = q; } }
  }
  const has = rig.fingers.map(g => g.f);
  out[h.id] = { tip: r1(avg(tip)), deg: r1(avg(deg)), driven: rig.vars.length, gap: [1, 2, 3, 4].map(f => r1(mid(gaps[f]))), best: [1, 2, 3, 4].map(f => gaps[f].length ? r1(closest(rig, dummy, f, q0[f])) : null) };
  console.log(h.id.padEnd(20), 'dof', h.dof, 'driven', rig.vars.length, 'thumb', rig.vars.filter(v => !v.f).length, 'fingers', has.join(''), 'tip', out[h.id].tip, 'deg', out[h.id].deg, 'gap', out[h.id].gap.join(' '), '| best', out[h.id].best.join(' '));
}
fs.writeFileSync(at('data/compare.js'), 'window.COMPARE=' + JSON.stringify(out).replace(/\},/g, '},\n') + ';\n');
