// Runs the scripted motion through every hand and prints fingertip error and solve time.
const fs = require('fs'), path = require('path'), at = p => path.join(__dirname, '..', p);
global.window = {}; require(at('data/index.js')); require(at('retarget.js')); const R = window.RETARGET;
const e = R.euler(R.features(R.demo(5 * R.HOLD)).R); console.log('euler at pinch pose, expect -34 6 0:', Object.values(e).map(v => v.toFixed(1)).join(' '));
let all = [], times = [];
for (const h of window.HANDS) {
  require(at('data/' + h.id + '.js')); const d = window.HAND_DATA[h.id], raw = Uint8Array.from(Buffer.from(d.bin, 'base64')).buffer;
  const t0 = performance.now(), rig = R.rig(d, raw), boot = performance.now() - t0, errs = [], gaps = []; let jump = 0, last = null, ms = [], bad = 0;
  for (let t = 0; t < R.LOOP; t += 1 / 60) {
    const f = R.features(R.demo(t)), a = performance.now(), q = rig.solve(f); ms.push(performance.now() - a);
    for (const n of rig.vars) if (!(q[n.j] >= n.lo - 1e-6 && q[n.j] <= n.hi + 1e-6)) bad++;
    if (last && t > .3) for (const k in q) jump = Math.max(jump, Math.abs(q[k] - last[k])); last = q;
    if ((t / R.HOLD) % 1 > .3 && (t / R.HOLD) % 1 < .45) { const m = rig.measure(q, f), busy = f.pinch.findIndex(v => v > .9); m.forEach(v => { if (busy < 0 && v.f) errs.push(v.off * 100); if (v.f === busy) gaps[busy] = (v.gap * 1000).toFixed(0); }); }
  }
  errs.sort((a, b) => a - b); ms.sort((a, b) => a - b); all.push(...errs); times.push(...ms);
  console.log(h.id.padEnd(20), 'vars', rig.vars.length, 'fingers', rig.fingers.map(g => g.f).join(''), 'L(mm)', rig.fingers.map(g => (g.L * 1000).toFixed(0)).join('/'), '| tip error % median', errs.length ? errs[errs.length >> 1].toFixed(1) : '-', 'p95', errs.length ? errs[Math.floor(errs.length * .95)].toFixed(1) : '-', '| pinch gap mm', gaps.slice(1).join(' '), '| largest step', jump.toFixed(2), '| ms', ms[ms.length >> 1].toFixed(2), ms[Math.floor(ms.length * .99)].toFixed(2), 'boot', boot.toFixed(0), bad ? 'OUT OF LIMITS ' + bad : '');
}
all.sort((a, b) => a - b); times.sort((a, b) => a - b);
console.log('ALL fingertip error % median', all[all.length >> 1].toFixed(1), 'p95', all[Math.floor(all.length * .95)].toFixed(1), 'solve ms median', times[times.length >> 1].toFixed(2), 'p99', times[Math.floor(times.length * .99)].toFixed(2));
