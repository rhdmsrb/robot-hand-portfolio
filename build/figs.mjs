// Renders data/figs: the same pinch on five hands, plus the input skeleton.
import puppeteer from 'puppeteer-core'; import fs from 'node:fs'; import { fileURLToPath, pathToFileURL } from 'node:url';
const root = fileURLToPath(new URL('..', import.meta.url)), at = +(process.argv[2] || 7.7), out = process.argv[3] || root + 'data/figs/';
const ids = (process.argv[4] || 'wuji_wujihandv2,sharpa_wave,cmu_leaphandv1,ethz_orcahandv2,brainco_revo2').split(',');
const b = await puppeteer.launch({ executablePath: '/Applications/Google Chrome.app/Contents/MacOS/Google Chrome', args: ['--enable-unsafe-swiftshader', '--allow-file-access-from-files'] });
const p = await b.newPage(); p.on('pageerror', e => console.log('ERR', e.message)); await p.goto(pathToFileURL(root + 'index.html').href + '?lang=ko'); await p.waitForFunction(() => window.shoot); await new Promise(r => setTimeout(r, 1500));
fs.mkdirSync(out, { recursive: true }); const save = (n, u) => fs.writeFileSync(out + n + '.webp', Buffer.from(u.split(',')[1], 'base64'));
for (const id of ids) save(id.replace(/[^a-z0-9]+/gi, '-'), await p.evaluate((id, at) => window.shoot(id, { yaw: -34, pitch: 6, roll: 0, grip: 0 }, 480, false, at), id, at));
save('input', await p.evaluate(at => {
  const c = document.createElement('canvas'); c.width = c.height = 480; const x = c.getContext('2d'), q = RETARGET.demo(at).map(v => [240 + v[0] * 2100, 430 - v[1] * 2100]);
  x.lineWidth = 4; x.lineCap = x.lineJoin = 'round'; x.strokeStyle = x.fillStyle = '#141414'; x.beginPath();
  for (const l of [...RETARGET.CHAIN.map(l => l[0] === 1 ? [0, ...l] : l), [0, 5, 9, 13, 17, 0]]) l.forEach((n, i) => i ? x.lineTo(...q[n]) : x.moveTo(...q[n]));
  x.stroke(); for (const v of q) { x.beginPath(); x.arc(...v, 7, 0, 7); x.fill(); } return c.toDataURL('image/webp', .9);
}, at));
b.process().kill('SIGKILL'); process.exit(0);
