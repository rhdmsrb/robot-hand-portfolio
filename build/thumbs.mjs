// Renders data/thumbs/*.webp through index.html in the installed Chrome.
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath, pathToFileURL } from 'node:url';
import puppeteer from 'puppeteer-core';
const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..'), OUT = path.join(ROOT, 'data/thumbs');
fs.mkdirSync(OUT, { recursive: true });
const browser = await puppeteer.launch({ executablePath: process.env.CHROME || '/Applications/Google Chrome.app/Contents/MacOS/Google Chrome', args: ['--enable-unsafe-swiftshader'] });
const page = await browser.newPage();
page.on('pageerror', e => console.log('page error', e.message));
await page.goto(pathToFileURL(path.join(ROOT, 'index.html')).href);
await page.waitForFunction('window.shoot', { polling: 200 });
for (const id of await page.evaluate('HANDS.map(h=>h.id)')) {
  const url = await page.evaluate(id => shoot(id, { yaw: -28, pitch: 12, roll: 0, grip: 0 }, 480), id);
  fs.writeFileSync(path.join(OUT, id.replace(/[^a-z0-9]+/gi, '-') + '.webp'), Buffer.from(url.split(',')[1], 'base64'));
}
browser.process().kill();
process.exit(0);
