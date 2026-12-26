// URDF + STL -> data/<id>.js (web-sized, loadable from file:// too) and data/index.js
// Run: npm install && npm run build
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { XMLParser } from 'fast-xml-parser';
import { MeshoptSimplifier } from 'meshoptimizer';
import * as THREE from 'three';

const HERE = path.dirname(fileURLToPath(import.meta.url));
const SRC = process.env.HANDS_SRC || path.resolve(HERE, '../..');
const OUT = path.resolve(HERE, '../data');
const TRI_BUDGET = 60000;   // drawn triangles per hand
const CREASE = Math.cos(35 * Math.PI / 180);

// Which moving joints belong to the thumb (URDFs share no naming scheme).
const THUMB = {
  wonik_allegrov5plus: /^joint_1[2-5]_/, cmu_leaphandv1: /^1[2-5]$/, robotis_hx5d20: /joint[1-4]$/,
  'wuji_wujihandv1.1': /finger1_/, xynova_flex2: /^TH/, xynova_prima1: /^TH/, ethz_orcahandv2: /^(R-)?T-/,
  ruiyan_ryh2: /^FY1/, ruiyan_ryh5: /^mjoint/, oymotion_rohand: /^th_/,
};
// Joints that spread fingers or move the wrist: the grip slider leaves them alone.
const HOLD = /abd|mcp0|-AP|WR\d|wrist|Carpals|ltspalm|[FL]F[45]$|MF4|RF4/;
// Joints upstream of all fingers.
const PALM = /WR\d|wrist|^R-Carpals|ltspalm/;
const TUNE = fs.existsSync(path.join(HERE, 'tune.json')) ? JSON.parse(fs.readFileSync(path.join(HERE, 'tune.json'))) : {};

const arr = x => x == null ? [] : Array.isArray(x) ? x : [x];
const nums = (s, d) => s == null ? d : String(s).trim().split(/\s+/).map(Number);
const round = a => a.map(v => +v.toFixed(6));
const pose = o => ({ xyz: round(nums(o?.xyz, [0, 0, 0])), rpy: round(nums(o?.rpy, [0, 0, 0])) });
const mat = (o, s = [1, 1, 1]) => new THREE.Matrix4().compose(new THREE.Vector3(...o.xyz),
  new THREE.Quaternion().setFromEuler(new THREE.Euler(...o.rpy, 'ZYX')), new THREE.Vector3(...s));

function readSTL(file) {
  const b = fs.readFileSync(file), n = b.readUInt32LE(80);
  if (b.length !== 84 + n * 50) {
    const v = [...b.toString('latin1').matchAll(/vertex\s+(\S+)\s+(\S+)\s+(\S+)/g)].flatMap(m => [+m[1], +m[2], +m[3]]);
    if (!v.length) throw new Error('unreadable STL ' + file);
    return new Float32Array(v);
  }
  const p = new Float32Array(n * 9);
  for (let i = 0; i < n; i++) for (let k = 0; k < 9; k++) p[i * 9 + k] = b.readFloatLE(84 + i * 50 + 12 + k * 4);
  return p;
}

function weld(p) {
  const map = new Map(), pos = [], idx = [];
  for (let i = 0; i < p.length; i += 3) {
    const k = p[i] + ',' + p[i + 1] + ',' + p[i + 2];
    let j = map.get(k);
    if (j === undefined) { j = pos.length / 3; map.set(k, j); pos.push(p[i], p[i + 1], p[i + 2]); }
    idx.push(j);
  }
  const out = [];
  for (let i = 0; i < idx.length; i += 3) if (idx[i] !== idx[i + 1] && idx[i + 1] !== idx[i + 2] && idx[i] !== idx[i + 2]) out.push(idx[i], idx[i + 1], idx[i + 2]);
  return { pos: new Float32Array(pos), idx: new Uint32Array(out) };
}

// Smooth normals inside a surface, hard edges past the crease angle.
function shade({ pos, idx }) {
  const T = idx.length / 3, fn = new Float32Array(T * 3), at = Array.from({ length: pos.length / 3 }, () => []);
  const a = new THREE.Vector3(), b = new THREE.Vector3(), c = new THREE.Vector3(), un = [];
  for (let t = 0; t < T; t++) {
    a.fromArray(pos, idx[t * 3] * 3); b.fromArray(pos, idx[t * 3 + 1] * 3); c.fromArray(pos, idx[t * 3 + 2] * 3);
    b.sub(a); c.sub(a); b.cross(c); b.toArray(fn, t * 3); un.push(b.clone().normalize());
    for (let k = 0; k < 3; k++) at[idx[t * 3 + k]].push(t);
  }
  const map = new Map(), P = [], N = [], I = [];
  for (let t = 0; t < T; t++) for (let k = 0; k < 3; k++) {
    const v = idx[t * 3 + k]; c.set(0, 0, 0);
    for (const u of at[v]) if (un[u].dot(un[t]) >= CREASE) { c.x += fn[u * 3]; c.y += fn[u * 3 + 1]; c.z += fn[u * 3 + 2]; }
    c.normalize();
    const n = [c.x, c.y, c.z].map(x => Math.round((x || 0) * 127)), key = v + ':' + n;
    let j = map.get(key);
    if (j === undefined) { j = P.length / 3; map.set(key, j); P.push(pos[v * 3], pos[v * 3 + 1], pos[v * 3 + 2]); N.push(...n); }
    I.push(j);
  }
  return { P, N, I };
}

await MeshoptSimplifier.ready;
fs.mkdirSync(OUT, { recursive: true });
const index = [];

for (const line of fs.readFileSync(path.join(SRC, 'SOURCES.md'), 'utf8').split('\n')) {
  const m = line.match(/^\| (\S+) \| (.+?) \| `(.+?)` \| (.+?) \|/);
  if (!m) continue;
  const [, id, name, urdf, credit] = m;
  const robot = new XMLParser({ ignoreAttributes: false, attributeNamePrefix: '' }).parse(fs.readFileSync(path.join(SRC, urdf), 'utf8')).robot;
  const files = {};
  for (const f of fs.readdirSync(path.join(SRC, id), { recursive: true })) {
    if (!/\.stl$/i.test(f)) continue;
    const b = path.basename(f);
    if (!files[b] || /collision/.test(files[b])) files[b] = f;
  }
  // Upstream typo: the RH56F1 joint points at right_hand_index_force_sensor, the link lacks the prefix.
  if (id === 'inspire_rh56f1') for (const l of arr(robot.link)) if (l.name === 'index_force_sensor') l.name = 'right_hand_index_force_sensor';
  const mats = {};
  for (const x of arr(robot.material)) if (x.color) mats[x.name] = nums(x.color.rgba);
  const meshes = [], byFile = {}, links = {};
  for (const l of arr(robot.link)) {
    links[l.name] = { name: l.name, vis: [] };
    for (const v of arr(l.visual)) {
      const g = v.geometry?.mesh;
      if (!g) { console.log('  skipped primitive', id, l.name, JSON.stringify(v.geometry)); continue; }
      const b = g.filename.split('/').pop();
      if (byFile[b] === undefined) { byFile[b] = meshes.length; meshes.push({ file: b, ...weld(readSTL(path.join(SRC, id, files[b]))), uses: 0 }); }
      meshes[byFile[b]].uses++;
      const mt = arr(v.material)[0], rgba = mt?.color ? nums(mt.color.rgba) : mats[mt?.name];
      links[l.name].vis.push({ ...pose(v.origin), s: nums(g.scale, [1, 1, 1]), m: byFile[b], c: rgba?.slice(0, 3) });
    }
  }
  const joints = arr(robot.joint).map(j => ({
    name: String(j.name), type: j.type, parent: j.parent.link, child: j.child.link, ...pose(j.origin), axis: round(nums(j.axis?.xyz, [1, 0, 0])),
    lo: +(j.limit?.lower ?? 0), hi: +(j.limit?.upper ?? 0),
    mimic: j.mimic && [String(j.mimic.joint), +(j.mimic.multiplier ?? 1), +(j.mimic.offset ?? 0)],
  }));
  // Joint zero offsets that a URDF lost (see tune.json): shift the limits so that zero is the drawn pose.
  for (const [k, ref] of Object.entries(TUNE[id]?.ref || {})) { const j = joints.find(j => j.name === k); if (!j) throw new Error(id + ': no joint ' + k); j.lo -= ref; j.hi -= ref; }
  const kids = n => joints.filter(j => j.parent === n);
  const count = n => 1 + kids(n).reduce((s, j) => s + count(j.child), 0);
  const root = Object.keys(links).filter(n => !joints.some(j => j.child === n)).sort((a, b) => count(b) - count(a))[0];

  // Flat, parent-first node list.
  const thumb = THUMB[id] || /thumb/i, tune = TUNE[id] || {}, nodes = [];
  (function walk(link, parent, j) {
    const moving = j && j.type !== 'fixed', n = { p: parent, v: links[link].vis };
    if (j) { n.xyz = j.xyz; n.rpy = j.rpy; }
    if (moving) {
      const isThumb = thumb.test(j.name), lo = j.lo, hi = j.hi, span = hi - lo;
      n.j = j.name; n.t = j.type === 'prismatic' ? 'p' : 'r'; n.a = j.axis; n.th = isThumb;
      n.rest = j.type === 'continuous' ? 0 : Math.min(hi, Math.max(lo, 0));
      n.grip = n.rest;
      if (j.mimic) n.mimic = j.mimic;
      else if (id !== 'oymotion_rohand' && span > 0 && Math.abs(lo + hi) > 0.15 * span && (isThumb || !HOLD.test(j.name)))
        n.grip = (Math.abs(hi) >= Math.abs(lo) ? hi : lo) * (isThumb ? tune.thumb ?? 0.5 : tune.finger ?? 0.85);
      if (tune.grip?.[j.name] !== undefined) n.grip = tune.grip[j.name];
      if (tune.rest?.[j.name] !== undefined) n.rest = tune.rest[j.name];
      n.lim = [lo, hi];
      n.dof = !j.mimic && j.type !== 'continuous' && span > 0;
    }
    const i = nodes.push(n) - 1;
    for (const k of kids(link)) walk(k.child, i, k);
  })(root, -1, null);

  // Forward kinematics, used to find which way the fingers point and curl.
  const fk = g => {
    const q = {}, val = n => q[n.j] ??= n.mimic ? n.mimic[1] * val(nodes.find(k => k.j === n.mimic[0])) + n.mimic[2] : n.rest + (n.grip - n.rest) * g;
    const W = [];
    nodes.forEach((n, i) => {
      const M = n.xyz ? mat(n) : new THREE.Matrix4();
      if (n.j) {
        const ax = new THREE.Vector3(...n.a).normalize(), v = val(n);
        M.multiply(n.t === 'p' ? new THREE.Matrix4().makeTranslation(ax.multiplyScalar(v)) : new THREE.Matrix4().makeRotationAxis(ax, v));
      }
      W[i] = n.p < 0 ? M : W[n.p].clone().multiply(M);
    });
    return W;
  };
  const meshMid = meshes.map(x => new THREE.Box3().setFromBufferAttribute(new THREE.BufferAttribute(x.pos, 3)).getCenter(new THREE.Vector3()));
  const mid = (n, W) => { const c = new THREE.Vector3(); n.v.forEach(v => c.add(meshMid[v.m].clone().applyMatrix4(mat(v, v.s)).applyMatrix4(W))); return c.divideScalar(n.v.length || 1); };
  const W0 = fk(0), W1 = fk(0.3), up = new THREE.Vector3(), palm = new THREE.Vector3();
  nodes.forEach((n, i) => {
    if (nodes.some(k => k.p === i && (k.v.length || nodes.some(q => q.p === nodes.indexOf(k)))) || !n.v.length) return;
    let base = -1, isThumb = false;
    for (let k = i; k >= 0; k = nodes[k].p) if (nodes[k].j) { if (nodes[k].th) isThumb = true; if (!PALM.test(nodes[k].j)) base = k; }
    if (base < 0 || isThumb) return;
    const t0 = mid(n, W0[i]);
    up.add(t0.clone().sub(new THREE.Vector3().setFromMatrixPosition(W0[base])).normalize());
    palm.add(mid(n, W1[i]).sub(t0));
  });
  if (tune.up) up.set(...tune.up);
  if (tune.palm) palm.set(...tune.palm);
  up.normalize(); palm.addScaledVector(up, -palm.dot(up)).normalize();
  const side = up.clone().cross(palm);
  const canon = new THREE.Quaternion().setFromRotationMatrix(new THREE.Matrix4().makeBasis(side, up, palm).transpose());

  // Per-joint sliders: which finger (0 thumb, 1-4 from the thumb outwards, 5 wrist/palm), a label, and the limits.
  const chain = i => { const c = []; for (let k = i; k >= 0; k = nodes[k].p) if (nodes[k].j && !PALM.test(nodes[k].j)) c.unshift(k); return c; };
  const ctl = nodes.map((n, i) => i).filter(i => nodes[i].dof && nodes[i].t === 'r'), fingers = {}, palmJ = [];
  for (const i of ctl) PALM.test(nodes[i].j) ? palmJ.push(i) : (fingers[nodes[i].th ? 'thumb' : chain(i)[0]] ??= []).push(i);
  const x = base => { let s = 0, c = 0; nodes.forEach((n, i) => { if (n.v.length && chain(i)[0] === +base) { s += mid(n, W0[i]).dot(side); c++; } }); return s / c; };
  const order = Object.keys(fingers).filter(k => k !== 'thumb').map(k => [k, x(k)]).sort((a, b) => b[1] - a[1]).map(a => a[0]);
  const tag = (i, f, l) => Object.assign(nodes[i], { f, l, lo: +nodes[i].lim[0].toFixed(5), hi: +nodes[i].lim[1].toFixed(5) });
  const axis = i => new THREE.Vector3(...nodes[i].a).normalize().transformDirection(W0[i]);
  (fingers.thumb || []).forEach((i, k, t) => { const e = t.length - 1 - k; tag(i, 0, e === 0 && k ? 'Tip joint' : t.length === 5 && k > 1 ? 'Middle ' + (k - 1) : e === 1 && k ? 'Middle joint' : t.length > 3 ? 'Base ' + (k + 1) : 'Base'); });
  order.forEach((key, o) => {
    const other = i => /^LF5$|CMC/.test(nodes[i].j) ? 'Palm bend' : Math.abs(axis(i).dot(palm)) > 0.7 ? 'Spread' : Math.abs(axis(i).dot(up)) > 0.7 ? 'Twist' : '';
    const flex = fingers[key].filter(i => !other(i));
    const names = { 1: ['Bend'], 2: ['Base bend', 'Tip bend'], 3: ['Base bend', 'Middle bend', 'Tip bend'] }[flex.length] || [];
    for (const i of fingers[key]) tag(i, o + 1, other(i) || (names[flex.indexOf(i)] ?? 'Bend ' + (flex.indexOf(i) + 1)));
  });
  for (const i of palmJ) tag(i, 5, /ltspalm/.test(nodes[i].j) ? 'Palm fold' : Math.abs(axis(i).dot(palm)) < 0.7 ? 'Wrist bend' : 'Wrist side');
  console.log('  ', ctl.map(i => nodes[i].f + ':' + nodes[i].l + '=' + nodes[i].j.slice(0, 26)).join(' | '));

  // Simplify, shade, quantise.
  const drawn = meshes.reduce((s, x) => s + x.uses * x.idx.length / 3, 0), ratio = Math.min(1, TRI_BUDGET / drawn);
  const chunks = []; let off = 0, tris = 0;
  const push = ta => { const b = Buffer.from(ta.buffer, ta.byteOffset, ta.byteLength), pad = Buffer.alloc((4 - b.length % 4) % 4), o = off; chunks.push(b, pad); off += b.length + pad.length; return o; };
  const outMeshes = meshes.map(x => {
    let idx = x.idx;
    if (ratio < 1) [idx] = MeshoptSimplifier.simplify(x.idx, x.pos, 3, Math.min(x.idx.length / 3, Math.max(300, Math.floor(x.idx.length / 3 * ratio))) * 3, 0.02, []);
    const { P, N, I } = shade({ pos: x.pos, idx });
    tris += I.length / 3 * x.uses;
    const lo = [Infinity, Infinity, Infinity], hi = [-Infinity, -Infinity, -Infinity];
    P.forEach((v, i) => { lo[i % 3] = Math.min(lo[i % 3], v); hi[i % 3] = Math.max(hi[i % 3], v); });
    const size = Math.max(hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]) || 1, n = P.length / 3;
    return { n, k: I.length, lo, size, p: push(Uint16Array.from(P, (v, i) => Math.round((v - lo[i % 3]) / size * 65535))),
      nr: push(Int8Array.from(N)), i: push(n > 65535 ? Uint32Array.from(I) : Uint16Array.from(I)), w: n > 65535 ? 4 : 2 };
  });
  const [, maker, lic] = credit.match(/Robot description by (.+?) · Licensed under (.+)/);
  const info = { id, name, maker, license: lic, dof: nodes.filter(n => n.dof).length, joints: nodes.filter(n => n.j).length,
    meshes: meshes.length, tris: Math.round(drawn), urdf, grip: nodes.some(n => n.grip !== n.rest) };
  index.push(info);
  const data = { canon: round(canon.toArray()), nodes: nodes.map(({ dof, th, lim, ...n }) => n), meshes: outMeshes, bin: Buffer.concat(chunks).toString('base64') };
  fs.writeFileSync(path.join(OUT, id + '.js'), '(window.HAND_DATA??={})[' + JSON.stringify(id) + ']=' + JSON.stringify(data) + ';\n');
  console.log(id.padEnd(22), 'dof', info.dof, 'tris', Math.round(drawn), '->', tris, 'MB', (fs.statSync(path.join(OUT, id + '.js')).size / 1e6).toFixed(2));
}
fs.writeFileSync(path.join(OUT, 'index.js'), 'window.HANDS=[\n' + index.map(x => JSON.stringify(x)).join(',\n') + '\n];\n');
