"""Grasp test in MuJoCo: does a retargeted human grasp actually hold an object?

Each hand closes on an object from many start positions, driven by the joint angles that retarget.js
gives for one human closing motion. Then gravity pulls from six sides, harder at each level.

  python grasp.py IN_DIR OUT.json [hand ...] [--open] [--friction 0.8] [--force 5] [--step 0.002]
"""
import json, sys, os, argparse, itertools
from multiprocessing import Pool
import numpy as np, mujoco

FORCE = 5.0         # N, fingertip force every joint can produce: the same for all hands
LEVELS = [1, 2, 4, 8]  # g
G = 9.81
OBJECTS = {  # MuJoCo half sizes in metres, mass in kg, motion
    'can':  dict(type='cylinder', size=[.033, .0575], mass=.35, move='power'),
    'ball': dict(type='sphere', size=[.0335], mass=.058, move='power'),
    'box':  dict(type='box', size=[.045, .03, .02], mass=.2, move='power'),
    'cube': dict(type='box', size=[.015, .015, .015], mass=.03, move='pinch'),
}
wxyz = lambda q: [q[3], q[0], q[1], q[2]]
DRIVEN = set()
fixed = lambda b: 'j' in b and not b.get('mimic') and b['j'] not in DRIVEN
moves = lambda b: 'j' in b and not fixed(b)


def locked(b):
    q, r, v = np.array(wxyz(b['quat'])), np.zeros(4), b.get('rest', 0); a = np.array(b['a']) / np.linalg.norm(b['a']); p = np.array(b['xyz'], float)
    if b['t'] == 'p': s = np.zeros(3); mujoco.mju_rotVecQuat(s, a * v, q); return p + s, q
    mujoco.mju_axisAngle2Quat(r, a, v); out = np.zeros(4); mujoco.mju_mulQuat(out, q, r); return p, out


def build(hand, obj, friction, force=FORCE, step=.002):
    DRIVEN.clear(); DRIVEN.update(hand['vars']); s = mujoco.MjSpec()
    s.option.timestep = step; s.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    s.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC; s.option.impratio = 10; s.option.gravity = [0, 0, 0]
    s.compiler.autolimits = True; s.compiler.degree = False
    made = []
    for i, b in enumerate(hand['bodies']):
        parent = s.worldbody if b['p'] < 0 else made[b['p']]
        o = parent.add_body(name=f'b{i}', pos=b['xyz'], quat=wxyz(b['quat'])); made.append(o)
        # Wrists are not part of the grasp motion, so they are locked at rest.
        if fixed(b): o.pos, o.quat = locked(b)
        elif 'j' in b:
            slide = b['t'] == 'p'
            o.add_joint(name=b['j'], type=mujoco.mjtJoint.mjJNT_SLIDE if slide else mujoco.mjtJoint.mjJNT_HINGE, axis=b['a'],
                        range=[b.get('lo') if b.get('lo') is not None else -3.2, b.get('hi') if b.get('hi') is not None else 3.2], limited=0 if b.get('mimic') else 1, armature=5e-4, damping=.02)
        for k, pts in enumerate(b['geoms']):
            p = np.array(pts).reshape(-1, 3)
            if len(p) < 4 or np.linalg.matrix_rank(p - p.mean(0), tol=1e-5) < 3: continue
            m = s.add_mesh(name=f'm{i}_{k}'); m.uservert = p.flatten(); m.inertia = mujoco.mjtMeshInertia.mjMESH_INERTIA_CONVEX
            o.add_geom(type=mujoco.mjtGeom.mjGEOM_MESH, meshname=m.name, density=600, friction=[friction, .005, .0001], condim=4)
        if moves(b) and not o.first_geom(): o.add_geom(type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[.004], density=600, contype=0, conaffinity=0)
    for b in hand['bodies']:
        if b.get('mimic'):
            e = s.add_equality(type=mujoco.mjtEq.mjEQ_JOINT, name1=b['j'], name2=b['mimic'][0]); e.data[0] = b['mimic'][2]; e.data[1] = b['mimic'][1]
            e.solref = [.004, 1]
    for j in hand['vars']:
        s.add_actuator(name=j, target=j, trntype=mujoco.mjtTrn.mjTRN_JOINT)
    b = s.worldbody.add_body(name='object'); b.add_freejoint()
    b.add_geom(name='object', type=getattr(mujoco.mjtGeom, 'mjGEOM_' + obj['type'].upper()), size=obj['size'] + [0] * (3 - len(obj['size'])), mass=obj['mass'], friction=[friction, .005, .0001], condim=4)
    m = s.compile(); d = mujoco.MjData(m)
    # Torque limits: FORCE at the fingertip, so the lever arm of each joint sets its torque.
    q = dict(zip(hand['vars'], hand['moves']['power'][0][0])); pose(m, d, hand, q); mujoco.mj_kinematics(m, d)
    tip = {f['f']: d.body(f"b{f['top']}").xpos + d.body(f"b{f['top']}").xmat.reshape(3, 3) @ f['tip'] for f in hand['fingers']}
    finger = {b['j']: b['f'] for b in hand['bodies'] if moves(b) and 'f' in b}
    for a, j in enumerate(hand['vars']):
        arm = np.linalg.norm(tip[finger[j]] - d.joint(j).xanchor); t = force * max(arm, .02); kp = t / .1
        m.actuator_gaintype[a] = mujoco.mjtGain.mjGAIN_FIXED; m.actuator_gainprm[a, 0] = kp
        m.actuator_biastype[a] = mujoco.mjtBias.mjBIAS_AFFINE; m.actuator_biasprm[a, :3] = [0, -kp, -2 * np.sqrt(kp * 8e-4)]
        m.actuator_forcelimited[a] = 1; m.actuator_forcerange[a] = [-t, t]
    m.body_gravcomp[1:m.body('object').id] = 1
    return m, d, tip


def pose(m, d, hand, q):
    by = {b['j']: b for b in hand['bodies'] if 'j' in b}
    value = lambda b: b['mimic'][1] * value(by[b['mimic'][0]]) + b['mimic'][2] if b.get('mimic') else q.get(b['j'], b.get('rest', 0))
    for b in hand['bodies']:
        if moves(b):
            d.joint(b['j']).qpos[0] = value(b)


def skip_built_in_overlaps(m, d, hand):
    """Hulls that already touch in the open hand are the design, not a collision: ignore those pairs."""
    pose(m, d, hand, dict(zip(hand['vars'], hand['moves']['power'][0][0]))); d.joint(m.joint(m.body('object').jntadr[0]).id).qpos[:3] = [0, 0, 5]
    old = m.opt.disableflags; mujoco.mj_forward(m, d)
    return {tuple(sorted((c.geom1, c.geom2))) for c in d.contact[:d.ncon]}


def trial(m, d, hand, obj, path, pos, quat, still, record=None):
    ob = m.body('object').id; adr = m.jnt_qposadr[m.body_jntadr[ob]]; vadr = m.jnt_dofadr[m.body_jntadr[ob]]; og = m.geom('object').id
    path = np.array(path); mujoco.mj_resetData(m, d); m.opt.gravity[:] = 0
    pose(m, d, hand, dict(zip(hand['vars'], path[0]))); d.qpos[adr:adr + 3] = pos; d.qpos[adr + 3:adr + 7] = quat; d.ctrl[:] = path[0]
    def run(sec, each=None):
        for _ in range(int(sec / m.opt.timestep)):
            if each: each()
            mujoco.mj_step(m, d)
            if record is not None and len(record['t']) * (1 / 30) <= d.time: record['t'].append(d.time); record['q'].append(d.qpos.copy()); record['g'].append(m.opt.gravity.copy())
            if not np.isfinite(d.qpos).all() or np.abs(d.qvel).max() > 1e3: return False
        return True
    # Close for one second. Slow thick air keeps the free object from flying off at first touch.
    def close():
        k = 0 if still else min(1, d.time / 1.0) * (len(path) - 1); i = min(int(k), len(path) - 2); d.ctrl[:] = path[i] + (path[i + 1] - path[i]) * (k - i)
        d.qfrc_applied[vadr:vadr + 3] = -obj['mass'] * 25 * d.qvel[vadr:vadr + 3]; d.qfrc_applied[vadr + 3:vadr + 6] = -obj['mass'] * 25 * 4e-4 * d.qvel[vadr + 3:vadr + 6]
    if not run(1.3, close): return -1
    d.qfrc_applied[:] = 0; home = d.qpos[adr:adr + 3].copy()
    if np.linalg.norm(home - pos) > .06: return 0
    best = 0
    for level in LEVELS:
        for way in ((0, 0, -1), (0, 0, 1), (0, -1, 0), (0, 1, 0), (-1, 0, 0), (1, 0, 0)):
            m.opt.gravity[:] = np.array(way) * G * level
            if not run(.4): return -1
            if np.linalg.norm(d.qpos[adr:adr + 3] - home) > .03: return best
        best = level
    return best


def places(m, d, hand, obj, path):
    """Start positions: a grid over the palm for power grasps, around the thumb-index gap for pinches."""
    ob = m.body('object').id; adr = m.jnt_qposadr[m.body_jntadr[ob]]; og = m.geom('object').id
    pose(m, d, hand, dict(zip(hand['vars'], path[0]))); mujoco.mj_kinematics(m, d)
    base = np.array([d.body(f"b{f['base']}").xpos for f in hand['fingers'] if f['f']]); L = np.mean([f['L'] for f in hand['fingers'] if f['f']]); out = []
    def hits(p, q):
        d.qpos[adr:adr + 3] = p; d.qpos[adr + 3:adr + 7] = q; mujoco.mj_forward(m, d); return any(og in (c.geom1, c.geom2) and c.dist < 0 for c in d.contact[:d.ncon])
    if obj['move'] == 'power':
        q = [.70710678, 0, .70710678, 0] if obj['type'] == 'cylinder' else [1, 0, 0, 0]  # long side across the palm
        for y, x, gap in itertools.product(np.linspace(-.3, .3, 6), (-.008, .008), (.001, .012)):
            p = np.array([base[:, 0].mean() + x, base[:, 1].mean() + y * L, -.02])
            while hits(p, q) and p[2] < .2: p[2] += .002
            if not hits(p + [0, 0, gap], q): out.append((p + [0, 0, gap], q))
    else:
        # Put the cube where thumb and index will meet: the point on the path where they are a cube apart.
        at = lambda f: (d.body(f"b{f['top']}").xpos + d.body(f"b{f['top']}").xmat.reshape(3, 3) @ f['tip']).copy()
        fs = {f['f']: f for f in hand['fingers']}; near = None
        for row in path:
            pose(m, d, hand, dict(zip(hand['vars'], row))); mujoco.mj_kinematics(m, d); a, b = at(fs[0]), at(fs[1]); w = np.linalg.norm(b - a)
            if near is None or w < near[0]: near = (w, a, b)
            if w < 2 * obj['size'][2] + .012: break
        _, a, b = near; z = (b - a) / np.linalg.norm(b - a); x = np.cross([0, 1, 0], z); x /= np.linalg.norm(x); y = np.cross(z, x)
        q = np.zeros(4); mujoco.mju_mat2Quat(q, np.stack([x, y, z], 1).flatten()); pose(m, d, hand, dict(zip(hand['vars'], path[0])))
        for i, j, k in itertools.product((-.008, 0, .008), (-.01, 0, .01), (-.004, .004)):
            p = (a + b) / 2 + i * x + j * y + k * z
            if not hits(p, q): out.append((p, q))  # it must fit between the open fingers
    return out


def job(a):
    file, name, friction, still, force, step, version = a; hand = json.load(open(file)); obj = OBJECTS[name]; path = hand['moves'][obj['move']][version]
    m, d, tip = build(hand, obj, friction, force, step)
    skip = skip_built_in_overlaps(m, d, hand)
    if skip:  # rebuild with those pairs excluded
        pairs = {tuple(sorted((m.geom_bodyid[a], m.geom_bodyid[b]))) for a, b in skip}
        m, d, tip = build_with(hand, obj, friction, pairs, force, step)
    spots = places(m, d, hand, obj, path); got = [trial(m, d, hand, obj, path, p, q, still) for p, q in spots]; replay = None
    if got and max(got) > 0:  # of the equally strong starts keep the most central one for replay
        top = [i for i, g in enumerate(got) if g == max(got)]; best = min(top, key=lambda i: np.linalg.norm(spots[i][0] - np.mean([spots[j][0] for j in top], 0)))
        rec = dict(t=[], q=[], g=[]); trial(m, d, hand, obj, path, *spots[best], still, rec)
        replay = dict(joints=[m.joint(j).name for j in range(m.njnt)][:-1], q=[[round(float(v), 4) for v in r] for r in rec['q']], g=[[round(float(v / G), 1) for v in r] for r in rec['g']])
    return hand['id'], name, version, got, replay


def share(v): return sum(g >= 1 for g in v) / len(v) if v else 0


def summary(runs):
    """held: share of all starts held, over all versions. best: the same for the hand's best version, which is
    chosen on every other start and scored on the rest, then the other way round."""
    every = [g for v in runs.values() for g in v['got']]; fold = []
    for k in (0, 1):
        pick = max(runs, key=lambda v: share(runs[v]['got'][k::2])); fold.append(share(runs[pick]['got'][1 - k::2]))
    top = max(runs, key=lambda v: (share(runs[v]['got']), max(runs[v]['got'], default=0)))
    return dict(held=round(share(every), 3), best=round(sum(fold) / 2, 3), of=len(every), level=max(every, default=0), bad=sum(g < 0 for g in every), versions=[round(share(runs[v]['got']), 3) for v in sorted(runs)], replay=runs[top]['replay'])


def build_with(hand, obj, friction, pairs, force=FORCE, step=.002):
    orig = mujoco.MjSpec.compile
    def patched(s):
        for a, b in pairs: s.add_exclude(bodyname1=f'b{a - 1}', bodyname2=f'b{b - 1}')
        return orig(s)
    mujoco.MjSpec.compile = patched
    try: return build(hand, obj, friction, force, step)
    finally: mujoco.MjSpec.compile = orig


if __name__ == '__main__':
    ap = argparse.ArgumentParser(); ap.add_argument('src'); ap.add_argument('out'); ap.add_argument('hands', nargs='*'); ap.add_argument('--open', action='store_true'); ap.add_argument('--friction', type=float, default=.8); ap.add_argument('--force', type=float, default=5); ap.add_argument('--step', type=float, default=.002); ap.add_argument('--versions', type=int, default=12); o = ap.parse_args()
    ids = o.hands or sorted(f[:-5] for f in os.listdir(o.src) if f.endswith('.json'))
    raw = {}
    with Pool() as pool:
        for h, n, v, got, replay in pool.imap_unordered(job, [(os.path.join(o.src, i + '.json'), n, o.friction, o.open, o.force, o.step, v) for i in ids for n in OBJECTS for v in range(o.versions)]):
            raw.setdefault(h, {}).setdefault(n, {})[v] = dict(got=got, replay=replay)
    out = {h: {n: summary(raw[h][n]) for n in OBJECTS} for h in raw}
    for h in sorted(out, key=lambda h: -sum(out[h][n]['held'] for n in OBJECTS)):
        print(f'{h:22}' + ''.join(f"{n} {out[h][n]['held']:4.0%} best {out[h][n]['best']:4.0%} {out[h][n]['level']}g{'!' + str(out[h][n]['bad']) if out[h][n]['bad'] else ''}   " for n in OBJECTS))
    json.dump(out, open(o.out, 'w'), separators=(',', ':'))
