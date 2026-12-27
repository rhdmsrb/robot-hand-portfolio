"""Grasp test in MuJoCo: does a retargeted human grasp actually hold an object?

Each hand closes on an object from many start positions, driven by the joint angles that retarget.js
gives for one human closing motion. Then gravity pulls from six sides, harder at each level. A try fails when the
object moves more than 3 cm from where closing left it. How far it moves while closing does not matter.

  python grasp.py IN_DIR OUT.json [hand ...] [--open] [--friction 0.8] [--force 5] [--step 0.002] [--touch | --regrasp]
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


class Touch:
    """Closes the same motion by feel. It knows only what sensors in the hand could tell it: joint angles, and where
    and how hard each finger link and the palm is touched, and slip. It is never told the object's shape, weight or position.

    pose:  the joints of a finger that carry a touch stop and let go of their push; joints further out keep closing
           around the object. Once two sides have touched for `wait` seconds, all joints tighten towards the closed pose.
    force: tightening starts at `light` N and grows only while a contact slips. The torque limits stay the same."""
    P = dict(rate=.01, feel=.05, light=1., grow=.3, slip=.01, wait=.1, speed=1.5, delay=0, pose=1)

    def __init__(self, m, d, hand, path, **kw):
        self.m, self.d, self.path, self.p = m, d, path, {**self.P, **kw}; P = self.p; n = len(hand['vars']); by = {b['j']: b for b in hand['bodies'] if 'j' in b}
        self.T = np.zeros((m.nv, n)); idx = {j: a for a, j in enumerate(hand['vars'])}
        def root(b, k=1.):
            return root(by[b['mimic'][0]], k * b['mimic'][1]) if b.get('mimic') else (b['j'], k)
        for b in hand['bodies']:
            if moves(b):
                j, k = root(b)
                if j in idx: self.T[m.joint(b['j']).dofadr[0], idx[j]] = k
        self.og = m.geom('object').id; self.side = {}
        for i, b in enumerate(hand['bodies']):
            self.side[m.body(f'b{i}').id] = b['f'] if 'f' in b and b['f'] is not None else -1
        self.lo, self.hi = m.jnt_range[[m.joint(j).id for j in hand['vars']]].T
        self.fing = np.array([by[j]['f'] if by[j].get('f') is not None else -1 for j in hand['vars']])
        self.r = path[0].copy(); self.k = 0.; self.grip = P['light']; self.next = 0.; self.past = []; self.on = False; self.first = 0.; self.held = np.zeros(n, bool); self.t0 = 0.

    def feel(self):
        """Contacts by finger (-1 is the palm): total force, mean point, slip speed and the joints that carry them."""
        m, d = self.m, self.d; out = {}; f = np.zeros(6); J = np.zeros((3, m.nv)); Jo = np.zeros((3, m.nv))
        for i in range(d.ncon):
            c = d.contact[i]
            if self.og not in (c.geom1, c.geom2): continue
            mujoco.mj_contactForce(m, d, i, f)
            if f[0] < self.p['feel']: continue
            first = c.geom1 == self.og; b = m.geom_bodyid[c.geom2 if first else c.geom1]; R = c.frame.reshape(3, 3); push = R.T @ f[:3] * (-1 if first else 1)  # force on the object
            mujoco.mj_jac(m, d, J, None, c.pos, b); mujoco.mj_jac(m, d, Jo, None, c.pos, m.geom_bodyid[self.og]); v = R @ (J - Jo) @ d.qvel
            s = out.setdefault(self.side[b], dict(w=0., x=np.zeros(3), F=np.zeros(3), J=np.zeros((3, self.T.shape[1])), slip=0.)); w = f[0]
            s['w'] += w; s['x'] += w * c.pos; s['F'] += push; s['J'] += w * (J @ self.T); s['slip'] = max(s['slip'], np.linalg.norm(v[1:]))
        for s in out.values(): s['x'] /= s['w']; s['J'] /= s['w']
        return out

    def __call__(self):
        d, P = self.d, self.p
        if d.time < self.next - 1e-9: return
        dt = P['rate']; self.next += dt; path = self.path; n = len(path) - 1; self.past.append(self.feel()); now = self.past[max(0, len(self.past) - 1 - P['delay'])]
        t = d.time - self.t0; k = min(n, t / 1.0 * n); at = lambda k: path[min(int(k), n - 1)] + (path[min(int(k), n - 1) + 1] - path[min(int(k), n - 1)]) * (k - min(int(k), n - 1))
        go = at(k) - at(self.k); self.k = k
        hold = np.zeros(len(self.r), bool)
        for f, s in now.items():
            if f >= 0: hold |= (np.abs(s['J']).max(0) > 1e-4) & (self.fing == f)
        q = d.actuator_length.copy(); sides = (0 in now) + any(f > 0 for f in now) + (-1 in now)
        if not P['pose']: hold[:] = False
        self.r = np.where(hold & ~self.held, q, self.r); self.held = hold
        if sides < 2: self.first = t
        if sides > 1 and (t >= 1 or t > self.first + P['wait'] or set(self.fing) - {-1} <= set(now)): self.on = True
        if not self.on: self.r = np.clip(np.where(hold, self.r, self.r + go), self.lo, self.hi)
        else:
            if now and max(s['slip'] for s in now.values()) > P['slip']: self.grip = min(FORCE, self.grip * (1 + P['grow'] * dt / .05))
            cap = .1 * self.grip / FORCE; step = P['speed'] * dt  # an error of .1 rad asks for the full torque
            self.r = np.clip(self.r + np.clip(q + np.clip(path[-1] - q, -cap, cap) - self.r, -step, step), self.lo - .1, self.hi + .1)
        d.ctrl[:] = self.r


class Regrasp(Touch):
    """Touch, plus a second chance. A lost object usually lies on top of the closed fist, so closing again on the spot
    misses again. When nothing is felt for `lost` seconds the hand backs off, opens, moves so that the place where it
    last felt the object is where the motion closes, and closes again. In a power grasp it moves in until the palm touches.

    It still knows only its own joints and what it touched. The arm is ideal: it moves the open hand without shaking."""
    P = {**Touch.P, **dict(tries=3, lost=.15, clear=.05, reach=.06, side=.04, speed_arm=.15, reopen=6., deep=.03, aim=.1)}

    def __init__(self, m, d, hand, path, move, **kw):
        super().__init__(m, d, hand, path, **kw); self.pinch = move == 'pinch'; self.state = self.count = 0; self.none = self.sure = 0.; self.felt = None; self.arm = None; self.plan = []
        keep = d.qpos.copy(); fs = {f['f']: f for f in hand['fingers']}; tip = lambda f: d.body(f"b{f['top']}").xpos + d.body(f"b{f['top']}").xmat.reshape(3, 3) @ f['tip']; best = None
        mujoco.mj_kinematics(m, d); far = [f for f in hand['fingers'] if f['f']]; self.goal = np.mean([d.body(f"b{f['base']}").xpos for f in far], 0) + [0, self.p['aim'] * np.mean([f['L'] for f in far]), 0]
        if self.pinch:  # where thumb and index finger meet
            for row in path:
                pose(m, d, hand, dict(zip(hand['vars'], row))); mujoco.mj_kinematics(m, d); a, b = tip(fs[0]), tip(fs[1]); w = np.linalg.norm(b - a)
                if best is None or w < best: best = w; self.goal = (a + b) / 2
        d.qpos[:] = keep; mujoco.mj_kinematics(m, d)

    def ready(self): return self.state < 2 and (self.sure > .2 or self.count >= self.p['tries']) and self.d.time - self.t0 >= 1.3

    def __call__(self):
        d, P = self.d, self.p
        if d.time < self.next - 1e-9: return
        if self.state == 2: return self.recover()
        self.arm = None; super().__call__(); now = self.past[max(0, len(self.past) - 1 - P['delay'])]; self.state = int(self.on)
        if now:
            F = sum(s['F'] for s in now.values()); w = sum(s['w'] for s in now.values()); self.felt = sum(s['w'] * s['x'] for s in now.values()) / w + P['deep'] * (.5 if self.pinch else 1) * F / max(np.linalg.norm(F), 1e-9) * (np.linalg.norm(F) > .3 * w)
            self.none = 0.; self.sure += P['rate']
        else: self.none += P['rate']; self.sure = 0.
        if self.none > P['lost'] and d.time - self.t0 > 1 and self.count < P['tries'] and self.felt is not None:
            by = np.clip(self.felt - self.goal, -P['side'], P['side']); self.state = 2; self.count += 1; self.gone = 0.
            back = np.array([0, 0, -P['clear']])
            self.plan = [('go', back), ('open',), ('go', by - back)] if self.pinch else [('go', back), ('open',), ('go', by * [1, 1, 0]), ('feel', P['clear'] + P['reach'])]

    def recover(self):
        """Hand movement is given as the speed of the hand; the simulation moves the object the other way."""
        d, P = self.d, self.p; self.next += P['rate']; self.past.append(self.feel()); now = self.past[max(0, len(self.past) - 1 - P['delay'])]; step = self.plan[0]; self.arm = np.zeros(3); done = False
        if step[0] == 'open':
            s = P['reopen'] * P['rate']; self.r = self.r + np.clip(self.path[0] - self.r, -s, s); self.gone += P['rate']; done = np.abs(self.r - self.path[0]).max() < 1e-3 and np.abs(d.actuator_length - self.path[0]).max() < .1 or self.gone > .8
        elif step[0] == 'go':
            far = np.linalg.norm(step[1]); s = min(far, P['speed_arm'] * P['rate']); self.arm = step[1] / max(far, 1e-9) * s / P['rate']; self.plan[0] = ('go', step[1] * (1 - s / max(far, 1e-9))); done = far - s < 1e-6
        else: self.arm = np.array([0, 0, P['speed_arm']]); self.plan[0] = ('feel', step[1] - P['speed_arm'] * P['rate']); done = bool(now) or step[1] <= 0
        if done: self.plan.pop(0); self.arm = np.zeros(3)  # the hand stops, and so does the object seen from it
        if not self.plan:
            self.state = 0; self.t0 = d.time; self.k = self.first = self.none = self.sure = 0.; self.on = False; self.held[:] = False; self.grip = P['light']; self.r = self.path[0].copy(); self.felt = None
        d.ctrl[:] = self.r


def trial(m, d, hand, obj, path, pos, quat, still, record=None, touch=None, log=None):
    ob = m.body('object').id; adr = m.jnt_qposadr[m.body_jntadr[ob]]; vadr = m.jnt_dofadr[m.body_jntadr[ob]]; og = m.geom('object').id
    path = np.array(path); mujoco.mj_resetData(m, d); m.opt.gravity[:] = 0
    pose(m, d, hand, dict(zip(hand['vars'], path[0]))); d.qpos[adr:adr + 3] = pos; d.qpos[adr + 3:adr + 7] = quat; d.ctrl[:] = path[0]
    feel = None if touch is None or still else Regrasp(m, d, hand, path, obj['move'], **{k: v for k, v in touch.items() if k != 'again'}) if touch.get('again') else Touch(m, d, hand, path, **touch)
    def grip():
        f = np.zeros(6); tot = 0
        for i in range(d.ncon):
            if og in (d.contact[i].geom1, d.contact[i].geom2): mujoco.mj_contactForce(m, d, i, f); tot += f[0]
        return tot
    moved = np.zeros(3)  # how far the hand itself has gone: the hand stays put here and the object moves the other way
    def run(sec, each=None, until=None):
        for _ in range(int(sec / m.opt.timestep)):
            if each: each()
            if feel: feel()
            mujoco.mj_step(m, d)
            if record is not None and len(record['t']) * (1 / 30) <= d.time: record['t'].append(d.time); record['q'].append(d.qpos.copy()); record['g'].append(m.opt.gravity.copy()); record['f'].append(grip()); record['s'].append(getattr(feel, 'state', int(getattr(feel, 'on', False)))); record['a'].append(moved.copy())
            if not np.isfinite(d.qpos).all() or np.abs(d.qvel).max() > 1e3: return False
            if until and until(): break
        return True
    # Close for one second. Slow thick air keeps the free object from flying off at first touch.
    def close():
        k = 0 if still else min(1, d.time / 1.0) * (len(path) - 1); i = min(int(k), len(path) - 2)
        if not feel: d.ctrl[:] = path[i] + (path[i + 1] - path[i]) * (k - i)
        d.qfrc_applied[vadr:vadr + 3] = -obj['mass'] * 25 * d.qvel[vadr:vadr + 3]; d.qfrc_applied[vadr + 3:vadr + 6] = -obj['mass'] * 25 * 4e-4 * d.qvel[vadr + 3:vadr + 6]
        arm = getattr(feel, 'arm', None)
        if arm is not None: d.qvel[vadr:vadr + 3] = -arm; moved[:] += arm * m.opt.timestep
    if not run(1.3, close): return -1
    if isinstance(feel, Regrasp) and not feel.ready() and not run(8, close, feel.ready): return -1  # as long as the hand needs
    if isinstance(feel, Regrasp): feel.count = feel.p['tries']  # the pulls begin, so no more letting go
    d.qfrc_applied[:] = 0; home = d.qpos[adr:adr + 3].copy()
    squeeze = grip()
    if log is not None: log.append([int(squeeze == 0), round(float(squeeze), 2)])  # lost while closing, force on the object
    def drop(got):  # a replay shows the object fall for another moment
        if record is not None: m.opt.gravity[:] = m.opt.gravity if m.opt.gravity.any() else [0, 0, G]; run(.5)
        return got
    best = 0
    for level in LEVELS:
        for way in ((0, 0, -1), (0, 0, 1), (0, -1, 0), (0, 1, 0), (-1, 0, 0), (1, 0, 0)):
            m.opt.gravity[:] = np.array(way) * G * level
            if not run(.4): return -1
            if np.linalg.norm(d.qpos[adr:adr + 3] - home) > .03: return drop(best)
        best = level
    return best


def places(m, d, hand, obj, path):
    """Start positions: a grid over the palm for power grasps, around the thumb-index gap for pinches. None where the object does not fit."""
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
            out.append(None if hits(p + [0, 0, gap], q) else (p + [0, 0, gap], q))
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
            out.append(None if hits(p, q) else (p, q))  # it must fit between the open fingers
    return out


def setup(file, name, friction, force, step, version):
    hand = json.load(open(file)); obj = OBJECTS[name]; path = hand['moves'][obj['move']][version]
    m, d, tip = build(hand, obj, friction, force, step)
    skip = skip_built_in_overlaps(m, d, hand)
    if skip:  # rebuild with those pairs excluded
        pairs = {tuple(sorted((m.geom_bodyid[a], m.geom_bodyid[b]))) for a, b in skip}
        m, d, tip = build_with(hand, obj, friction, pairs, force, step)
    return hand, obj, path, m, d, places(m, d, hand, obj, path)


def job(a):
    file, name, friction, still, force, step, version, touch = a; hand, obj, path, m, d, spots = setup(file, name, friction, force, step, version)
    log = []; got = [trial(m, d, hand, obj, path, *s, still, None, touch, log) if s else None for s in spots]
    return hand['id'], name, version, got, log


WAYS = {'copied': None, 'feel': {}, 'regrasp': {'again': 1}}


def replay(a):
    """One start closed in all three ways. It is chosen to show the difference, not a typical try: first a start that only
    the regrasp holds, then one that the copy loses, then one that all hold, then any. Of equals, the hardest hold, then the most
    central start. The map of all starts goes along with it."""
    file, name, runs = a; keys = [(int(v), i) for v in runs['copied'] for i, g in enumerate(runs['copied'][v]) if g is not None]
    if not keys: return json.load(open(file))['id'], name, None
    def score(k):
        c, f, r = (runs[w][str(k[0])][k[1]] for w in WAYS); return (r >= 1) * (300 * (c < 1 and f < 1) + 200 * (c < 1 <= f) + 100 * (c >= 1 and f >= 1) + r) + (r < 1) * (50 * (f >= 1) + 25 * (c >= 1))
    top = max(map(score, keys)); keys = [k for k in keys if score(k) == top]; v = max({k[0] for k in keys}, key=lambda v: (sum(k[0] == v for k in keys), -v))
    hand, obj, path, m, d, spots = setup(file, name, .8, FORCE, .002, v); mine = [i for w, i in keys if w == v]; mid = np.mean([spots[i][0] for i in mine], 0); i = min(mine, key=lambda i: np.linalg.norm(spots[i][0] - mid)); out = {}
    for way, touch in WAYS.items():
        rec = dict(t=[], q=[], g=[], f=[], s=[], a=[]); got = trial(m, d, hand, obj, path, *spots[i], False, rec, touch); want = runs[way][str(v)][i]
        assert got == want, (hand['id'], name, way, got, want)
        out[way] = dict(level=got, joints=[m.joint(j).name for j in range(m.njnt)][:-1], q=[[round(float(v), 4) for v in r] for r in rec['q']], g=[[round(float(v / G), 1) for v in r] for r in rec['g']], f=[round(float(v), 1) for v in rec['f']], s=rec['s'], a=[[round(float(v), 4) for v in r] for r in rec['a']])
    out['test'] = dict(spots=[s and [round(float(v), 4) for v in s[0]] for s in spots], got={w: [runs[w][k] for k in sorted(runs[w], key=int)] for w in WAYS}, pick=[v, i])
    return hand['id'], name, out


def share(v): v = [g for g in v if g is not None]; return sum(g >= 1 for g in v) / len(v) if v else 0


def summary(runs):
    """held: share of all starts held, over all versions. best: the same for the hand's best version, which is
    chosen on every other start and scored on the rest, then the other way round."""
    every = [g for v in runs.values() for g in v['got'] if g is not None]; fold = []
    for k in (0, 1):
        pick = max(runs, key=lambda v: share(runs[v]['got'][k::2])); fold.append(share(runs[pick]['got'][1 - k::2]))
    return dict(held=round(share(every), 3), best=round(sum(fold) / 2, 3), of=len(every), level=max(every, default=0), bad=sum(g < 0 for g in every), versions=[round(share(runs[v]['got']), 3) for v in sorted(runs)], lost=round(float(np.mean([l[0] for v in runs.values() for l in v['log']] or [0])), 3), squeeze=round(float(np.median([l[1] for v in runs.values() for l in v['log'] if not l[0]] or [0])), 1), got={v: runs[v]['got'] for v in sorted(runs)})


def build_with(hand, obj, friction, pairs, force=FORCE, step=.002):
    orig = mujoco.MjSpec.compile
    def patched(s):
        for a, b in pairs: s.add_exclude(bodyname1=f'b{a - 1}', bodyname2=f'b{b - 1}')
        return orig(s)
    mujoco.MjSpec.compile = patched
    try: return build(hand, obj, friction, force, step)
    finally: mujoco.MjSpec.compile = orig


if __name__ == '__main__':
    ap = argparse.ArgumentParser(); ap.add_argument('src'); ap.add_argument('out'); ap.add_argument('hands', nargs='*'); ap.add_argument('--open', action='store_true'); ap.add_argument('--friction', type=float, default=.8); ap.add_argument('--force', type=float, default=5); ap.add_argument('--step', type=float, default=.002); ap.add_argument('--versions', type=int, default=12); ap.add_argument('--touch', nargs='?', const='{}', help='close by feel; optional JSON overrides Touch.P'); ap.add_argument('--regrasp', nargs='?', const='{}', help='the same, and try again when the object is lost; optional JSON overrides Regrasp.P'); ap.add_argument('--replays', nargs=3, metavar=('COPIED.json', 'FEEL.json', 'REGRASP.json'), help='record replays for three finished runs'); o = ap.parse_args(); touch = {**json.loads(o.regrasp), 'again': 1} if o.regrasp else json.loads(o.touch) if o.touch else None
    if o.replays:  # OUT.json gets three replays per hand and object
        runs = dict(zip(WAYS, (json.load(open(p)) for p in o.replays))); out = {}
        with Pool() as pool:
            for h, n, r in pool.imap_unordered(replay, [(os.path.join(o.src, h + '.json'), n, {w: runs[w][h][n]['got'] for w in WAYS}) for h in runs['copied'] for n in OBJECTS]): out.setdefault(h, {})[n] = r
        json.dump(out, open(o.out, 'w'), separators=(',', ':')); sys.exit()
    ids = o.hands or sorted(f[:-5] for f in os.listdir(o.src) if f.endswith('.json'))
    raw = {}
    with Pool() as pool:
        for h, n, v, got, log in pool.imap_unordered(job, [(os.path.join(o.src, i + '.json'), n, o.friction, o.open, o.force, o.step, v, touch) for i in ids for n in OBJECTS for v in range(o.versions)]):
            raw.setdefault(h, {}).setdefault(n, {})[v] = dict(got=got, log=log)
    out = {h: {n: summary(raw[h][n]) for n in OBJECTS} for h in raw}
    for h in sorted(out, key=lambda h: -sum(out[h][n]['held'] for n in OBJECTS)):
        print(f'{h:22}' + ''.join(f"{n} {out[h][n]['held']:4.0%} best {out[h][n]['best']:4.0%} {out[h][n]['level']}g{'!' + str(out[h][n]['bad']) if out[h][n]['bad'] else ''}   " for n in OBJECTS))
    json.dump(out, open(o.out, 'w'), separators=(',', ':'))
