# Independent check of a generated .slx: reads ONLY the zip, checks structure,
# runs the InitFcn MATLAB parameter code with a small translator, and simulates the block diagram.
import zipfile, re, sys, math, json
import xml.etree.ElementTree as ET
import numpy as np
from scipy.integrate import solve_ivp

path = sys.argv[1]
mode = int(sys.argv[2]) if len(sys.argv) > 2 else 1
myuk = float(sys.argv[3]) if len(sys.argv) > 3 else None
z = zipfile.ZipFile(path)
names = z.namelist()
problems = []

# ---------- package structure ----------
ct = ET.fromstring(z.read('[Content_Types].xml'))
ns = {'c': 'http://schemas.openxmlformats.org/package/2006/content-types'}
defaults = {d.get('Extension') for d in ct.findall('c:Default', ns)}
overrides = {o.get('PartName') for o in ct.findall('c:Override', ns)}
for n in names:
    if n == '[Content_Types].xml':
        continue
    ext = n.rsplit('.', 1)[-1]
    if '/' + n not in overrides and ext not in defaults:
        problems.append(f'no content type for {n}')
for o in overrides:
    if o[1:] not in names:
        problems.append(f'override for missing part {o}')
for n in names:
    if n.endswith('.xml') or n.endswith('.rels'):
        try:
            ET.fromstring(z.read(n))
        except ET.ParseError as e:
            problems.append(f'XML parse error {n}: {e}')
# rels targets exist
for n in names:
    if n.endswith('.rels'):
        base = n.replace('_rels/', '').rsplit('.rels', 1)[0]
        d = base.rsplit('/', 1)[0] + '/' if '/' in base else ''
        for r in ET.fromstring(z.read(n)):
            t = r.get('Target')
            full = (d + t) if not t.startswith('/') else t[1:]
            if n == '_rels/.rels':
                full = t
            if full not in names:
                problems.append(f'{n}: target {t} -> {full} missing')

# ---------- model ----------
bd = ET.fromstring(z.read('simulink/blockdiagram.xml'))
P = {p.get('Name'): (p.text or '') for p in bd.find('Model').findall('P')}
initfcn = P['InitFcn']


def matlab_to_py(code):
    env = {}
    out = []
    for line in code.split('\n'):
        line = line.split('%', 1)[0]
        if line.strip().startswith('try'):
            continue
        for st in line.split(';'):
            pass
        # statements separated by ';' outside brackets
        depth, cur, stmts = 0, '', []
        for ch in line:
            if ch == '[': depth += 1
            if ch == ']': depth -= 1
            if ch == ';' and depth == 0:
                stmts.append(cur); cur = ''
            else:
                cur += ch
        stmts.append(cur)
        for st in stmts:
            st = st.strip()
            if not st:
                continue
            lhs, rhs = st.split('=', 1)
            rhs = rhs.strip()

            def mat(m):
                inner = m.group(1).replace(';', ' ')
                return 'np.array([' + ', '.join(inner.split()) + '])'
            rhs = re.sub(r'\[([^\]]*)\]', mat, rhs).replace('^', '**')
            out.append(f'{lhs.strip()} = {rhs}')
    g = {'np': np, 'pi': math.pi, 'exp': np.exp, 'sqrt': np.sqrt}
    exec('\n'.join(out), g, env)
    return env


PR = matlab_to_py(initfcn)
PR['kontrol_modu'] = mode
if myuk is not None:   # re-run derived lines with another payload
    code = re.sub(r'm_yuk = [0-9.]+;', f'm_yuk = {myuk};', initfcn)
    PR = matlab_to_py(code); PR['kontrol_modu'] = mode

FN = {'cos': np.cos, 'sin': np.sin, 'atan2': np.arctan2, 'sqrt': np.sqrt, 'exp': np.exp, 'abs': np.abs, 'np': np}


def ev(expr, u=None):
    e = re.sub(r'\b([A-Za-z_]\w*)\((\d+)\)', lambda m: f'{m.group(1)}[{int(m.group(2)) - 1}]'
               if m.group(1) not in FN else m.group(0), expr).replace('^', '**')
    e = re.sub(r'\[([^\]\[]*)\]', lambda m: m.group(0) if ',' in m.group(1) or re.fullmatch(r'\s*\d+\s*', m.group(1))
               else 'np.array([' + ', '.join(m.group(1).split()) + '])', e)
    return eval(e, FN, dict(PR, u=u))


systems = {}
for n in names:
    m = re.match(r'simulink/systems/(system_[^/]+)\.xml$', n)
    if m:
        systems[m.group(1)] = ET.fromstring(z.read(n))


class B:
    pass


blocks = {}       # sid -> B
allsids = []


def load(sysname, parent):
    S = systems[sysname]
    bl = []
    for e in S.findall('Block'):
        b = B()
        b.type, b.name, b.sid = e.get('BlockType'), e.get('Name'), e.get('SID')
        b.p = {p.get('Name'): (p.text or '') for p in e.findall('P')}
        pc = e.find('PortCounts')
        b.nin = int(pc.get('in', 0)) if pc is not None else 0
        b.nout = int(pc.get('out', 0)) if pc is not None else 0
        b.lconn = int(pc.get('lconn', 0)) if pc is not None else 0
        b.rconn = int(pc.get('rconn', 0)) if pc is not None else 0
        idt = e.find('InstanceData')
        b.inst = {p.get('Name'): (p.text or '') for p in idt.findall('P')} if idt is not None else {}
        b.stype = (b.p.get('SourceType', '') or '').replace('\n', ' ')
        if b.type == 'Outport': b.nin = 1
        if b.type in ('Goto',): b.nin = 1
        if b.type in ('Inport', 'From'): b.nout = 1
        b.sys, b.parent = sysname, parent
        b.inputs = {}
        sr = e.find('System')
        b.child = sr.get('Ref') if sr is not None else None
        blocks[b.sid] = b
        allsids.append(b.sid)
        bl.append(b)
    for b in bl:
        if b.child:
            load(b.child, b)
            inner = [blocks[s] for s in blocks if blocks[s].sys == b.child]
            ni = sum(1 for x in inner if x.type == 'Inport'); no = sum(1 for x in inner if x.type == 'Outport')
            if (ni, no) != (b.nin, b.nout):
                problems.append(f'{b.name}: PortCounts {b.nin},{b.nout} vs inner {ni},{no}')
    # lines
    def dsts(el, src):
        for d in el.findall('P'):
            if d.get('Name') == 'Dst':
                sid, port = d.text.split('#in:')
                tb = blocks[sid]
                k = int(port)
                if k in tb.inputs:
                    problems.append(f'{tb.name} input {k} driven twice')
                if k > tb.nin:
                    problems.append(f'{tb.name} has no input {k}')
                tb.inputs[k] = src
        for br in el.findall('Branch'):
            dsts(br, src)
    def ends(el, acc):
        for d in el.findall('P'):
            if d.get('Name') in ('Src', 'Dst'):
                sid, rest = d.text.split('#')
                side, k = rest.split(':')
                acc.append((sid, side, int(k)))
        for br in el.findall('Branch'):
            ends(br, acc)
        return acc
    for L in S.findall('Line'):
        if L.get('LineType') == 'Connection':
            e_ = ends(L, [])
            nid = len(NODES)
            NODES.append(e_)
            for t in e_:
                if t in PNODE:
                    problems.append(f'physical port {t} on two lines')
                PNODE[t] = nid
                bb = blocks[t[0]]
                if t[2] > (bb.lconn if t[1] == 'lconn' else bb.rconn):
                    problems.append(f'{bb.name} has no {t[1]} {t[2]}')
            if len(e_) < 2:
                problems.append('connection line with < 2 ends')
            continue
        src = None
        for p in L.findall('P'):
            if p.get('Name') == 'Src':
                sid, port = p.text.split('#out:')
                src = (sid, int(port))
                if int(port) > blocks[sid].nout:
                    problems.append(f'{blocks[sid].name} has no output {port}')
        dsts(L, src)


NODES, PNODE = [], {}
load('system_root', None)
for b in blocks.values():
    for side in ('lconn', 'rconn'):
        for k in range(1, getattr(b, side) + 1):
            if (b.sid, side, k) not in PNODE:
                problems.append(f'unconnected physical port {side}{k} of {b.name}')
import collections
for sn, S in systems.items():
    for k, v in collections.Counter(e.get('Name') for e in S.findall('Block')).items():
        if v > 1: problems.append(f'duplicate block name {k!r} in {sn}')
    for kind in ('Inport', 'Outport'):
        ps = [int((e.find("P[@Name='Port']").text if e.find("P[@Name='Port']") is not None else 1)) for e in S.findall('Block') if e.get('BlockType') == kind]
        if ps != list(range(1, len(ps) + 1)): problems.append(f'{kind} order {ps} in {sn}')
if len(set(allsids)) != len(allsids):
    problems.append('duplicate SIDs')
for b in blocks.values():
    for k in range(1, b.nin + 1):
        if k not in b.inputs:
            problems.append(f'unconnected input {k} of {b.name} ({b.sys})')
# outputs used
used = {s for b in blocks.values() for s in b.inputs.values()}
for b in blocks.values():
    for k in range(1, b.nout + 1):
        if (b.sid, k) not in used and b.type not in ('SubSystem',) and not (b.type == 'From'):
            problems.append(f'unused output {k} of {b.type} {b.name!r}')
hw = int(ET.fromstring(z.read('simulink/systems/system_root.xml')).find("P[@Name='SIDHighWatermark']").text)
if hw < max(int(s) for s in allsids):
    problems.append('SIDHighWatermark too low')


# ---------- Simscape Multibody network (independent rigid-body dynamics from block parameters) ----------
UNIT = {'m': 1.0, 'mm': 1e-3, 'kg': 1.0, 'kg*m^2': 1.0, 'kg*mm^2': 1e-6, 'rad': 1.0, 'deg': math.pi / 180,
        'rad/s': 1.0, 'deg/s': math.pi / 180, 'm*s*N/rad': 1.0, 'N*m/(rad/s)': 1.0, 'm/s^2': 1.0, 'N*m': 1.0}
REFS = [b for b in blocks.values() if b.type == 'Reference']
JOINTS = [b for b in REFS if b.stype == 'Revolute Joint']
JIDX = {b.sid: i for i, b in enumerate(JOINTS)}
NJ = len(JOINTS)


def evq(b, name):
    return np.atleast_1d(np.array(ev(b.inst[name]), float)) * UNIT[b.inst.get(name + 'Units', 'm') if name + 'Units' in b.inst else 'm']


def rodrigues(axis, ang):
    a = np.asarray(axis, float)
    if np.linalg.norm(a) == 0 or ang == 0:
        return np.eye(3)
    a = a / np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(ang) * K + (1 - math.cos(ang)) * K @ K


def Rz(a):
    c, s_ = math.cos(a), math.sin(a)
    return np.array([[c, -s_, 0], [s_, c, 0], [0, 0, 1]])


if REFS:
    nd = lambda b, side, k: PNODE[(b.sid, side, k)]
    world = [b for b in REFS if b.stype == 'World Frame']
    mechs = [b for b in REFS if b.stype == 'Mechanism Configuration']
    solvers = [b for b in REFS if b.stype == 'Solver Configuration']
    if len(world) != 1 or len(mechs) != 1 or len(solvers) != 1:
        problems.append('need exactly one World, Mechanism Configuration, Solver Configuration')
    WN = nd(world[0], 'rconn', 1)
    for b in mechs + solvers:
        if nd(b, 'rconn', 1) != WN:
            problems.append(f'{b.name} not on the world frame network')
    GVEC = evq(mechs[0], 'GravityVector')
    TR = {}
    for b in REFS:
        if b.stype == 'Rigid Transform':
            assert b.inst['RotationMethod'] == 'ArbitraryAxis' and b.inst['TranslationMethod'] == 'Cartesian'
            TR[b.sid] = (rodrigues(evq(b, 'RotationArbitraryAxis') if False else np.array(ev(b.inst['RotationArbitraryAxis']), float),
                                   float(evq(b, 'RotationAngle')[0])), evq(b, 'TranslationCartesianOffset'))
    BODIES = []
    for b in REFS:
        if b.stype in ('File Solid', 'Brick Solid', 'Cylindrical Solid'):
            assert b.inst['InertiaType'] == 'Custom', b.name
            I = np.diag(evq(b, 'MomentsOfInertia'))
            pi_ = evq(b, 'ProductsOfInertia')   # [Iyz Izx Ixy]
            I[1, 2] = I[2, 1] = pi_[0]; I[2, 0] = I[0, 2] = pi_[1]; I[0, 1] = I[1, 0] = pi_[2]
            mI = evq(b, 'MomentsOfInertia')
            if not (mI[0] + mI[1] >= mI[2] and mI[1] + mI[2] >= mI[0] and mI[0] + mI[2] >= mI[1]):
                problems.append(f'{b.name}: inertia violates triangle inequality')
            BODIES.append(dict(b=b, node=nd(b, 'rconn', 1), m=float(evq(b, 'Mass')[0]), c=evq(b, 'CenterOfMass'), I=I,
                               stl=b.inst.get('ExtGeomFileName')))
    TORQ, SENSE = {}, {}
    for j in JOINTS:
        if j.inst['TorqueActuationMode'] != 'InputTorque' or j.inst['MotionActuationMode'] != 'ComputedMotion':
            problems.append(f'{j.name}: not torque driven')
        tn = nd(j, 'lconn', 2)
        src = [blocks[t[0]] for t in NODES[tn] if blocks[t[0]].stype == 'Simulink-PS Converter']
        if len(src) != 1:
            problems.append(f'{j.name}: torque port not driven by one Simulink-PS converter')
        TORQ[JIDX[j.sid]] = src[0]
        sensed = [nm for nm in ('Position', 'Velocity', 'Acceleration') if j.inst.get('Sense' + nm) == 'on']
        for k, nm in enumerate(sensed):
            for t in NODES[nd(j, 'rconn', k + 2)]:
                if blocks[t[0]].stype == 'PS-Simulink Converter':
                    SENSE[t[0]] = (JIDX[j.sid], nm)
    # tree traversal B -> F from the world
    TREE = {WN: ('root',)}
    order_nodes = [WN]
    i_ = 0
    while i_ < len(order_nodes):
        n = order_nodes[i_]; i_ += 1
        for (sid, side, k) in NODES[n]:
            b = blocks[sid]
            if b.stype == 'Rigid Transform' and side == 'lconn':
                ch = nd(b, 'rconn', 1)
                if ch in TREE: problems.append('kinematic loop'); continue
                TREE[ch] = ('T', n, sid); order_nodes.append(ch)
            elif b.stype == 'Revolute Joint' and side == 'lconn' and k == 1:
                ch = nd(b, 'rconn', 1)
                if ch in TREE: problems.append('kinematic loop'); continue
                TREE[ch] = ('J', n, sid); order_nodes.append(ch)
    for b in REFS:
        if b.stype in ('Rigid Transform', 'Revolute Joint'):
            fn_ = nd(b, 'rconn', 1)
            if TREE.get(fn_, (None, None, None))[2:3] != (b.sid,):
                problems.append(f'{b.name}: follower frame not reached from the world through its base')
    for bd_ in BODIES:
        if bd_['node'] not in TREE:
            problems.append(f'{bd_["b"].name} not connected to the world')
    DAMP = np.array([float(evq(j, 'DampingCoefficient')[0]) for j in JOINTS])
    MB0 = np.concatenate([[float(evq(j, 'PositionTargetValue')[0]) for j in JOINTS],
                          [float(evq(j, 'VelocityTargetValue')[0]) for j in JOINTS]])
    for j in JOINTS:
        if j.inst['PositionTargetSpecify'] != 'on' or j.inst['PositionTargetPriority'] != 'High':
            problems.append(f'{j.name}: initial position target not set high')

    def kin(q):
        pose, anc, jin = {}, {}, {}
        for n in order_nodes:
            tt = TREE[n]
            if tt[0] == 'root':
                pose[n], anc[n] = (np.eye(3), np.zeros(3)), []
            elif tt[0] == 'T':
                R_, p_ = pose[tt[1]]; Rt, t_ = TR[tt[2]]
                pose[n], anc[n] = (R_ @ Rt, p_ + R_ @ t_), anc[tt[1]]
            else:
                R_, p_ = pose[tt[1]]; jj = JIDX[tt[2]]
                pose[n], anc[n] = (R_ @ Rz(q[jj]), p_), anc[tt[1]] + [jj]
                jin[jj] = (p_, R_[:, 2])
        return pose, anc, jin

    def MG(q):
        pose, anc, jin = kin(q)
        M = np.zeros((NJ, NJ)); G = np.zeros(NJ)
        for bd_ in BODIES:
            R_, p_ = pose[bd_['node']]
            cw = p_ + R_ @ bd_['c']
            Jv = np.zeros((3, NJ)); Jw = np.zeros((3, NJ))
            for jj in anc[bd_['node']]:
                o, a = jin[jj]
                Jv[:, jj] = np.cross(a, cw - o); Jw[:, jj] = a
            M += bd_['m'] * Jv.T @ Jv + Jw.T @ (R_ @ bd_['I'] @ R_.T) @ Jw
            G += -bd_['m'] * (GVEC @ Jv)
        return M, G

    def mb_acc(q, w, tau):
        M, G = MG(q)
        h = 1e-6
        dM = []
        for kk in range(NJ):
            e_ = np.zeros(NJ); e_[kk] = h
            dM.append((MG(q + e_)[0] - MG(q - e_)[0]) / (2 * h))
        n_ = np.array([sum((dM[kk][i, jj] - 0.5 * dM[i][jj, kk]) * w[jj] * w[kk] for jj in range(NJ) for kk in range(NJ))
                       for i in range(NJ)])
        return np.linalg.solve(M, tau - n_ - G - DAMP * w)

import os
if os.environ.get('NOSIM'):
    print(json.dumps({'problems': problems, 'n_blocks': len(blocks), 'n_systems': len(systems)}, ensure_ascii=False)); sys.exit()
# ---------- simulation ----------
integ = [b for b in blocks.values() if b.type == 'Integrator']
sizes = {}


def goto_src(frm):
    for b in blocks.values():
        if b.type == 'Goto' and b.sys == frm.sys and b.p['GotoTag'] == frm.p['GotoTag']:
            return b
    raise KeyError('no Goto for ' + frm.p['GotoTag'])


class Ctx:
    def __init__(self, t, xs, mb=None):
        self.t, self.xs, self.memo = t, xs, {}
        self.mb = mb


def out(sid, k, c):
    key = (sid, k)
    if key in c.memo:
        return c.memo[key]
    b = blocks[sid]
    T = b.type
    inp = lambda i: np.atleast_1d(out(*b.inputs[i], c)).astype(float)
    if T == 'Integrator':
        v = c.xs[sid]
    elif T == 'Clock':
        v = np.array([c.t])
    elif T == 'Constant':
        v = np.atleast_1d(np.array(ev(b.p['Value']), float))
    elif T == 'Fcn':
        v = np.array([float(ev(b.p['Expr'], inp(1)))])
    elif T == 'Mux':
        v = np.concatenate([inp(i) for i in range(1, b.nin + 1)])
    elif T == 'Selector':
        idx = [int(i) - 1 for i in b.p['Indices'].strip('[]').split()]
        v = inp(1)[idx]
    elif T == 'Sum':
        signs = b.p.get('Inputs', '++').replace('|', '')
        v = sum((1 if s == '+' else -1) * inp(i + 1) for i, s in enumerate(signs))
    elif T == 'Gain':
        v = np.atleast_1d(ev(b.p['Gain'])) * inp(1)
    elif T == 'Saturate':
        v = np.clip(inp(1), ev(b.p['LowerLimit']), ev(b.p['UpperLimit']))
    elif T == 'MultiPortSwitch':
        cidx = int(round(inp(1)[0]))
        v = inp(cidx + 1)
    elif T == 'From':
        v = inp_of(goto_src(b), 1, c)
    elif T == 'Inport':
        port = int(b.p.get('Port', 1))
        par = b.parent
        v = np.atleast_1d(out(*par.inputs[port], c))
    elif T == 'Reference' and b.stype == 'PS-Simulink Converter':
        jj, nm = SENSE[sid]
        v = np.array([c.mb[jj] if nm == 'Position' else c.mb[NJ + jj]]) / UNIT[b.inst['Unit']]
    elif T == 'SubSystem':
        o = [x for x in blocks.values() if x.sys == b.child and x.type == 'Outport' and int(x.p.get('Port', 1)) == k][0]
        v = inp_of(o, 1, c)
    else:
        raise NotImplementedError(T)
    c.memo[key] = v
    return v


def inp_of(b, i, c):
    return np.atleast_1d(out(*b.inputs[i], c)).astype(float)


x0 = {}
for b in integ:
    ic = b.p.get('InitialCondition', '0')
    x0[b.sid] = np.atleast_1d(np.array(ev(ic), float)) * np.ones(1)
# integrator sizes via one evaluation
ctx = Ctx(0.0, {s: v for s, v in x0.items()}, MB0 if REFS else None)
for b in integ:
    w = inp_of(b, 1, ctx).size
    x0[b.sid] = np.broadcast_to(x0[b.sid], (w,)).copy()
order = [b.sid for b in integ]
sl = {}
i0 = 0
for s in order:
    sl[s] = slice(i0, i0 + x0[s].size); i0 += x0[s].size


NX = i0


def unpack(x):
    return {s: x[sl[s]] for s in order}


def mkctx(t, x):
    return Ctx(t, unpack(x), x[NX:] if REFS else None)


def rhs(t, x):
    c = mkctx(t, x)
    d = np.zeros_like(x)
    if REFS:
        q_, w_ = x[NX:NX + NJ], x[NX + NJ:]
        tau_ = np.array([inp_of(TORQ[jj], 1, c)[0] * UNIT[TORQ[jj].inst['Unit']] for jj in range(NJ)])
        d[NX:NX + NJ] = w_
        d[NX + NJ:] = mb_acc(q_, w_, tau_)
    for s in order:
        b = blocks[s]
        u = inp_of(b, 1, c)
        if b.p.get('LimitOutput') == 'on':
            hi, lo = ev(b.p['UpperSaturationLimit']), ev(b.p['LowerSaturationLimit'])
            xs = c.xs[s]
            u = np.where(((xs >= hi) & (u > 0)) | ((xs <= lo) & (u < 0)), 0.0, u)
        d[sl[s]] = u
    return d


X0 = np.concatenate([x0[s] for s in order] + ([MB0] if REFS else []))
TEND = float(re.search(r'<P Name="StopTime" Class="char">([^<]*)<', z.read('simulink/configSet0.xml').decode()).group(1))
sol = solve_ivp(rhs, (0, TEND), X0, max_step=1e-3, rtol=1e-8, atol=1e-10, dense_output=False,
                t_eval=np.linspace(0, TEND, 2401))
# log row like the To Workspace block
tw = [b for b in blocks.values() if b.type == 'ToWorkspace'][0]
rows = []
for i, t in enumerate(sol.t):
    c = mkctx(t, sol.y[:, i])
    rows.append(inp_of(tw, 1, c))
K = np.array(rows)
print(json.dumps({'problems': problems, 'n_blocks': len(blocks), 'n_systems': len(systems),
                  'integrators': {blocks[s].name: x0[s].tolist() for s in order}, 'status': sol.status,
                  'log_cols': K.shape[1],
                  'multibody': ({'joints': [j.name for j in JOINTS], 'bodies': [(bd_['b'].name, bd_['m'], bd_['stl']) for bd_ in BODIES],
                                 'q0_dq0': MB0.tolist(), 'gravity': GVEC.tolist(), 'damping': DAMP.tolist()} if REFS else None)}, ensure_ascii=False, indent=1))
np.save(f'out/slx_log{"_mb" if REFS else ""}_mod{mode}_{"def" if myuk is None else myuk}.npy', K)
t = K[:, 0]; ss = t > 4
e_q = np.abs(K[ss, 1:3] - K[ss, 3:5]).max() * 180 / math.pi
e_xy = np.linalg.norm(K[ss, 7:9] - K[ss, 9:11], axis=1).max() * 1000
print(f'mode {mode} m_yuk {PR["m_yuk"]}: max joint err (t>4) {e_q:.4f} deg, max xy err {e_xy:.3f} mm, max|tau| {np.abs(K[:, 5:7]).max():.2f}')
