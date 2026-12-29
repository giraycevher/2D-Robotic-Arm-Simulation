# Simscape Multibody plant for the 2 DoF arm (R2025a block XML copied from MathWorks R2025a models)
import re
from slx_writer import esc

T58 = '/home/user/tpl/a25/58/simulink/systems/'
T49 = '/home/user/tpl/a25/49/simulink/systems/'


def _block(path, sid):
    s = open(path, encoding='utf-8').read()
    m = re.search(rf'<Block [^>]*SID="{sid}">.*?</Block>', s, re.S)
    return m.group(0)


def _inst(blockxml):
    return re.search(r'<InstanceData>\n(.*?)\n\s*</InstanceData>', blockxml, re.S).group(1)


TPL = {
    'world': _inst(_block(T58 + 'system_root.xml', 8)),
    'mech': _inst(_block(T58 + 'system_root.xml', 4)),
    'solver': _inst(_block(T58 + 'system_root.xml', 26)),
    'revolute': _inst(_block(T58 + 'system_root.xml', 5)),
    'transform': _inst(_block(T58 + 'system_1.xml', 11)),
    'filesolid': _inst(_block(T58 + 'system_1.xml', 10)),
    'sl2ps': _inst(_block(T49 + 'system_root.xml', 2)),
    'ps2sl': _inst(_block(T49 + 'system_64.xml', 63)),
}
LIB = {   # SourceBlock, SourceType, LibraryVersion
    'world': ('sm_lib/Frames and\nTransforms/World Frame', 'World Frame', '25.11'),
    'mech': ('sm_lib/Utilities/Mechanism\nConfiguration', 'Mechanism\nConfiguration', '25.11'),
    'solver': ('nesl_utility/Solver\nConfiguration', 'Solver\nConfiguration', '8.0'),
    'revolute': ('sm_lib/Joints/Revolute Joint', 'Revolute Joint', '25.11'),
    'transform': ('sm_lib/Frames and\nTransforms/Rigid\nTransform', 'Rigid\nTransform', '25.11'),
    'filesolid': ('sm_lib/Body Elements/File Solid', 'File Solid', '25.11'),
    'sl2ps': ('nesl_utility/Simulink-PS\nConverter', 'Simulink-PS\nConverter', '8.0'),
    'ps2sl': ('nesl_utility/PS-Simulink\nConverter', 'PS-Simulink\nConverter', '8.0'),
}
MX = []   # SIDs that need a SimscapeInstrumentationVariables mxarray
LIBREFS = []   # (block, kind) for graphicalInterface.json


def ref(S, kind, name, pos, sets=None, nin=0, nout=0, lconn=0, rconn=0, show_name=True, mirror=False):
    data = TPL[kind]
    for k, v in (sets or {}).items():
        new, n = re.subn(rf'(<P Name="{re.escape(k)}">)[^<]*(</P>)', lambda m: m.group(1) + esc(v) + m.group(2), data, count=1)
        assert n == 1, (kind, k)
        data = new
    src, typ, ver = LIB[kind]
    params = []
    if kind in ('sl2ps', 'ps2sl'):
        params.append(('BackgroundColor', 'automatic'))
    if mirror:
        params.append(('BlockMirror', 'on'))
    if not show_name:
        params.append(('ShowName', 'off'))
    params += [('LibraryVersion', ver), ('SourceBlock', src), ('SourceType', typ)]
    b = S.add('Reference', name, pos, params, nin, nout, '', lconn, rconn)
    if 'SimscapeInstrumentationVariables' in data:
        data = re.sub(r'Ref="bdmxdata:SimscapeInstrumentationVariables_\d+"',
                      f'Ref="bdmxdata:SimscapeInstrumentationVariables_{b.sid}"', data)
        MX.append(b.sid)
    b.extra = '    <InstanceData>\n' + data + '\n    </InstanceData>\n'
    LIBREFS.append((b, kind))
    return b


def solid(S, name, x, y, stl, color, mass, com, moi):
    return ref(S, 'filesolid', name, [x, y - 20, x + 40, y + 20], {
        'ExtGeomFileName': stl, 'UnitType': 'Custom', 'ExtGeomFileUnits': 'mm',
        'InertiaType': 'Custom', 'Mass': mass, 'MassUnits': 'kg', 'CenterOfMass': com, 'CenterOfMassUnits': 'm',
        'MomentsOfInertia': moi, 'MomentsOfInertiaUnits': 'kg*m^2', 'ProductsOfInertia': '[0 0 0]',
        'ProductsOfInertiaUnits': 'kg*m^2', 'GraphicDiffuseColor': color}, rconn=1, mirror=True)


def transform_x(S, name, x, y, dx):
    return ref(S, 'transform', name, [x, y - 20, x + 40, y + 20], {
        'RotationArbitraryAxis': '[0 0 1]', 'RotationAngle': '0',
        'TranslationCartesianOffset': f'[{dx} 0 0]', 'TranslationCartesianOffsetUnits': 'm'}, lconn=1, rconn=1)


def revolute(S, name, x, y, k, damp):
    return ref(S, 'revolute', name, [x, y - 35, x + 50, y + 35], {
        'PositionTargetSpecify': 'on', 'PositionTargetPriority': 'High', 'PositionTargetValue': f'q0({k})',
        'PositionTargetValueUnits': 'rad',
        'VelocityTargetSpecify': 'on', 'VelocityTargetPriority': 'High', 'VelocityTargetValue': f'dq0({k})',
        'VelocityTargetValueUnits': 'rad/s',
        'DampingCoefficient': damp,
        'TorqueActuationMode': 'InputTorque', 'MotionActuationMode': 'ComputedMotion',
        'SensePosition': 'on', 'SenseVelocity': 'on'}, lconn=2, rconn=3)


def sl2ps(S, name, x, y, unit):
    return ref(S, 'sl2ps', name, [x, y - 8, x + 15, y + 8], {'Unit': unit, 'FilteringAndDerivatives': 'zero',
                                                            'UdotUserProvided': '[]'}, nin=1, rconn=1, show_name=False)


def ps2sl(S, name, x, y, unit):
    return ref(S, 'ps2sl', name, [x, y - 8, x + 15, y + 8], {'Unit': unit}, nout=1, lconn=1, show_name=False)


def build(S):
    """Fills subsystem S (1 Simulink input tau[2], outputs q[2], dq[2])."""
    itau = S.inport('tau', 30, 520, 1)
    sel = [S.add('Selector', f'tau{k}', [90, 500 + 40 * (k - 1) - 10, 130, 500 + 40 * (k - 1) + 10],
                 [('NumberOfDimensions', '1'), ('InputPortWidth', '2'), ('IndexOptions', 'Index vector (dialog)'),
                  ('Indices', str(k))], 1, 1) for k in (1, 2)]
    S.connect(itau, 1, [(sel[0], 1), (sel[1], 1)], 'tau')
    c1 = sl2ps(S, 'Simulink-PS\ntau1', 200, 348, 'N*m')
    c2 = sl2ps(S, 'Simulink-PS\ntau2', 560, 388, 'N*m')
    S.connect(sel[0], 1, [(c1, 1)], 'tau1'); S.connect(sel[1], 1, [(c2, 1)], 'tau2')

    W = ref(S, 'world', 'Dünya (World Frame)', [40, 100, 80, 140], rconn=1)
    MC = ref(S, 'mech', 'Mekanizma ayarı\n(g = -y)', [40, 200, 80, 240],
             {'GravityVector': '[0 -g 0]', 'GravityVectorUnits': 'm/s^2'}, rconn=1)
    SC = ref(S, 'solver', 'Çözücü ayarı', [40, 290, 80, 330], rconn=1)
    taban = solid(S, 'Taban (CAD: taban.stl)', 170, 60, 'taban.stl', '[0.45 0.47 0.50]', 'm_gorsel', '[0 0 0]', 'I_gorsel')
    mot1 = solid(S, 'Motor 1 gövdesi (CAD: motor1.stl)', 170, 160, 'motor1.stl', '[0.12 0.12 0.14]', 'm_gorsel', '[0 0 0]', 'I_gorsel')
    J1 = revolute(S, 'Eklem 1 (omuz)\nq1, tork girişli', 260, 330, 1, 'b1')
    kol1 = solid(S, '1. bağlantı (CAD: kol1.stl)', 420, 220, 'kol1.stl', '[0.95 0.55 0.10]', 'm1', '[lc1 0 0]', '[1e-5 I1 I1]')
    mot2 = solid(S, 'Motor 2 gövdesi (CAD: motor2.stl)', 420, 140, 'motor2.stl', '[0.12 0.12 0.14]', 'm_gorsel', '[0 0 0]', 'I_gorsel')
    T1 = transform_x(S, 'Dirseğe öteleme\n(x = l1)', 420, 320, 'l1')
    J2 = revolute(S, 'Eklem 2 (dirsek)\nq2, tork girişli', 620, 370, 2, 'b2')
    kol2 = solid(S, '2. bağlantı (CAD: kol2.stl)\nyük dahil kütle', 780, 260, 'kol2.stl', '[0.15 0.45 0.85]', 'm2g', '[lc2g 0 0]', '[1e-5 I2g I2g]')
    T2 = transform_x(S, 'Uca öteleme\n(x = l2)', 780, 360, 'l2')
    yuk = solid(S, 'Uçtaki yük (CAD: yuk.stl)', 900, 360, 'yuk.stl', '[0.85 0.15 0.15]', 'm_gorsel', '[0 0 0]', 'I_gorsel')

    # frame networks
    S.pconnect([(W, 'rconn', 1), (taban, 'rconn', 1), (MC, 'rconn', 1), (SC, 'rconn', 1), (mot1, 'rconn', 1),
                (J1, 'lconn', 1)], bx=120)
    S.pconnect([(J1, 'rconn', 1), (kol1, 'rconn', 1), (mot2, 'rconn', 1), (T1, 'lconn', 1)], bx=360)
    S.pconnect([(T1, 'rconn', 1), (J2, 'lconn', 1)], bx=530)
    S.pconnect([(J2, 'rconn', 1), (kol2, 'rconn', 1), (T2, 'lconn', 1)], bx=730)
    S.pconnect([(T2, 'rconn', 1), (yuk, 'rconn', 1)], bx=860)
    # torque inputs
    S.pconnect([(c1, 'rconn', 1), (J1, 'lconn', 2)])
    S.pconnect([(c2, 'rconn', 1), (J2, 'lconn', 2)])
    # sensing
    pq1 = ps2sl(S, 'PS-Simulink q1', 360, 430, 'rad'); pw1 = ps2sl(S, 'PS-Simulink dq1', 360, 470, 'rad/s')
    pq2 = ps2sl(S, 'PS-Simulink q2', 720, 450, 'rad'); pw2 = ps2sl(S, 'PS-Simulink dq2', 720, 480, 'rad/s')
    S.pconnect([(J1, 'rconn', 2), (pq1, 'lconn', 1)], bx=330)
    S.pconnect([(J1, 'rconn', 3), (pw1, 'lconn', 1)], bx=340)
    S.pconnect([(J2, 'rconn', 2), (pq2, 'lconn', 1)], bx=690)
    S.pconnect([(J2, 'rconn', 3), (pw2, 'lconn', 1)], bx=700)
    mq = S.mux('Mux_q', 1000, 450, 2, 50); mdq = S.mux('Mux_dq', 1000, 540, 2, 50)
    S.connect(pq1, 1, [(mq, 1)], 'q1'); S.connect(pq2, 1, [(mq, 2)], 'q2')
    S.connect(pw1, 1, [(mdq, 1)], 'dq1'); S.connect(pw2, 1, [(mdq, 2)], 'dq2')
    oq = S.outport('q', 1060, 450, 1); odq = S.outport('dq', 1060, 540, 2)
    S.connect(mq, 1, [(oq, 1)], 'q'); S.connect(mdq, 1, [(odq, 1)], 'dq')
    S.annotate('Simscape Multibody: eklemler z ekseni etrafında döner, kol düşey xy düzleminde hareket eder, yerçekimi -y.\n'
               'CAD parçaları (STL) bu modelle aynı klasörde olmalı. Kütle ve atalet CAD hacminden değil, InitFcn\'deki\n'
               'parametrelerden gelir (m1, I1, m2g, lc2g, I2g), böylece temel Simulink modeliyle aynı dinamik çıkar.\n'
               'Motor gövdeleri, taban ve yük kutusu sadece görseldir (m_gorsel = 1e-6 kg); yükün 0,2 kg kütlesi 2. bağlantıya eklenmiştir.\n'
               'Simülasyon başlayınca Mechanics Explorer penceresi açılır ve kolu 3B olarak gösterir.', 30, 600, [('FontSize', 12)])
    return dict(oq=oq, odq=odq)
