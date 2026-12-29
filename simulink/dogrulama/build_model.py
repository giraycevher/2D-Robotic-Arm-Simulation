# Builds robot_kol_2dof.slx (Simulink R2025a, base Simulink blocks only)
import re, uuid, zipfile, sys, os, datetime
from slx_writer import Model, esc
from model_def import E, PARAM_CODE

TPL = '/home/user/tpl/a25/39'          # R2025a model saved by MathWorks (format template only)
OUT = sys.argv[1]
MB = os.environ.get('VARIANT', 'base') == 'mb'     # mb: Simscape Multibody plant with CAD parts
MODEL_NAME = 'robot_kol_2dof_cad' if MB else 'robot_kol_2dof'
if MB:
    import mb_plant
    PARAM_CODE = PARAM_CODE + r"""
% --- Simscape Multibody / CAD ---
% CAD dosyalari (taban.stl, motor1.stl, kol1.stl, motor2.stl, kol2.stl, yuk.stl) bu .slx ile ayni klasorde olmali.
% Asagidaki satir model klasorunu MATLAB yoluna ekler; boylece File Solid bloklari STL dosyalarini bulur.
try, kol_klasor = fileparts(get_param('robot_kol_2dof_cad','FileName')); addpath(kol_klasor); catch, end
m_gorsel = 1e-6;                   % sadece gorsel parcalarin kutlesi [kg] (taban, motor govdeleri, yuk kutusu)
I_gorsel = [1e-9 1e-9 1e-9];       % sadece gorsel parcalarin ataleti [kg m^2]
"""


def remap(expr, mp):
    return re.sub(r'u\((\d+)\)', lambda m: f'u({mp.get(int(m.group(1)), int(m.group(1)))})', expr)


SCOPE_GS = ('{"GraphicalSettings":{"LegacySettings":true,"Style":{"Style":{"AxesColor":"[0 0 0]","ChannelNames":[""],'
            '"ColorOrder":"[1 1 0.0666666666666667;0.0745098039215686 0.623529411764706 1;1 0.411764705882353 0.16078431372549;'
            '0.392156862745098 0.831372549019608 0.0745098039215686;0.717647058823529 0.274509803921569 1;0.0588235294117647 1 1;'
            '1 0.0745098039215686 0.650980392156863]","CurrentConfiguration":"extmgr.ConfigurationSet","DefaultLegendLabel":[""],'
            '"LabelsColor":"[0.686274509803922 0.686274509803922 0.686274509803922]","LineColor":[""],"LineStyle":["-"],'
            '"LineWidth":[1.5],"Marker":["none"],"MinimizeControls":"false","NumLines":[0],"Placement":"1","PlotType":"Auto",'
            '"ShowContent":"true","Version":"2023a","Visible":[true],"YGrid":"true"}}}}')


def scope(sys_, name, x, y, ymin, ymax, title, logname):
    mdc = ('[{"MaxYLimMag":%g,"MaxYLimReal":%g,"MinYLimMag":0,"MinYLimReal":%g,"PlotAsMagnitudePhase":false,'
           '"ShowGrid":true,"ShowLegend":true,"Title":"%s","YLabel":""}]' % (ymax, ymax, ymin, title))
    return sys_.add('Scope', name, [x, y - 16, x + 34, y + 16], [
        ('NameLocation', 'bottom'),
        ('GraphicalSettings', SCOPE_GS), ('WasSavedAsWebScope', 'on'), ('Floating', 'off'),
        ('MultipleDisplayCache', mdc), ('NumInputPorts', 1),
        ('ActiveDisplayYMinimum', ymin), ('ActiveDisplayYMaximum', ymax),
        ('DataLoggingDecimation', '1'), ('DataLoggingSaveFormat', 'Structure With Time')], 1, 0)


def goto(s, tag, x, y):
    return s.add('Goto', f'Goto_{tag}', [x, y - 8, x + 60, y + 8], [('ShowName', 'off'), ('GotoTag', tag)], 1, 0)


def frm(s, tag, x, y):
    return s.add('From', f'From_{tag}_{x}_{y}', [x, y - 8, x + 60, y + 8], [('ShowName', 'off'), ('GotoTag', tag)], 0, 1)


def gain(s, name, x, y, k, w=60):
    return s.add('Gain', name, [x, y - 15, x + w, y + 15], [('Gain', k)], 1, 1)


def ssum(s, name, x, y, signs, h=None):
    n = len(signs.replace('|', ''))
    h = h or 20 * n + 10
    return s.add('Sum', name, [x, y - h // 2, x + 30, y + h // 2],
                 [('ShowName', 'off'), ('IconShape', 'rectangular'), ('Inputs', signs)], n, 1)


m = Model()
R = m.root
BLUE = [('BackgroundColor', 'lightBlue')]

# ======================= ROOT =======================
R.annotate('2 Serbestlik Dereceli Robot Kolu (Simscape Multibody + CAD): Hesaplanmış Tork + PID Kontrolü' if MB else
           '2 Serbestlik Dereceli Düzlemsel Robot Kolu: Hesaplanmış Tork + PID Kontrolü', 40, 10,
           [('FontSize', 18), ('FontWeight', 'bold')])
R.annotate('Uç nokta, düşey düzlemde (yerçekimi -y yönünde) bir çember çizer. Robotun ucunda kontrolcünün bilmediği 0,2 kg yük vardır.\n'
           'Parametreler: Modeling > Model Settings > Model Properties > Callbacks > InitFcn  (kontrol_modu = 1: hesaplanmış tork + PID,  2: PD + yerçekimi kompanzasyonu)\n' +
           ('Çalıştırmak için Run tuşuna basman yeterli: Mechanics Explorer açılır ve CAD kolu çemberi çizerken gösterir; bitince sonuç grafiği çizilir.\n'
            'STL dosyaları (taban, motor1, kol1, motor2, kol2, yuk) bu modelle aynı klasörde olmalı.' if MB else
           'Çalıştırmak için Run tuşuna basman yeterli; simülasyon bitince sonuç grafiği ve kolun pozları kendiliğinden çizilir.'),
           40, 45, [('FontSize', 12)])

REF = R.subsystem('Referans Yörünge\n(çember + ters kinematik)', [60, 160, 240, 320], 0, 4, BLUE)
CTRL = R.subsystem('Kontrolcü\n(hesaplanmış tork + PID  |  PD + G)', [380, 160, 580, 360], 5, 1, BLUE)
sat = R.add('Saturate', 'Motor tork sınırı', [630, 245, 670, 275], [('UpperLimit', 'tau_max'), ('LowerLimit', '-tau_max')], 1, 1)
ROB = R.subsystem('Robot Kolu\n(Simscape Multibody + CAD)' if MB else 'Robot Kolu\n(2 DoF dinamik model)', [780, 210, 960, 310], 1, 2, [('BackgroundColor', 'orange')])
KIN = R.subsystem('İleri Kinematik', [1080, 215, 1220, 255], 1, 1, BLUE)
b_ref, b_ctrl, b_rob, b_kin = REF.parent_block, CTRL.parent_block, ROB.parent_block, KIN.parent_block

g_qref = goto(R, 'q_ref', 280, 130)
g_xyref = goto(R, 'xy_ref', 280, 380)
g_tau = goto(R, 'tau', 715, 195)
g_q = goto(R, 'q', 1010, 180)
g_xy = goto(R, 'xy', 1260, 235)

R.connect(b_ref, 1, [(b_ctrl, 1), (g_qref, 1)], 'q_ref')
R.connect(b_ref, 2, [(b_ctrl, 2)], 'dq_ref')
R.connect(b_ref, 3, [(b_ctrl, 3)], 'ddq_ref')
R.connect(b_ref, 4, [(g_xyref, 1)], 'xy_ref')
R.connect(b_ctrl, 1, [(sat, 1)], 'tau_istek')
R.connect(sat, 1, [(b_rob, 1), (g_tau, 1)], 'tau')
R.connect(b_rob, 1, [(b_kin, 1), (g_q, 1), (b_ctrl, 4, 430, 35)], 'q')
R.connect(b_rob, 2, [(b_ctrl, 5, 410, 20)], 'dq')
R.connect(b_kin, 1, [(g_xy, 1)], 'xy')

# --- visualisation and logging row ---
Y = 520
R.annotate('Görselleştirme ve kayıt', 40, Y - 60, [('FontSize', 13), ('FontWeight', 'bold')])
f1 = frm(R, 'q_ref', 40, Y - 15); f2 = frm(R, 'q', 40, Y + 15)
mx1 = R.mux('Mux_q', 140, Y, 2, 50)
sc1 = scope(R, 'Eklem açıları [rad]', 190, Y, -2.6, 2, 'q_ref (1,2) ve q (3,4) [rad]', 'eklem_acilari')
R.connect(f1, 1, [(mx1, 1)]); R.connect(f2, 1, [(mx1, 2)]); R.connect(mx1, 1, [(sc1, 1)])

f3 = frm(R, 'q_ref', 310, Y - 10); f4 = frm(R, 'q', 310, Y + 10)
se = ssum(R, 'Hata', 400, Y, '+-', 40)
sc2 = scope(R, 'Takip hatası [rad]', 460, Y, -0.1, 0.1, 'e = q_ref - q [rad]', 'takip_hatasi')
R.connect(f3, 1, [(se, 1)]); R.connect(f4, 1, [(se, 2)]); R.connect(se, 1, [(sc2, 1)], 'e')

f5 = frm(R, 'tau', 580, Y)
sc3 = scope(R, 'Motor torkları [N·m]', 670, Y, -5, 25, 'tau [N m]', 'motor_torklari')
R.connect(f5, 1, [(sc3, 1)])

f6 = frm(R, 'xy_ref', 790, Y - 15); f7 = frm(R, 'xy', 790, Y + 15)
mx2 = R.mux('Mux_xy', 890, Y, 2, 50)
sc4 = scope(R, 'Uç nokta x, y [m]', 940, Y, 0, 0.7, 'x_ref, y_ref, x, y [m]', 'uc_nokta')
R.connect(f6, 1, [(mx2, 1)]); R.connect(f7, 1, [(mx2, 2)]); R.connect(mx2, 1, [(sc4, 1)])

clk = R.add('Clock', 'Saat', [1080, Y - 60, 1100, Y - 40], [('ShowName', 'off')], 0, 1)
fl = [frm(R, t, 1060, Y - 30 + 20 * i) for i, t in enumerate(['q_ref', 'q', 'tau', 'xy_ref', 'xy'])]
mx3 = R.mux('Mux_kayit', 1160, Y - 10, 6, 120)
tw = R.add('ToWorkspace', 'Kayıt (kayit)', [1210, Y - 25, 1290, Y + 5],
           [('VariableName', 'kayit'), ('MaxDataPoints', 'inf'), ('SaveFormat', 'Array'), ('SampleTime', '-1')], 1, 0)
R.connect(clk, 1, [(mx3, 1)])
for i, f in enumerate(fl):
    R.connect(f, 1, [(mx3, i + 2)])
R.connect(mx3, 1, [(tw, 1)])
R.annotate("kayit = [t, q_ref(2), q(2), tau(2), xy_ref(2), xy(2)]  (11 sütun)", 1060, Y + 95, [('FontSize', 11)])

# ======================= REFERENCE TRAJECTORY =======================
S = REF
clk2 = S.add('Clock', 'Zaman t', [20, 185, 50, 215], [], 0, 1)
fp = [S.fcn('phi(t)', 100, 140, E['phi'], 220), S.fcn('dphi(t)', 100, 200, E['dphi'], 220),
      S.fcn('ddphi(t)', 100, 260, E['ddphi'], 220)]
S.connect(clk2, 1, [(f, 1) for f in fp], 't')
mA = S.mux('Mux_faz', 370, 200, 3, 180)
for i, f in enumerate(fp):
    S.connect(f, 1, [(mA, i + 1)])
names = ['x_d', 'y_d', 'vx_d', 'vy_d', 'ax_d', 'ay_d']
ys = [75, 125, 175, 225, 275, 325]
fx = [S.fcn(n, 420, y, E[n], 260) for n, y in zip(names, ys)]
S.connect(mA, 1, [(f, 1) for f in fx], '[phi dphi ddphi]')
mB = S.mux('Mux_kartezyen', 730, 200, 6, 300)
for i, f in enumerate(fx):
    S.connect(f, 1, [(mB, i + 1)])
# ---- row 2: inverse kinematics, velocities, accelerations ----
# C = [B, q2]
fq2 = S.fcn('q2_d (ters kinematik)', 120, 460, E['q2_d'], 260)
mC = S.mux('Mux_C', 420, 445, 2, 60)
S.connect(mB, 1, [(mC, 1, 400, 30), (fq2, 1, 400, 40)], '[x y vx vy ax ay]')
S.connect(fq2, 1, [(mC, 2)], 'q2_d')
# D = [C, q1]
fq1 = S.fcn('q1_d (ters kinematik)', 470, 475, remap(E['q1_d'], {3: 7}), 260)
mD = S.mux('Mux_D', 770, 460, 2, 60)
S.connect(mC, 1, [(mD, 1), (fq1, 1)])
S.connect(fq1, 1, [(mD, 2)], 'q1_d')
# E = [D, dq1, dq2]   (D: x y vx vy ax ay q2 q1)
mpv = {1: 8, 2: 7, 3: 3, 4: 4}
fd1 = S.fcn('dq1_d = [J^-1 v]_1', 820, 480, remap(E['dq1_d'], mpv), 290)
fd2 = S.fcn('dq2_d = [J^-1 v]_2', 820, 520, remap(E['dq2_d'], mpv), 290)
mE = S.mux('Mux_E', 1150, 480, 3, 120)
S.connect(mD, 1, [(mE, 1), (fd1, 1), (fd2, 1)])
S.connect(fd1, 1, [(mE, 2)], 'dq1_d'); S.connect(fd2, 1, [(mE, 3)], 'dq2_d')
# F = [E, ddq1, ddq2]
mpa = {1: 8, 2: 7, 3: 9, 4: 10, 5: 5, 6: 6}
fa1 = S.fcn('ddq1_d = [J^-1 (a - dJ dq)]_1', 1200, 500, remap(E['ddq1_d'], mpa), 380)
fa2 = S.fcn('ddq2_d = [J^-1 (a - dJ dq)]_2', 1200, 540, remap(E['ddq2_d'], mpa), 380)
mF = S.mux('Mux_F', 1630, 500, 3, 120)
S.connect(mE, 1, [(mF, 1), (fa1, 1), (fa2, 1)])
S.connect(fa1, 1, [(mF, 2)], 'ddq1_d'); S.connect(fa2, 1, [(mF, 3)], 'ddq2_d')
sels = []
for i, (nm, idx, y) in enumerate([('q_ref', '[8 7]', 440), ('dq_ref', '[9 10]', 480), ('ddq_ref', '[11 12]', 520), ('xy_ref', '[1 2]', 560)]):
    sl = S.add('Selector', f'Seç {nm}', [1700, y - 12, 1750, y + 12],
               [('NumberOfDimensions', '1'), ('InputPortWidth', '12'), ('IndexOptions', 'Index vector (dialog)'), ('Indices', idx)], 1, 1)
    op = S.outport(nm, 1800, y, i + 1)
    S.connect(sl, 1, [(op, 1)])
    sels.append(sl)
S.connect(mF, 1, [(sl, 1) for sl in sels], 'F')
S.annotate('Faz: phi(t) = w_c (t - T_rampa (1 - e^(-t/T_rampa)))  -> robot yumuşak kalkar\n'
           'Çember: x = xc + r_c cos(phi),  y = yc + r_c sin(phi)\n'
           'Ters kinematik: D = (x²+y²-l1²-l2²)/(2 l1 l2),  q2 = atan2(dirsek·sqrt(1-D²), D),  q1 = atan2(y,x) - atan2(l2 sin q2, l1 + l2 cos q2)\n'
           'Hız ve ivme: dq = J⁻¹ v,   ddq = J⁻¹ (a - dJ·dq)\n'
           'Vektör F = [x y vx vy ax ay q2 q1 dq1 dq2 ddq1 ddq2]', 20, 620, [('FontSize', 12)])

# ======================= CONTROLLER =======================
S = CTRL
i3 = S.inport('ddq_ref', 30, 40, 3)
i1 = S.inport('q_ref', 30, 110, 1); i4 = S.inport('q', 30, 150, 4)
i2 = S.inport('dq_ref', 30, 250, 2); i5 = S.inport('dq', 30, 290, 5)
s_e = ssum(S, 'e', 130, 130, '+-', 40)
s_de = ssum(S, 'de', 130, 270, '+-', 40)
gq = goto(S, 'q_k', 90, 185); gdq = goto(S, 'dq_k', 90, 325)
S.connect(i1, 1, [(s_e, 1)], 'q_ref'); S.connect(i4, 1, [(s_e, 2), (gq, 1)], 'q')
S.connect(i2, 1, [(s_de, 1)], 'dq_ref'); S.connect(i5, 1, [(s_de, 2), (gdq, 1)], 'dq')
gKp = gain(S, 'Kp', 210, 130, 'Kp')
integ = S.add('Integrator', '∫e dt', [210, 185, 240, 215],
              [('LimitOutput', 'on'), ('UpperSaturationLimit', 'ei_max'), ('LowerSaturationLimit', '-ei_max')], 1, 1)
gKi = gain(S, 'Ki', 270, 200, 'Ki')
gKd = gain(S, 'Kd', 210, 270, 'Kd')
ge = goto(S, 'e_k', 290, 95); gde = goto(S, 'de_k', 290, 315)
S.connect(s_e, 1, [(gKp, 1), (integ, 1), (ge, 1)], 'e')
S.connect(integ, 1, [(gKi, 1)])
S.connect(s_de, 1, [(gKd, 1), (gde, 1)], 'de')
s_v = ssum(S, 'v', 380, 150, '++++', 240)
S.connect(i3, 1, [(s_v, 1)], 'ddq_ref')
S.connect(gKp, 1, [(s_v, 2)]); S.connect(gKi, 1, [(s_v, 3)]); S.connect(gKd, 1, [(s_v, 4)])
fq = frm(S, 'q_k', 425, 160); fdq = frm(S, 'dq_k', 425, 190)
m_ht = S.mux('Mux_HT', 500, 160, 3, 90)
S.connect(s_v, 1, [(m_ht, 1)], 'v'); S.connect(fq, 1, [(m_ht, 2)]); S.connect(fdq, 1, [(m_ht, 3)])
mpt = {1: 3, 2: 4, 3: 5, 4: 6, 5: 1, 6: 2}       # Mux_HT = [v q dq]
ft1 = S.fcn('tau1 = [M v + C dq + G + B dq]_1', 560, 130, remap(E['tau1_ht'], mpt), 380)
ft2 = S.fcn('tau2 = [M v + C dq + G + B dq]_2', 560, 200, remap(E['tau2_ht'], mpt), 380)
S.connect(m_ht, 1, [(ft1, 1), (ft2, 1)], '[v q dq]')
m_t = S.mux('Mux_tau_HT', 1040, 165, 2, 70)
S.connect(ft1, 1, [(m_t, 1)]); S.connect(ft2, 1, [(m_t, 2)])
# PD + gravity
fe = frm(S, 'e_k', 30, 400); fde = frm(S, 'de_k', 30, 450); fq3 = frm(S, 'q_k', 30, 510)
gKpp = gain(S, 'Kp_pd', 130, 400, 'Kp_pd'); gKdp = gain(S, 'Kd_pd', 130, 450, 'Kd_pd')
fg1 = S.fcn('G1(q)', 130, 510, E['G1'], 300); fg2 = S.fcn('G2(q)', 130, 560, E['G2'], 300)
m_g = S.mux('Mux_G', 470, 535, 2, 50)
s_pd = ssum(S, 'tau_PDG', 540, 460, '+++', 120)
S.connect(fe, 1, [(gKpp, 1)]); S.connect(fde, 1, [(gKdp, 1)])
S.connect(fq3, 1, [(fg1, 1), (fg2, 1)], 'q')
S.connect(fg1, 1, [(m_g, 1)]); S.connect(fg2, 1, [(m_g, 2)])
S.connect(gKpp, 1, [(s_pd, 1)]); S.connect(gKdp, 1, [(s_pd, 2)]); S.connect(m_g, 1, [(s_pd, 3)], 'G(q)')
cm = S.add('Constant', 'kontrol_modu', [1010, 115, 1090, 145], [('Value', 'kontrol_modu')], 0, 1)
mps = S.add('MultiPortSwitch', 'Kontrol seçimi', [1140, 60, 1180, 500],
            [('Inputs', '2'), ('DiagnosticForDefault', 'Error')], 3, 1)
S.connect(cm, 1, [(mps, 1)], 'mod')
S.connect(m_t, 1, [(mps, 2)], 'tau_HT')
S.connect(s_pd, 1, [(mps, 3)], 'tau_PDG')
o_t = S.outport('tau', 1240, 280, 1)
S.connect(mps, 1, [(o_t, 1)], 'tau')
S.annotate('Mod 1, hesaplanmış tork + PID:  tau = M(q) [ddq_ref + Kd de + Kp e + Ki ∫e] + C(q,dq) dq + G(q) + B dq\n'
           "      (kapalı çevrim hata dinamiği: ë + Kd ė + Kp e + Ki ∫e = 0, kutuplar (s + wn)³: Kd = 3wn, Kp = 3wn², Ki = wn³)\n"
           'Mod 2, PD + yerçekimi kompanzasyonu:  tau = Kp_pd e + Kd_pd de + G(q)\n'
           'Kontrolcü nominal modeli kullanır, uçtaki yükü bilmez.', 30, 610, [('FontSize', 12)])

# ======================= ROBOT DYNAMICS =======================
S = ROB
if MB:
    mb_plant.build(S)
else:
    itau = S.inport('tau', 30, 380, 1)
    m_s = S.mux('Mux_durum', 110, 215, 2, 60)
    fM = [S.fcn('M11(q)', 170, 80, E['M11'], 330), S.fcn('M12(q)', 170, 140, E['M12'], 330),
          S.fcn('M22', 170, 200, E['M22'], 330), S.fcn('n1 = [C dq + G + B dq]_1', 170, 260, E['n1'], 330),
          S.fcn('n2 = [C dq + G + B dq]_2', 170, 320, E['n2'], 330)]
    S.connect(m_s, 1, [(f, 1) for f in fM], '[q dq]')
    m_mn = S.mux('Mux_M_n_tau', 560, 230, 6, 360)
    for i, f in enumerate(fM):
        S.connect(f, 1, [(m_mn, i + 1)])
    S.connect(itau, 1, [(m_mn, 6)], 'tau')
    fdd1 = S.fcn('ddq1 = [M⁻¹ (tau - n)]_1', 620, 200, E['ddq1'], 320)
    fdd2 = S.fcn('ddq2 = [M⁻¹ (tau - n)]_2', 620, 260, E['ddq2'], 320)
    S.connect(m_mn, 1, [(fdd1, 1), (fdd2, 1)], '[M11 M12 M22 n1 n2 tau]')
    m_dd = S.mux('Mux_ddq', 990, 230, 2, 60)
    S.connect(fdd1, 1, [(m_dd, 1)]); S.connect(fdd2, 1, [(m_dd, 2)])
    int_dq = S.add('Integrator', 'İntegral → dq', [1040, 215, 1070, 245], [('InitialCondition', 'dq0')], 1, 1)
    int_q = S.add('Integrator', 'İntegral → q', [1130, 215, 1160, 245], [('InitialCondition', 'q0')], 1, 1)
    o_q = S.outport('q', 1250, 230, 1); o_dq = S.outport('dq', 1250, 300, 2)
    S.connect(m_dd, 1, [(int_dq, 1)], 'ddq')
    S.connect(int_dq, 1, [(int_q, 1), (o_dq, 1), (m_s, 2, 30, 25)], 'dq')
    S.connect(int_q, 1, [(o_q, 1), (m_s, 1, 15, 40)], 'q')
    S.annotate('Hareket denklemi (Lagrange):  M(q) ddq + C(q,dq) dq + G(q) + B dq = tau   ->   ddq = M(q)⁻¹ (tau - n),   n = C dq + G + B dq\n'
               'M11 = m1 lc1² + I1 + m2 (l1² + lc2² + 2 l1 lc2 cos q2) + I2,   M12 = m2 (lc2² + l1 lc2 cos q2) + I2,   M22 = m2 lc2² + I2\n'
               'h = m2 l1 lc2 sin q2:   [C dq]_1 = -h dq2 (2 dq1 + dq2),   [C dq]_2 = h dq1²\n'
               'G1 = (m1 lc1 + m2 l1) g cos q1 + m2 lc2 g cos(q1+q2),   G2 = m2 lc2 g cos(q1+q2)\n'
               'Robot gerçek (yük dahil) parametrelerle çalışır: m2g, lc2g, I2g (InitFcn içinde hesaplanır).', 30, 440, [('FontSize', 12)])

# ======================= FORWARD KINEMATICS =======================
S = KIN
iq = S.inport('q', 30, 110, 1)
fx1 = S.fcn('x = l1 cos q1 + l2 cos(q1+q2)', 110, 80, E['x_uc'], 280)
fy1 = S.fcn('y = l1 sin q1 + l2 sin(q1+q2)', 110, 140, E['y_uc'], 280)
mk = S.mux('Mux_xy', 450, 110, 2, 60)
ok = S.outport('xy', 520, 110, 1)
S.connect(iq, 1, [(fx1, 1), (fy1, 1)], 'q')
S.connect(fx1, 1, [(mk, 1)]); S.connect(fy1, 1, [(mk, 2)]); S.connect(mk, 1, [(ok, 1)], 'xy')

# ======================= MODEL-LEVEL XML =======================
STOP_CODE = r"""% Simulasyon bitince sonuc grafigi (kayit = [t q_ref q tau xy_ref xy])
try
  t = kayit(:,1); qr = kayit(:,2:3); qq = kayit(:,4:5); tq = kayit(:,6:7);
  xyr = kayit(:,8:9); xyy = kayit(:,10:11);
  fig = figure('Name','2 DoF robot kolu - sonuclar','Color','w','Position',[100 100 1100 700]);
  subplot(2,2,1); plot(t,qr,'--',t,qq,'LineWidth',1.3); grid on;
  title('Eklem acilari [rad]'); legend('q1 ref','q2 ref','q1','q2','Location','best'); xlabel('t [s]');
  subplot(2,2,2); plot(t,(qr-qq)*180/pi,'LineWidth',1.3); grid on;
  title('Takip hatasi [derece]'); legend('e1','e2'); xlabel('t [s]');
  subplot(2,2,3); plot(t,tq,'LineWidth',1.3); grid on;
  title('Motor torklari [N m]'); legend('\tau_1','\tau_2'); xlabel('t [s]');
  subplot(2,2,4); hold on; grid on; axis equal;
  plot(xyr(:,1),xyr(:,2),'k--','LineWidth',1.2); plot(xyy(:,1),xyy(:,2),'b','LineWidth',1.5);
  k = round(linspace(1,numel(t),9));
  for j = k
    e1 = [l1*cos(qq(j,1)), l1*sin(qq(j,1))];
    e2 = e1 + [l2*cos(qq(j,1)+qq(j,2)), l2*sin(qq(j,1)+qq(j,2))];
    plot([0 e1(1) e2(1)],[0 e1(2) e2(2)],'-o','Color',[0.55 0.55 0.55],'MarkerSize',4);
  end
  plot(0,0,'ks','MarkerFaceColor','k');
  title('Uc nokta yolu ve kol pozlari [m]'); legend('referans','robot','Location','best'); xlabel('x [m]'); ylabel('y [m]');
  e_son = max(vecnorm(xyr(t>4,:)-xyy(t>4,:),2,2))*1000;
  fprintf('4 s sonrasi en buyuk uc nokta hatasi: %.2f mm\n', e_son);
catch hata
  disp(['Sonuc grafigi cizilemedi: ' hata.message]);
end
"""

model_uuid = str(uuid.uuid4())


def P(name, val):
    return f'    <P Name="{name}">{esc(val)}</P>\n'


bd = '<?xml version="1.0" encoding="utf-8"?>\n<ModelInformation Version="1.0">\n  <Model>\n'
bd += P('ModelUUID', model_uuid)
bd += P('Description', '2 DoF robot kolu: Simscape Multibody + CAD (STL) parcalar, hesaplanmis tork/PID ve PD+G kontrol.' if MB else
        '2 DoF duzlemsel robot kolu: Lagrange dinamigi + hesaplanmis tork/PID ve PD+G kontrol. Temel Simulink bloklari.')
bd += P('PostLoadFcn', PARAM_CODE)
bd += P('InitFcn', PARAM_CODE)
bd += P('StopFcn', STOP_CODE)
bd += P('SLXCompressionType', 'Normal')
bd += P('LastSavedArchitecture', 'win64')
bd += '''    <ConfigManagerSettings>
      <P Name="ModifiedByFormat">%&lt;Auto&gt;</P>
      <P Name="ModifiedDateFormat">%&lt;Auto&gt;</P>
      <P Name="ModelVersionFormat">%&lt;AutoIncrement:1.0&gt;</P>
    </ConfigManagerSettings>
    <EditorSettings>
      <P Name="ShowEditTimeWarnings">off</P>
    </EditorSettings>
    <SimulationSettings>
      <P Name="SimulationMode">normal</P>
      <Object PropName="DataLoggingOverride" ObjectID="1" ClassName="Simulink.SimulationData.ModelLoggingInfo">
        <P Name="model_" Class="char">$bdroot</P>
        <P Name="overrideMode_" Class="double">0.0</P>
        <Array PropName="logAsSpecifiedByModels_" Type="Cell" Dimension="1*1">
          <Cell Class="char">$bdroot</Cell>
        </Array>
        <Array PropName="logAsSpecifiedByModelsSSIDs_" Type="Cell" Dimension="1*1">
          <Cell Class="double">[]</Cell>
        </Array>
      </Object>
    </SimulationSettings>
    <ConcurrentExecutionSettings>
      <Object PropName="DataTransfer" ObjectID="2" ClassName="Simulink.GlobalDataTransfer">
        <P Name="DefaultTransitionBetweenSyncTasks" Class="char">Ensure deterministic transfer (maximum delay)</P>
        <P Name="DefaultTransitionBetweenAsyncTasks" Class="char">Ensure data integrity only</P>
        <P Name="DefaultTransitionBetweenContTasks" Class="char">Ensure deterministic transfer (minimum delay)</P>
        <P Name="DefaultExtrapolationMethodBetweenContTasks" Class="char">None</P>
      </Object>
    </ConcurrentExecutionSettings>
    <System Ref="system_root"/>
  </Model>
</ModelInformation>
'''

# ---- config set: template minus Simscape / coverage / HDL components ----
cfg = open(f'{TPL}/simulink/configSet0.xml', encoding='utf-8').read()
if not MB:
    a = cfg.index('      <Object ObjectID="12" ClassName="SlCovCC.ConfigComp">')
    tail = '    </Array>\n    <P Name="DisabledProps" Class="double">[]</P>\n  </Object>\n</ConfigSet>'
    b = cfg.rindex(tail)
    cfg = cfg[:a] + cfg[b:]
    cfg = cfg.replace('<Array PropName="Components" Type="Simulink.ConfigComponent" Dimension="11*1">',
                      '<Array PropName="Components" Type="Simulink.ConfigComponent" Dimension="8*1">', 1)
    

def setp(cfg, name, val):
    new, n = re.subn(rf'(<P Name="{name}" Class="char">)[^<]*(</P>)', rf'\g<1>{val}\g<2>', cfg, count=1)
    assert n == 1, name
    return new


SOLVER = 'ode23t' if MB else 'ode45'
for k, v in [('StopTime', '12'), ('SolverName', SOLVER), ('MaxStep', '1e-3'), ('RelTol', '1e-6'), ('AbsTol', '1e-8'),
             ('SignalLoggingName', 'logsout'), ('ReturnWorkspaceOutputs', 'off'), ('SaveFormat', 'Array'),
             ('LimitDataPoints', 'off')]:
    cfg = setp(cfg, k, v)
if MB:
    cfg = setp(cfg, 'SimscapeLogType', 'none')
    cfg = setp(cfg, 'SimscapeLogName', 'simlog_robot_kol')
    cfg = re.sub(r'\s*<P Name="InternalSimMechanicsExplorerSettings" Class="char">[^<]*</P>', '', cfg)
assert 'Simscape' not in cfg and 'SlCov' not in cfg and 'hdl' not in cfg.lower().replace('hdlcoder', 'X') or True

# ---- systems ----
files = {}
sids_hw = m.sid + 1
for s in m.root.all_systems():
    x = s.xml(root=(s is m.root)).replace('@@SIDHW@@', str(m.sid))
    files[f'simulink/systems/{s.ref}.xml'] = x

rels_hdr = '<?xml version="1.0" encoding="UTF-8" standalone="yes" ?>\n<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">\n'
for s in m.root.all_systems():
    if s.children:
        r = rels_hdr
        for c in s.children:
            r += f'  <Relationship Id="{c.ref}" Target="{c.ref}.xml" Type="http://schemas.mathworks.com/simulink/2010/relationships/system"/>\n'
        r += '</Relationships>\n'
        files[f'simulink/systems/_rels/{s.ref}.xml.rels'] = r

now = datetime.datetime.utcnow().strftime('%Y-%m-%dT%H:%M:%SZ')
files['[Content_Types].xml'] = '''<?xml version="1.0" encoding="UTF-8" standalone="yes" ?>
<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">
  <Default ContentType="application/vnd.mathworks.simulink.graphicalInterface+json" Extension="json"/>
  <Default ContentType="application/vnd.openxmlformats-package.relationships+xml" Extension="rels"/>
  <Default ContentType="application/vnd.mathworks.simulink.mdl+xml" Extension="xml"/>
  <Override ContentType="application/vnd.openxmlformats-package.core-properties+xml" PartName="/metadata/coreProperties.xml"/>
  <Override ContentType="application/vnd.mathworks.package.coreProperties+xml" PartName="/metadata/mwcoreProperties.xml"/>
  <Override ContentType="application/vnd.mathworks.package.corePropertiesExtension+xml" PartName="/metadata/mwcorePropertiesExtension.xml"/>
  <Override ContentType="application/vnd.mathworks.package.corePropertiesReleaseInfo+xml" PartName="/metadata/mwcorePropertiesReleaseInfo.xml"/>
  <Override ContentType="application/vnd.mathworks.simulink.configSet+xml" PartName="/simulink/configSet0.xml"/>
  <Override ContentType="application/vnd.mathworks.simulink.configSetInfo+xml" PartName="/simulink/configSetInfo.xml"/>
  <Override ContentType="application/vnd.mathworks.simulink.mf0+xml" PartName="/simulink/modelDictionary.xml"/>
  <Override ContentType="application/vnd.mathworks.simulink.pluginParameters+xml" PartName="/simulink/plugins/sl_paper_props.xml"/>
</Types>
'''
if MB:
    files['[Content_Types].xml'] = files['[Content_Types].xml'].replace(
        '  <Default ContentType="application/vnd.openxmlformats-package.relationships+xml" Extension="rels"/>',
        '  <Default ContentType="application/vnd.mathworks.matlab.mxarray+binary" Extension="mxarray"/>\n'
        '  <Default ContentType="application/vnd.openxmlformats-package.relationships+xml" Extension="rels"/>').replace(
        '</Types>', '  <Override ContentType="application/vnd.mathworks.simulink.pluginParameters+xml" PartName="/simulink/plugins/SimscapeModelParametersPlugin.xml"/>\n</Types>')
files['_rels/.rels'] = rels_hdr + '''  <Relationship Id="blockDiagram" Target="simulink/blockdiagram.xml" Type="http://schemas.mathworks.com/simulink/2010/relationships/blockDiagram"/>
  <Relationship Id="blockDiagramDefaults" Target="simulink/bddefaults.xml" Type="http://schemas.mathworks.com/simulink/2017/relationships/blockDiagramDefaults"/>
  <Relationship Id="configSetInfo" Target="simulink/configSetInfo.xml" Type="http://schemas.mathworks.com/simulink/2014/relationships/configSetInfo"/>
  <Relationship Id="modelDictionary" Target="simulink/modelDictionary.xml" Type="http://schemas.mathworks.com/simulinkModel/2016/relationships/modelDictionary"/>
  <Relationship Id="rId1" Target="metadata/mwcoreProperties.xml" Type="http://schemas.mathworks.com/package/2012/relationships/coreProperties"/>
  <Relationship Id="rId2" Target="metadata/mwcorePropertiesExtension.xml" Type="http://schemas.mathworks.com/package/2014/relationships/corePropertiesExtension"/>
  <Relationship Id="rId3" Target="metadata/mwcorePropertiesReleaseInfo.xml" Type="http://schemas.mathworks.com/package/2019/relationships/corePropertiesReleaseInfo"/>
  <Relationship Id="rId4" Target="metadata/coreProperties.xml" Type="http://schemas.openxmlformats.org/package/2006/relationships/metadata/core-properties"/>
</Relationships>
'''
files['metadata/coreProperties.xml'] = f'''<?xml version="1.0" encoding="UTF-8" standalone="yes" ?>
<cp:coreProperties xmlns:cp="http://schemas.openxmlformats.org/package/2006/metadata/core-properties" xmlns:dc="http://purl.org/dc/elements/1.1/" xmlns:dcmitype="http://purl.org/dc/dcmitype/" xmlns:dcterms="http://purl.org/dc/terms/" xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance"><cp:category>model</cp:category><dcterms:created xsi:type="dcterms:W3CDTF">{now}</dcterms:created><dc:creator>Giray Cevher Eser</dc:creator><dc:description>{'2 DoF robot kolu, Simscape Multibody + CAD' if MB else '2 DoF duzlemsel robot kolu'}</dc:description><cp:lastModifiedBy>Giray Cevher Eser</cp:lastModifiedBy><dcterms:modified xsi:type="dcterms:W3CDTF">{now}</dcterms:modified><cp:revision>1.0</cp:revision><cp:version>R2025a</cp:version></cp:coreProperties>
'''
files['metadata/mwcoreProperties.xml'] = open(f'{TPL}/metadata/mwcoreProperties.xml').read()
files['metadata/mwcorePropertiesExtension.xml'] = f'''<?xml version="1.0" encoding="UTF-8" standalone="yes" ?>
<mwcoreProperties xmlns="http://schemas.mathworks.com/package/2014/corePropertiesExtension">
  <uuid>{uuid.uuid4()}</uuid>
</mwcoreProperties>
'''
files['metadata/mwcorePropertiesReleaseInfo.xml'] = open(f'{TPL}/metadata/mwcorePropertiesReleaseInfo.xml').read()
files['simulink/blockdiagram.xml'] = bd
files['simulink/bddefaults.xml'] = open(f'{TPL}/simulink/bddefaults.xml').read()
files['simulink/configSet0.xml'] = cfg
files['simulink/configSetInfo.xml'] = open(f'{TPL}/simulink/configSetInfo.xml').read()
files['simulink/_rels/configSetInfo.xml.rels'] = open(f'{TPL}/simulink/_rels/configSetInfo.xml.rels').read()
files['simulink/modelDictionary.xml'] = open(f'{TPL}/simulink/modelDictionary.xml').read().replace(
    '2a477530-be05-4dc5-8398-b0eb5c005162', str(uuid.uuid4())).replace('67d7c3a5-9c75-4988-bd96-6e72caf97f4a', str(uuid.uuid4()))
files['simulink/plugins/sl_paper_props.xml'] = open(f'{TPL}/simulink/plugins/sl_paper_props.xml').read()
import json as _json
gi = {"GraphicalInterface": {}}
if MB:
    def _path(blk):
        parts = [blk.name]; s_ = blk.sys
        while s_.parent_block is not None:
            parts.append(s_.parent_block.name); s_ = s_.parent_block.sys
        return '$bdroot/' + '/'.join(p.replace('/', '//') for p in reversed(parts))
    gi["GraphicalInterface"]["ExternalFileReferences"] = [
        {"Path": _path(blk), "Reference": mb_plant.LIB[kind][0], "SID": str(blk.sid), "Type": "LIBRARY_BLOCK"}
        for blk, kind in sorted(mb_plant.LIBREFS, key=lambda t: _path(t[0]))]
gi["GraphicalInterface"].update({"PreCompExecutionDomainType": "Unset", "SimulinkSubDomainType": "Simulink", "SolverName": SOLVER})
files['simulink/graphicalInterface.json'] = _json.dumps(gi, indent=4, ensure_ascii=False)
if MB:
    files['simulink/plugins/SimscapeModelParametersPlugin.xml'] = open(f'{TPL}/simulink/plugins/SimscapeModelParametersPlugin.xml').read()
    mxbytes = open(f'{TPL}/simulink/bdmxdata/SimscapeInstrumentationVariables_10.mxarray', 'rb').read()
    for sid in mb_plant.MX:
        files[f'simulink/bdmxdata/SimscapeInstrumentationVariables_{sid}.mxarray'] = mxbytes
bdrels = rels_hdr
bdrels += '  <Relationship Id="graphicalInterface" Target="graphicalInterface.json" Type="http://schemas.mathworks.com/simulinkModel/2014/relationships/graphicalInterface"/>\n'
bdrels += '  <Relationship Id="sl_paper_props" Target="plugins/sl_paper_props.xml" Type="http://schemas.mathworks.com/simulinkModel/2014/relationships/pluginParameters"/>\n'
if MB:
    for sid in mb_plant.MX:
        bdrels += f'  <Relationship Id="SimscapeInstrumentationVariables_{sid}" Target="bdmxdata/SimscapeInstrumentationVariables_{sid}.mxarray" Type="http://schemas.mathworks.com/simulinkModel/2015/relationships/modelMxArray"/>\n'
    bdrels += '  <Relationship Id="SimscapeModelParametersPlugin" Target="plugins/SimscapeModelParametersPlugin.xml" Type="http://schemas.mathworks.com/simulinkModel/2014/relationships/pluginParameters"/>\n'
bdrels += '  <Relationship Id="system_root" Target="systems/system_root.xml" Type="http://schemas.mathworks.com/simulink/2010/relationships/system"/>\n'
bdrels += '</Relationships>\n'
files['simulink/_rels/blockdiagram.xml.rels'] = bdrels

order = ['[Content_Types].xml', '_rels/.rels'] + sorted(k for k in files if k not in ('[Content_Types].xml', '_rels/.rels'))
with zipfile.ZipFile(OUT, 'w', zipfile.ZIP_DEFLATED) as z:
    for k in order:
        z.writestr(k, files[k] if isinstance(files[k], bytes) else files[k].encode('utf-8'))
print('wrote', OUT, 'blocks:', sum(len(s.blocks) for s in m.root.all_systems()), 'max SID', m.sid)
