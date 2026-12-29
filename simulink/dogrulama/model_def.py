# Model definition (shared by the .slx writer and the Python check simulation)
import math

PARAM_CODE = r"""% ================= 2 DoF DUZLEMSEL ROBOT KOLU - PARAMETRELER =================
% Bu kod model acildiginda (PostLoadFcn) ve her simulasyondan once (InitFcn) calisir.
% Degistirmek icin: Modeling > Model Settings > Model Properties > Callbacks > InitFcn
% (PostLoadFcn icindeki kopya sadece model acilinca degiskenleri hazirlar.)

% --- Baglanti (link) parametreleri: ince cubuk varsayimi ---
m1  = 1.0;   m2  = 0.8;            % kutle [kg]
l1  = 0.5;   l2  = 0.4;            % uzunluk [m]
lc1 = l1/2;  lc2 = l2/2;           % eklemden kutle merkezine uzaklik [m]
I1  = m1*l1^2/12;  I2 = m2*l2^2/12;% kutle merkezi etrafinda atalet [kg m^2]
g   = 9.81;                        % yercekimi [m/s^2] (-y yonunde)
b1  = 0.10;  b2  = 0.10;           % eklem viskoz surtunmesi [N m s/rad]

% --- Uctaki yuk (kontrolcu bunu BILMEZ, gercek robotta vardir) ---
m_yuk = 0.2;                       % [kg]  (0 yaparsan model birebir bilinir)
m2g  = m2 + m_yuk;                                  % gercek 2. baglanti kutlesi
lc2g = (m2*lc2 + m_yuk*l2)/m2g;                     % gercek kutle merkezi
I2g  = I2 + m2*(lc2-lc2g)^2 + m_yuk*(l2-lc2g)^2;    % paralel eksen teoremi

% --- Baslangic kosullari ---
q0  = [0.8; -1.2];                 % [rad]  (referansin baslangicindan biraz farkli)
dq0 = [0; 0];                      % [rad/s]

% --- Referans yorunge: uc nokta cember cizer ---
xc = 0.45;  yc = 0.25;  r_c = 0.15;% cember merkezi ve yaricapi [m]
T_tur   = 4;                       % bir tur suresi [s]
T_rampa = 0.5;                     % yumusak kalkis zaman sabiti [s]
w_c     = 2*pi/T_tur;              % acisal hiz [rad/s]
dirsek  = -1;                      % -1: dirsek yukari, +1: dirsek asagi

% --- Kontrolcu ---
kontrol_modu = 1;                  % 1: hesaplanmis tork (computed torque)
                                   % 2: PD + yercekimi kompanzasyonu
% Hesaplanmis tork + PID dis dongu: hata dinamigi (s+wn)^3 -> Kd=3wn, Kp=3wn^2, Ki=wn^3
wn = 10;                                  % [rad/s]
Kp = [3*wn^2 3*wn^2];  Kd = [3*wn 3*wn];  Ki = [wn^3 wn^3];
ei_max = 0.5;                             % integral sinirlamasi (anti-windup) [rad s]
Kp_pd = [120 60];   Kd_pd = [12 6];    % PD+G [N m/rad], [N m s/rad]
tau_max = 25;                          % motor tork siniri [N m]
"""

PARAMS = dict(m1=1.0, m2=0.8, l1=0.5, l2=0.4, g=9.81, b1=0.10, b2=0.10, m_yuk=0.2,
              xc=0.45, yc=0.25, r_c=0.15, T_tur=4.0, T_rampa=0.5, dirsek=-1.0,
              kontrol_modu=1, Kp=[300, 300], Kd=[30, 30], Ki=[1000, 1000], ei_max=0.5, Kp_pd=[120, 60], Kd_pd=[12, 6],
              tau_max=25.0, q0=[0.8, -1.2], dq0=[0.0, 0.0])


def derived(p):
    p = dict(p)
    p['lc1'] = p['l1'] / 2; p['lc2'] = p['l2'] / 2
    p['I1'] = p['m1'] * p['l1'] ** 2 / 12; p['I2'] = p['m2'] * p['l2'] ** 2 / 12
    p['m2g'] = p['m2'] + p['m_yuk']
    p['lc2g'] = (p['m2'] * p['lc2'] + p['m_yuk'] * p['l2']) / p['m2g']
    p['I2g'] = p['I2'] + p['m2'] * (p['lc2'] - p['lc2g']) ** 2 + p['m_yuk'] * (p['l2'] - p['lc2g']) ** 2
    p['w_c'] = 2 * math.pi / p['T_tur']
    return p


# ---------- Fcn expressions (MATLAB syntax, u(k) = k-th element of the input vector) ----------
E = {}
# Reference trajectory, input u = t
E['phi'] = 'w_c*(u(1) - T_rampa*(1-exp(-u(1)/T_rampa)))'
E['dphi'] = 'w_c*(1-exp(-u(1)/T_rampa))'
E['ddphi'] = 'w_c/T_rampa*exp(-u(1)/T_rampa)'
# input u = [phi dphi ddphi]
E['x_d'] = 'xc + r_c*cos(u(1))'
E['y_d'] = 'yc + r_c*sin(u(1))'
E['vx_d'] = '-r_c*sin(u(1))*u(2)'
E['vy_d'] = 'r_c*cos(u(1))*u(2)'
E['ax_d'] = '-r_c*cos(u(1))*u(2)^2 - r_c*sin(u(1))*u(3)'
E['ay_d'] = '-r_c*sin(u(1))*u(2)^2 + r_c*cos(u(1))*u(3)'
# Inverse kinematics, u = [x y]
_D = '((u(1)^2+u(2)^2-l1^2-l2^2)/(2*l1*l2))'
E['q2_d'] = f'atan2(dirsek*sqrt(1-{_D}^2), {_D})'
# u = [x y q2]
E['q1_d'] = 'atan2(u(2),u(1)) - atan2(l2*sin(u(3)), l1+l2*cos(u(3)))'
# Inverse velocity kinematics, u = [q1 q2 vx vy]
E['dq1_d'] = '(l2*cos(u(1)+u(2))*u(3) + l2*sin(u(1)+u(2))*u(4))/(l1*l2*sin(u(2)))'
E['dq2_d'] = '(-(l1*cos(u(1))+l2*cos(u(1)+u(2)))*u(3) - (l1*sin(u(1))+l2*sin(u(1)+u(2)))*u(4))/(l1*l2*sin(u(2)))'
# Inverse acceleration kinematics, u = [q1 q2 dq1 dq2 ax ay]
_BX = '(u(5)+l1*cos(u(1))*u(3)^2+l2*cos(u(1)+u(2))*(u(3)+u(4))^2)'
_BY = '(u(6)+l1*sin(u(1))*u(3)^2+l2*sin(u(1)+u(2))*(u(3)+u(4))^2)'
E['ddq1_d'] = f'(l2*cos(u(1)+u(2))*{_BX} + l2*sin(u(1)+u(2))*{_BY})/(l1*l2*sin(u(2)))'
E['ddq2_d'] = f'(-(l1*cos(u(1))+l2*cos(u(1)+u(2)))*{_BX} - (l1*sin(u(1))+l2*sin(u(1)+u(2)))*{_BY})/(l1*l2*sin(u(2)))'

# Controller (nominal model, no payload), u = [q1 q2 dq1 dq2 v1 v2]
E['tau1_ht'] = ('(m1*lc1^2+I1+m2*(l1^2+lc2^2+2*l1*lc2*cos(u(2)))+I2)*u(5)'
                ' + (m2*(lc2^2+l1*lc2*cos(u(2)))+I2)*u(6)'
                ' - m2*l1*lc2*sin(u(2))*u(4)*(2*u(3)+u(4))'
                ' + (m1*lc1+m2*l1)*g*cos(u(1)) + m2*lc2*g*cos(u(1)+u(2)) + b1*u(3)')
E['tau2_ht'] = ('(m2*(lc2^2+l1*lc2*cos(u(2)))+I2)*u(5) + (m2*lc2^2+I2)*u(6)'
                ' + m2*l1*lc2*sin(u(2))*u(3)^2 + m2*lc2*g*cos(u(1)+u(2)) + b2*u(4)')
# Gravity vector (nominal), u = [q1 q2]
E['G1'] = '(m1*lc1+m2*l1)*g*cos(u(1)) + m2*lc2*g*cos(u(1)+u(2))'
E['G2'] = 'm2*lc2*g*cos(u(1)+u(2))'

# Plant (true robot incl. payload), u = [q1 q2 dq1 dq2]
E['M11'] = 'm1*lc1^2 + I1 + m2g*(l1^2 + lc2g^2 + 2*l1*lc2g*cos(u(2))) + I2g'
E['M12'] = 'm2g*(lc2g^2 + l1*lc2g*cos(u(2))) + I2g'
E['M22'] = 'm2g*lc2g^2 + I2g + 0*u(1)'
E['n1'] = ('-m2g*l1*lc2g*sin(u(2))*u(4)*(2*u(3)+u(4))'
           ' + (m1*lc1+m2g*l1)*g*cos(u(1)) + m2g*lc2g*g*cos(u(1)+u(2)) + b1*u(3)')
E['n2'] = 'm2g*l1*lc2g*sin(u(2))*u(3)^2 + m2g*lc2g*g*cos(u(1)+u(2)) + b2*u(4)'
# u = [M11 M12 M22 n1 n2 tau1 tau2]
E['ddq1'] = '(u(3)*(u(6)-u(4)) - u(2)*(u(7)-u(5)))/(u(1)*u(3)-u(2)^2)'
E['ddq2'] = '(u(1)*(u(7)-u(5)) - u(2)*(u(6)-u(4)))/(u(1)*u(3)-u(2)^2)'

# Forward kinematics, u = [q1 q2]
E['x_uc'] = 'l1*cos(u(1)) + l2*cos(u(1)+u(2))'
E['y_uc'] = 'l1*sin(u(1)) + l2*sin(u(1)+u(2))'
