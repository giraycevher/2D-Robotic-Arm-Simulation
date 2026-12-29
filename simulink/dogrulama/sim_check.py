# Python check: simulates exactly the same Fcn expressions that are in the .slx
import re, math, sys, json
import numpy as np
from scipy.integrate import solve_ivp
from model_def import E, PARAMS, derived

def compile_expr(s):
    py = re.sub(r'u\((\d+)\)', lambda m: f'u[{int(m.group(1))-1}]', s).replace('^', '**')
    return compile(py, s, 'eval')

C = {k: compile_expr(v) for k, v in E.items()}

def run(mode=1, m_yuk=None, T=10.0, out=None):
    p = dict(PARAMS)
    p['kontrol_modu'] = mode
    if m_yuk is not None: p['m_yuk'] = m_yuk
    p = derived(p)
    ns = dict(p, cos=np.cos, sin=np.sin, exp=np.exp, sqrt=np.sqrt, atan2=np.arctan2)
    f = lambda k, u: float(eval(C[k], ns, {'u': u}))

    def ref(t):
        ph = [f('phi', [t]), f('dphi', [t]), f('ddphi', [t])]
        x, y = f('x_d', ph), f('y_d', ph)
        vx, vy, ax, ay = f('vx_d', ph), f('vy_d', ph), f('ax_d', ph), f('ay_d', ph)
        q2 = f('q2_d', [x, y]); q1 = f('q1_d', [x, y, q2])
        dq1 = f('dq1_d', [q1, q2, vx, vy]); dq2 = f('dq2_d', [q1, q2, vx, vy])
        ddq1 = f('ddq1_d', [q1, q2, dq1, dq2, ax, ay]); ddq2 = f('ddq2_d', [q1, q2, dq1, dq2, ax, ay])
        return np.array([q1, q2]), np.array([dq1, dq2]), np.array([ddq1, ddq2]), np.array([x, y])

    Kp, Kd = np.array(p['Kp']), np.array(p['Kd'])
    Kpp, Kdp = np.array(p['Kp_pd']), np.array(p['Kd_pd'])

    Ki = np.array(p['Ki'])
    def ctrl(t, q, dq, ei):
        qd, dqd, ddqd, _ = ref(t)
        e, de = qd - q, dqd - dq
        v = ddqd + Kd * de + Kp * e + Ki * ei
        uu = [q[0], q[1], dq[0], dq[1], v[0], v[1]]
        tau_ht = np.array([f('tau1_ht', uu), f('tau2_ht', uu)])
        G = np.array([f('G1', list(q)), f('G2', list(q))])
        tau_pd = Kpp * e + Kdp * de + G
        tau = tau_ht if p['kontrol_modu'] == 1 else tau_pd
        return np.clip(tau, -p['tau_max'], p['tau_max']), e

    def rhs(t, s):
        q, dq, ei = s[:2], s[2:4], s[4:]
        tau, e = ctrl(t, q, dq, ei)
        dei = [0.0 if (ei[i] >= p['ei_max'] and e[i] > 0) or (ei[i] <= -p['ei_max'] and e[i] < 0) else e[i] for i in range(2)]
        uq = [q[0], q[1], dq[0], dq[1]]
        M11, M12, M22 = f('M11', uq), f('M12', uq), f('M22', uq)
        n1, n2 = f('n1', uq), f('n2', uq)
        uu = [M11, M12, M22, n1, n2, tau[0], tau[1]]
        return [dq[0], dq[1], f('ddq1', uu), f('ddq2', uu), dei[0], dei[1]]

    t_eval = np.linspace(0, T, 2001)
    sol = solve_ivp(rhs, [0, T], p['q0'] + p['dq0'] + [0.0, 0.0], t_eval=t_eval, rtol=1e-8, atol=1e-10, max_step=1e-3)
    t = sol.t; q = sol.y[:2].T; dq = sol.y[2:4].T; ei = sol.y[4:].T
    R = [ref(ti) for ti in t]
    qd = np.array([r[0] for r in R]); xyd = np.array([r[3] for r in R])
    tau = np.array([ctrl(ti, q[i], dq[i], ei[i])[0] for i, ti in enumerate(t)])
    xy = np.array([[f('x_uc', list(qq)), f('y_uc', list(qq))] for qq in q])
    return dict(t=t, q=q, dq=dq, qd=qd, xyd=xyd, xy=xy, tau=tau, p=p, ref=ref)


def check_reference():
    # dq_ref must equal d/dt q_ref, ddq_ref = d/dt dq_ref (finite difference test)
    r = run(1, T=0.01)['ref']
    worst = 0
    for t in np.linspace(0.05, 9.9, 60):
        h = 1e-5
        qa, dqa, ddqa, _ = r(t - h); qb, dqb, ddqb, _ = r(t + h); q, dq, ddq, xy = r(t)
        worst = max(worst, np.max(np.abs((qb - qa) / (2 * h) - dq)), np.max(np.abs((dqb - dqa) / (2 * h) - ddq)))
    return worst


if __name__ == '__main__':
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    outdir = sys.argv[1]
    print('reference derivative consistency (max abs err):', check_reference())
    res = {}
    for mode, name in [(1, 'Hesaplanmis tork'), (2, 'PD + yercekimi')]:
        for my in [0.0, 0.2]:
            R = run(mode, my)
            e = R['qd'] - R['q']; ss = R['t'] > 4
            exy = np.linalg.norm(R['xyd'] - R['xy'], axis=1)
            res[f'mod{mode}_yuk{my}'] = dict(max_e_ss_deg=float(np.degrees(np.max(np.abs(e[ss])))),
                                            max_exy_ss_mm=float(1000 * np.max(exy[ss])),
                                            max_tau=float(np.max(np.abs(R['tau']))),
                                            sat_frac=float(np.mean(np.abs(R['tau']) >= R['p']['tau_max'] - 1e-9)))
            if my == 0.2:
                fig, ax = plt.subplots(2, 2, figsize=(11, 7.5))
                t = R['t']
                ax[0, 0].plot(t, R['qd'][:, 0], 'k--', t, R['q'][:, 0], 'b', t, R['qd'][:, 1], 'k:', t, R['q'][:, 1], 'r')
                ax[0, 0].set_title('Eklem açıları [rad]'); ax[0, 0].legend(['q1 ref', 'q1', 'q2 ref', 'q2']); ax[0, 0].grid()
                ax[0, 1].plot(t, np.degrees(e)); ax[0, 1].set_title('Takip hatası [derece]'); ax[0, 1].legend(['e1', 'e2']); ax[0, 1].grid()
                ax[1, 0].plot(t, R['tau']); ax[1, 0].set_title('Motor torkları [N·m]'); ax[1, 0].legend(['tau1', 'tau2']); ax[1, 0].grid()
                a = ax[1, 1]; a.plot(R['xyd'][:, 0], R['xyd'][:, 1], 'k--', R['xy'][:, 0], R['xy'][:, 1], 'b')
                p = R['p']
                for k in np.linspace(0, len(t) - 1, 8).astype(int):
                    q1, q2 = R['q'][k]
                    xe, ye = p['l1'] * np.cos(q1), p['l1'] * np.sin(q1)
                    a.plot([0, xe, xe + p['l2'] * np.cos(q1 + q2)], [0, ye, ye + p['l2'] * np.sin(q1 + q2)], '-o', color='0.6', ms=3)
                a.set_aspect('equal'); a.grid(); a.set_title('Uç nokta yolu [m]'); a.legend(['referans', 'robot'])
                fig.suptitle(f'{name} (uçta 0.2 kg bilinmeyen yük) - Python kontrol simülasyonu')
                fig.tight_layout(); fig.savefig(f'{outdir}/python_sonuc_mod{mode}.png', dpi=110)
    print(json.dumps(res, indent=1))
    json.dump(res, open(f'{outdir}/python_sonuc.json', 'w'), indent=1)
