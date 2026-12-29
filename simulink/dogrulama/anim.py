# GIF animations of the 2 DoF arm from the simulation logs (kayit columns:
# t, q_ref1, q_ref2, q1, q2, tau1, tau2, x_ref, y_ref, x, y)
import numpy as np, math, sys, struct, os
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from PIL import Image
import io
sys.path.insert(0, os.path.dirname(__file__))
B = os.path.dirname(os.path.abspath(__file__))
def read_stl(fn):
    b = open(fn, 'rb').read(); n = struct.unpack('<I', b[80:84])[0]
    a = np.frombuffer(b[84:84 + 50 * n], dtype=np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]))
    return a['v'].reshape(-1, 3, 3).astype(float)
def R(a): c, s = math.cos(a), math.sin(a); return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
L1, L2 = 500, 400
MESH = {k: read_stl(f'{B}/cad/{k}.stl') for k in ['taban', 'motor1', 'kol1', 'motor2', 'kol2', 'yuk']}
LIGHT = np.array([0.3, 0.5, 0.8]); LIGHT /= np.linalg.norm(LIGHT)
def shade(tri, c):
    nrm = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]); nrm /= np.linalg.norm(nrm, axis=1, keepdims=True) + 1e-12
    sh = 0.4 + 0.6 * np.clip(nrm @ LIGHT, 0, 1)
    return np.clip(np.array(c)[None] * sh[:, None], 0, 1)
COL = {'taban': (0.6, 0.62, 0.66), 'motor1': (0.18, 0.18, 0.2), 'kol1': (0.95, 0.55, 0.1),
       'motor2': (0.18, 0.18, 0.2), 'kol2': (0.15, 0.45, 0.85), 'yuk': (0.85, 0.15, 0.15)}
def frames_to_gif(frames, fn, fps):
    ims = [Image.open(io.BytesIO(f)).convert('RGB') for f in frames]
    pal = ims[len(ims) // 2].quantize(colors=128, method=Image.Quantize.MEDIANCUT)
    q = [im.quantize(palette=pal, dither=Image.Dither.NONE) for im in ims]
    q[0].save(fn, save_all=True, append_images=q[1:], duration=int(1000 / fps), loop=0, optimize=True)
def fig_bytes(fig, dpi):
    bio = io.BytesIO(); fig.savefig(bio, format='png', dpi=dpi); return bio.getvalue()

def anim3d(log, fn, t_end=8.0, fps=15):
    t = log[:, 0]; idx = [np.argmin(abs(t - tt)) for tt in np.arange(0, t_end + 1e-9, 1 / fps)]
    xyz_ref = np.c_[log[:, 7] * 1000, np.full(len(t), 60.0), log[:, 8] * 1000]  # plot axes: x, z, y
    fig = plt.figure(figsize=(6.4, 5.2)); frames = []
    for n, i in enumerate(idx):
        fig.clf(); ax = fig.add_axes([0, -0.04, 1, 0.98], projection='3d')
        q1, q2 = log[i, 3], log[i, 4]
        e = np.array([L1 * math.cos(q1), L1 * math.sin(q1), 0]); tip = e + np.array([L2 * math.cos(q1 + q2), L2 * math.sin(q1 + q2), 0])
        for nm, Rm, p in [('taban', np.eye(3), 0), ('motor1', np.eye(3), 0), ('kol1', R(q1), 0),
                          ('motor2', R(q1), 0), ('kol2', R(q1 + q2), e), ('yuk', R(q1 + q2), tip)]:
            tri = MESH[nm] @ Rm.T + p
            ax.add_collection3d(Poly3DCollection(tri[:, :, [0, 2, 1]], facecolors=shade(tri, COL[nm]), edgecolor='none'))
        ax.plot(xyz_ref[:, 0], xyz_ref[:, 1], xyz_ref[:, 2], '--', color='0.55', lw=1)
        ax.plot(log[:i + 1, 9] * 1000, np.full(i + 1, 60.0), log[:i + 1, 10] * 1000, color='crimson', lw=1.8)
        ax.set_xlim(-200, 800); ax.set_ylim(-250, 250); ax.set_zlim(-460, 700); ax.set_box_aspect((1000, 500, 1160), zoom=1.35)
        ax.view_init(18, -62); ax.set_axis_off()
        fig.text(0.03, 0.95, f'2 DoF robot arm, Simscape Multibody + CAD    t = {t[i]:4.1f} s', fontsize=10)
        fig.text(0.03, 0.91, 'computed torque + PID, 0.2 kg payload unknown to the controller', fontsize=8, color='0.35')
        frames.append(fig_bytes(fig, 100))
    frames_to_gif(frames, fn, fps); plt.close(fig)

def anim2d(logs, titles, fn, t_end=8.0, fps=20):
    t = logs[0][:, 0]; idx = [np.argmin(abs(t - tt)) for tt in np.arange(0, t_end + 1e-9, 1 / fps)]
    fig, axs = plt.subplots(1, len(logs), figsize=(4.2 * len(logs), 4.4)); axs = np.atleast_1d(axs); frames = []
    for i in idx:
        for ax, log, ti in zip(axs, logs, titles):
            ax.cla(); q1, q2 = log[i, 3], log[i, 4]
            e = (0.5 * math.cos(q1), 0.5 * math.sin(q1)); p = (e[0] + 0.4 * math.cos(q1 + q2), e[1] + 0.4 * math.sin(q1 + q2))
            ax.plot(log[:, 7], log[:, 8], '--', color='0.6', lw=1, label='reference')
            ax.plot(log[:i + 1, 9], log[:i + 1, 10], color='crimson', lw=1.6, label='tip')
            ax.plot([0, e[0]], [0, e[1]], color=(0.95, 0.55, 0.1), lw=7, solid_capstyle='round')
            ax.plot([e[0], p[0]], [e[1], p[1]], color=(0.15, 0.45, 0.85), lw=5, solid_capstyle='round')
            ax.plot([0, e[0]], [0, e[1]], 'o', color='k', ms=7); ax.plot(*p, 's', color=(0.85, 0.15, 0.15), ms=8)
            ax.fill_between([-0.12, 0.12], -0.06, -0.02, color='0.6')
            err = 1000 * math.hypot(log[i, 9] - log[i, 7], log[i, 10] - log[i, 8])
            ax.set_title(f'{ti}\nt = {t[i]:4.1f} s   tip error {err:5.1f} mm', fontsize=9)
            ax.set_xlim(-0.15, 0.9); ax.set_ylim(-0.25, 0.8); ax.set_aspect('equal'); ax.grid(alpha=0.3)
            ax.set_xlabel('x [m]'); ax.set_ylabel('y [m]'); ax.legend(loc='upper right', fontsize=7)
        fig.tight_layout(); frames.append(fig_bytes(fig, 90))
    frames_to_gif(frames, fn, fps); plt.close(fig)

if __name__ == '__main__':
    out = sys.argv[1]
    m1 = np.load(f'{B}/out/slx_log_mb_mod1_def.npy'); m2 = np.load(f'{B}/out/slx_log_mod2_def.npy')
    if os.environ.get('ONLY3D') != '1': anim2d([m1, m2], ['Mode 1: computed torque + PID', 'Mode 2: PD + gravity compensation'], f'{out}/arm_2d_modes.gif')
    anim3d(m1, f'{out}/arm_cad_3d.gif')
