import numpy as np, struct, sys, math
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
def read_stl(fn):
    b = open(fn, 'rb').read()
    if b[:5] == b'solid' and b'facet' in b[:300]:
        v = [list(map(float, l.split()[1:4])) for l in b.decode().splitlines() if l.strip().startswith('vertex')]
        return np.array(v).reshape(-1, 3, 3)
    n = struct.unpack('<I', b[80:84])[0]
    a = np.frombuffer(b[84:84 + 50 * n], dtype=np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]))
    return a['v'].reshape(-1, 3, 3).astype(float)
def R(a): c, s = math.cos(a), math.sin(a); return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
L1, L2 = 500, 400
def draw(ax, q1, q2):
    e = np.array([L1 * math.cos(q1), L1 * math.sin(q1), 0])
    t = e + np.array([L2 * math.cos(q1 + q2), L2 * math.sin(q1 + q2), 0])
    parts = [('taban', np.eye(3), 0, (0.55, 0.57, 0.6)), ('motor1', np.eye(3), 0, (0.15, 0.15, 0.17)),
             ('kol1', R(q1), 0, (0.95, 0.55, 0.1)), ('motor2', R(q1), 0, (0.15, 0.15, 0.17)),
             ('kol2', R(q1 + q2), e, (0.15, 0.45, 0.85)), ('yuk', R(q1 + q2), t, (0.85, 0.15, 0.15))]
    for nm, Rm, p, c in parts:
        tri = read_stl(f'cad/{nm}.stl') @ Rm.T + p
        nrm = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]); nrm /= np.linalg.norm(nrm, axis=1, keepdims=True) + 1e-12
        sh = 0.45 + 0.55 * np.clip(nrm @ np.array([0.3, 0.5, 0.8]), 0, 1)
        col = np.clip(np.array(c)[None] * sh[:, None], 0, 1)
        ax.add_collection3d(Poly3DCollection(tri[:, :, [0, 2, 1]], facecolors=col, edgecolor='none'))
    ax.set_xlim(-300, 900); ax.set_ylim(-500, 700); ax.set_zlim(-460, 740)
    ax.set_xlabel('x'); ax.set_ylabel('z'); ax.set_zlabel('y'); ax.set_box_aspect((1, 1, 1))
fig = plt.figure(figsize=(12, 6))
for i, (q1, q2, el, az) in enumerate([(0.8, -1.2, 20, -60), (1.25, -1.9, 5, -88)]):
    ax = fig.add_subplot(1, 2, i + 1, projection='3d'); draw(ax, q1, q2); ax.view_init(el, az)
plt.tight_layout(); plt.savefig(sys.argv[1], dpi=110)
