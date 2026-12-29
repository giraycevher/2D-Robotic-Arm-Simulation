import zipfile, re, sys
import xml.etree.ElementTree as ET
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
z = zipfile.ZipFile(sys.argv[1])
for n in z.namelist():
    m = re.match(r'simulink/systems/(system_[^/]+)\.xml$', n)
    if not m: continue
    S = ET.fromstring(z.read(n)); B = {}; CN = {}
    fig, ax = plt.subplots(figsize=(22, 10))
    for e in S.findall('Block'):
        pos = [float(v) for v in e.find("P[@Name='Position']").text.strip('[]').split(',')]
        pc = e.find('PortCounts'); nin = int(pc.get('in', 0)) if pc is not None else (1 if e.get('BlockType') in ('Outport','Goto') else 0)
        nout = int(pc.get('out', 0)) if pc is not None else (1 if e.get('BlockType') in ('Inport','From') else 0)
        B[e.get('SID')] = (pos, nin, nout)
        if pc is not None: CN[e.get('SID')] = (pos, int(pc.get('lconn', 0)), int(pc.get('rconn', 0)), (e.find("P[@Name='BlockMirror']") is not None))
        l, t, r, b = pos
        ax.add_patch(plt.Rectangle((l, t), r - l, b - t, fill=False, lw=1))
        ax.text((l + r) / 2, b + 9, e.get('Name').replace('\n', ' ')[:40], ha='center', va='top', fontsize=6)
    def pin(sid, k, inp):
        (l, t, r, b), ni, no = B[sid]; nn = ni if inp else no
        return (l if inp else r), t + (b - t) * (2 * k - 1) / (2 * nn)
    def walk(el, x, y):
        pts = el.find("P[@Name='Points']")
        xs, ys = [x], [y]
        if pts is not None and pts.text.strip('[]'):
            for pr in pts.text.strip('[]').split(';'):
                dx, dy = [float(v) for v in pr.split(',')]; x += dx; y += dy; xs.append(x); ys.append(y)
        d = el.find("P[@Name='Dst']")
        if d is not None:
            sid, k = d.text.split('#in:'); X, Y = pin(sid, int(k), True); xs.append(X); ys.append(Y)
            if abs(Y - y) > 0.5 and abs(X - x) > 0.5: ax.plot([x], [y], 'rx')
        ax.plot(xs, ys, 'b-', lw=0.7)
        for br in el.findall('Branch'): walk(br, x, y)
    def cpin(tag):
        sid, rest = tag.split('#'); side, k = rest.split(':'); (l, t, r, b), nl, nr, mir = CN[sid]
        nn = nl if side == 'lconn' else nr
        return (l if (side == 'lconn') != mir else r), t + (b - t) * (2 * int(k) - 1) / (2 * nn)
    def rel(x, y, txt):
        xs, ys = [x], [y]
        for pr in txt.strip('[]').split(';'):
            dx, dy = [float(v) for v in pr.split(',')]; x += dx; y += dy; xs.append(x); ys.append(y)
        return xs, ys
    for L in S.findall('Line'):
        if L.get('LineType') == 'Connection':
            src = L.find("P[@Name='Src']"); pts = L.find("P[@Name='Points']"); dst = L.find("P[@Name='Dst']")
            if src is not None:
                x, y = cpin(src.text); xs, ys = rel(x, y, pts.text) if pts is not None else ([x], [y])
            else:
                p = pts.text.strip('[]').split(';'); x, y = [float(v) for v in p[0].split(',')]
                xs, ys = rel(x, y, ';'.join(p[1:])) if len(p) > 1 else ([x], [y]); bx, by = x, y
                for br in L.findall('Branch'):
                    bs = br.find("P[@Name='Src']"); bd = br.find("P[@Name='Dst']"); bp = br.find("P[@Name='Points']")
                    X, Y = cpin((bs if bs is not None else bd).text)
                    qx, qy = rel(bx, by, bp.text) if bp is not None else ([bx], [by])
                    ax.plot(qx + [X], qy + [Y], 'g-', lw=1.0)
            X, Y = cpin(dst.text); ax.plot(xs + [X], ys + [Y], 'g-', lw=1.0)
            continue
        sid, k = L.find("P[@Name='Src']").text.split('#out:'); x, y = pin(sid, int(k), False); walk(L, x, y)
    for a in S.findall('Annotation'):
        p = [float(v) for v in a.find("P[@Name='Position']").text.strip('[]').split(',')]
        ax.text(p[0], p[1], a.find("P[@Name='Name']").text, fontsize=6, va='top', color='g')
    ax.invert_yaxis(); ax.set_aspect('equal'); ax.autoscale()
    fig.savefig(f'out/layout_{m.group(1)}.png', dpi=110, bbox_inches='tight'); plt.close(fig)
    print(m.group(1))
