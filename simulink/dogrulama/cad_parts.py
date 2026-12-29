# CAD parts of the 2 DoF arm (cadquery). Units: mm. Each part is drawn in its own body frame:
#   joint axis = +Z, link points along +X, arm moves in the XY plane, gravity -Y.
import cadquery as cq, os, sys, json
OUT = sys.argv[1] if len(sys.argv) > 1 else 'cad'
os.makedirs(OUT, exist_ok=True)
L1, L2 = 500.0, 400.0

def link(L, w, t, z0, r_hole, hub_r=None, hub_t=0.0):
    # flat bar with rounded ends, joint holes and three lightening slots
    bar = (cq.Workplane('XY').workplane(offset=z0)
           .center(L / 2, 0).slot2D(L + w, w).extrude(t))
    bar = bar.faces('>Z').workplane().pushPoints([(-L / 2, 0), (L / 2, 0)]).hole(2 * r_hole)
    n = 3; seg = (L - 2.2 * w) / n
    pts = [(-L / 2 + 1.1 * w + seg * (i + 0.5), 0) for i in range(n)]
    bar = bar.faces('>Z').workplane().pushPoints(pts).slot2D(seg * 0.8, w * 0.45).cutThruAll()
    return bar

# ---- base: floor plate, column, motor-1 flange (joint 1 at origin) ----
plate = cq.Workplane('XY').box(320, 20, 260).translate((0, -440, -60))
column = cq.Workplane('XY').box(110, 400, 70).translate((0, -235, -45))
rib1 = cq.Workplane('XY').box(20, 120, 140).translate((0, -370, -60)).edges('|X').fillet(4)
flange = (cq.Workplane('XY').workplane(offset=-80).circle(62).extrude(70)
          .faces('>Z').workplane().circle(18).cutThruAll())
taban = plate.union(column).union(rib1).union(flange)

# ---- motor 1 (fixed to base, in front of the flange) ----
motor1 = (cq.Workplane('XY').workplane(offset=-10).circle(45).extrude(8)
          .faces('>Z').workplane().circle(14).extrude(10))          # output hub up to z = 8
motor1 = motor1.union(cq.Workplane('XY').workplane(offset=-78).circle(40).extrude(68)
                      .faces('<Z').edges().chamfer(4))

# ---- link 1 (z 10..30) with hub at joint 1 ----
kol1 = link(L1, 60, 20, 10, 9)
kol1 = kol1.union(cq.Workplane('XY').workplane(offset=6).circle(30).extrude(4))
kol1 = kol1.union(cq.Workplane('XY').workplane(offset=6).center(L1, 0).circle(30).extrude(4))

# ---- motor 2 (rides on link 1, behind it, at x = L1) ----
motor2 = (cq.Workplane('XY').workplane(offset=-50).center(L1, 0).circle(34).extrude(56)
          .faces('<Z').edges().chamfer(3))
motor2 = motor2.union(cq.Workplane('XY').workplane(offset=30).center(L1, 0).circle(12).extrude(6))  # shaft through link 1

# ---- link 2 (z 36..52) with simple two-finger tool at the tip ----
kol2 = link(L2, 46, 16, 36, 7)
kol2 = kol2.union(cq.Workplane('XY').workplane(offset=36).circle(26).extrude(16))
tool_body = cq.Workplane('XY').box(30, 60, 16).translate((L2 + 20, 0, 44))
finger_a = cq.Workplane('XY').box(45, 8, 16).translate((L2 + 55, 22, 44))
finger_b = cq.Workplane('XY').box(45, 8, 16).translate((L2 + 55, -22, 44))
kol2 = kol2.union(tool_body).union(finger_a).union(finger_b)

# ---- payload: 0.2 kg box held between the fingers (frame at the tip, x = L2) ----
yuk = cq.Workplane('XY').box(36, 36, 36).edges().fillet(3).translate((55, 0, 44))

parts = dict(taban=taban, motor1=motor1, kol1=kol1, motor2=motor2, kol2=kol2, yuk=yuk)
info = {}
for k, p in parts.items():
    cq.exporters.export(p, f'{OUT}/{k}.stl', tolerance=0.05, angularTolerance=0.1)
    cq.exporters.export(p, f'{OUT}/{k}.step')
    bb = p.val().BoundingBox()
    info[k] = dict(volume_mm3=round(p.val().Volume(), 1),
                   bbox=[round(v, 1) for v in (bb.xmin, bb.xmax, bb.ymin, bb.ymax, bb.zmin, bb.zmax)])
# assembly in the start pose (q0) for a quick look in any CAD viewer
import math
q1, q2 = 0.8, -1.2
asm = cq.Assembly(name='robot_kol_2dof')
col = dict(taban=(0.45, 0.47, 0.5), motor1=(0.12, 0.12, 0.14), kol1=(0.95, 0.55, 0.1),
           motor2=(0.12, 0.12, 0.14), kol2=(0.15, 0.45, 0.85), yuk=(0.85, 0.15, 0.15))
def loc(x, y, a): return cq.Location(cq.Vector(x, y, 0), cq.Vector(0, 0, 1), math.degrees(a))
e = (L1 * math.cos(q1), L1 * math.sin(q1))
t = (e[0] + L2 * math.cos(q1 + q2), e[1] + L2 * math.sin(q1 + q2))
asm.add(taban, name='taban', color=cq.Color(*col['taban']))
asm.add(motor1, name='motor1', color=cq.Color(*col['motor1']))
asm.add(kol1, name='kol1', loc=loc(0, 0, q1), color=cq.Color(*col['kol1']))
asm.add(motor2, name='motor2', loc=loc(0, 0, q1), color=cq.Color(*col['motor2']))
asm.add(kol2, name='kol2', loc=loc(e[0], e[1], q1 + q2), color=cq.Color(*col['kol2']))
asm.add(yuk, name='yuk', loc=loc(t[0], t[1], q1 + q2), color=cq.Color(*col['yuk']))
asm.save(f'{OUT}/robot_kol_montaj.step')
json.dump(info, open(f'{OUT}/parca_bilgisi.json', 'w'), indent=1)
print(json.dumps(info, indent=1))
