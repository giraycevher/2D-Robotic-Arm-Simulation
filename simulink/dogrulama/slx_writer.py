# Small writer for Simulink R2025a .slx packages (OPC zip of XML parts)
import uuid, zipfile, datetime, re
from xml.sax.saxutils import escape


def esc(s):
    return escape(str(s), {'"': '&quot;', "'": '&apos;'})


class Model:
    def __init__(self):
        self.sid = 0
        self.systems = {}        # name -> System
        self.root = System(self, 'system_root', None)

    def new_sid(self):
        self.sid += 1
        return self.sid


class Block:
    def __init__(self, sys, btype, name, pos, params=None, nin=0, nout=0, extra='', lconn=0, rconn=0):
        self.sys, self.btype, self.name, self.pos = sys, btype, name, pos
        self.params = params or []
        self.nin, self.nout = nin, nout
        self.lconn, self.rconn = lconn, rconn
        self.sid = sys.model.new_sid()
        self.extra = extra
        self.child = None

    def in_xy(self, k):
        l, t, r, b = self.pos
        return l, round(t + (b - t) * (2 * k - 1) / (2 * self.nin))

    def conn_xy(self, side, k):
        l, t, r, b = self.pos
        n = self.lconn if side == 'lconn' else self.rconn
        left = (side == 'lconn') != (dict(self.params).get('BlockMirror') == 'on')
        return (l if left else r), round(t + (b - t) * (2 * k - 1) / (2 * n))

    def out_xy(self, k):
        l, t, r, b = self.pos
        return r, round(t + (b - t) * (2 * k - 1) / (2 * self.nout))

    def xml(self):
        s = f'  <Block BlockType="{self.btype}" Name="{esc(self.name).replace(chr(10), '&#xA;')}" SID="{self.sid}">\n'
        pc = []
        if self.nin: pc.append(f'in="{self.nin}"')
        if self.nout: pc.append(f'out="{self.nout}"')
        if self.lconn: pc.append(f'lconn="{self.lconn}"')
        if self.rconn: pc.append(f'rconn="{self.rconn}"')
        if pc and self.btype not in ('Inport', 'Outport', 'Goto', 'From'):
            s += f'    <PortCounts {" ".join(pc)}/>\n'
        s += f'    <P Name="Position">[{", ".join(str(v) for v in self.pos)}]</P>\n'
        s += f'    <P Name="ZOrder">{self.sid}</P>\n'
        for k, v in self.params:
            s += f'    <P Name="{k}">{esc(v)}</P>\n'
        s += self.extra
        if self.child is not None:
            s += f'    <System Ref="{self.child.ref}"/>\n'
        s += '  </Block>\n'
        return s


class System:
    def __init__(self, model, ref, parent_block):
        self.model, self.ref, self.parent_block = model, ref, parent_block
        self.blocks, self.lines, self.annotations = [], [], []
        self.plines = []
        self.children = []
        self.lane = 0
        model.systems[ref] = self

    def add(self, btype, name, pos, params=None, nin=0, nout=0, extra='', lconn=0, rconn=0):
        b = Block(self, btype, name, pos, params, nin, nout, extra, lconn, rconn)
        self.blocks.append(b)
        return b

    # ---- convenience constructors ----
    def inport(self, name, x, y, port):
        return self.add('Inport', name, [x, y - 7, x + 30, y + 7], [('Port', port)] if port > 1 else [], 0, 1)

    def outport(self, name, x, y, port):
        return self.add('Outport', name, [x, y - 7, x + 30, y + 7], [('Port', port)] if port > 1 else [], 1, 0)

    def fcn(self, name, x, y, expr, w=150, h=30):
        return self.add('Fcn', name, [x, y - h // 2, x + w, y + h // 2], [('Expr', expr)], 1, 1)

    def mux(self, name, x, y, n, h=None, show=False):
        h = h or 20 * n
        return self.add('Mux', name, [x, y - h // 2, x + 5, y + h // 2],
                        [('ShowName', 'on' if show else 'off'), ('Inputs', n), ('DisplayOption', 'bar')], n, 1)

    def demux(self, name, x, y, n, h=None):
        h = h or 20 * n
        return self.add('Demux', name, [x, y - h // 2, x + 5, y + h // 2],
                        [('ShowName', 'off'), ('Outputs', n), ('DisplayOption', 'bar')], 1, n)

    def subsystem(self, name, pos, nin, nout, params=None):
        b = self.add('SubSystem', name, pos, params or [], nin, nout)
        child = System(self.model, f'system_{b.sid}', b)
        b.child = child
        self.children.append(child)
        return child

    def annotate(self, text, x, y, params=None):
        self.annotations.append((self.model.new_sid(), text, x, y, params or []))

    def connect(self, src, sport, dsts, name=None):
        """dsts: list of (block, port)."""
        self.lines.append((src, sport, dsts, name))

    def pconnect(self, ends, bx=None):
        """Physical (Simscape) connection joining all ends = [(block, 'lconn'|'rconn', k), ...] into one node."""
        self.plines.append((ends, bx))

    def plines_xml(self):
        out = ''
        for ends, bx in self.plines:
            tag = lambda e: f'{e[0].sid}#{e[1]}:{e[2]}'
            xy = [e[0].conn_xy(e[1], e[2]) for e in ends]
            s = '  <Line LineType="Connection">\n'
            s += f'    <P Name="ZOrder">{self.model.new_sid()}</P>\n'
            if len(ends) == 2:
                (x0, y0), (x1, y1) = xy
                s += f'    <P Name="Src">{tag(ends[0])}</P>\n'
                if y0 != y1:
                    mx = bx if bx is not None else (x0 + x1) // 2
                    s += f'    <P Name="Points">[{mx - x0}, 0; 0, {y1 - y0}]</P>\n'
                s += f'    <P Name="Dst">{tag(ends[1])}</P>\n'
            else:
                x0, y0 = xy[0]
                b0 = bx if bx is not None else x0 + 20
                x1, y1 = xy[1]
                pts = f'{b0}, {y0}' + (f'; 0, {y1 - y0}' if y1 != y0 else '')
                s += f'    <P Name="Points">[{pts}]</P>\n'
                s += f'    <P Name="Dst">{tag(ends[1])}</P>\n'
                s += '    <Branch ConnectType="SRC_DEST">\n'
                s += f'      <P Name="Src">{tag(ends[0])}</P>\n'
                s += '    </Branch>\n'
                for e, (xe, ye) in zip(ends[2:], xy[2:]):
                    s += '    <Branch ConnectType="SRC_SRC">\n'
                    if ye != y0:
                        s += f'      <P Name="Points">[0, {ye - y0}]</P>\n'
                    s += f'      <P Name="Dst">{tag(e)}</P>\n'
                    s += '    </Branch>\n'
            s += '  </Line>\n'
            out += s
        return out

    # ---- routing ----
    def _route(self, sx, sy, dx, dy, lane_y, xoff=15):
        # points relative, from (sx,sy) to (dx,dy); final segment snaps to dst
        if dx > sx + 10:
            mx = sx + max(10, (dx - sx) // 2) if dy != sy else None
            if dy == sy:
                return []
            return [(mx - sx, 0), (0, dy - sy)]
        # feedback: go right, down/up to lane, left, to dst
        pts = [(10, 0), (0, lane_y - sy), (dx - xoff - (sx + 10), 0), (0, dy - lane_y)]
        return pts

    def lines_xml(self):
        out = ''
        for (src, sport, dsts, name) in self.lines:
            sx, sy = src.out_xy(sport)
            z = self.model.new_sid()
            s = '  <Line>\n'
            if name:
                s += f'    <P Name="Name">{esc(name)}</P>\n'
            s += f'    <P Name="ZOrder">{z}</P>\n'
            s += f'    <P Name="Src">{src.sid}#out:{sport}</P>\n'
            if len(dsts) == 1:
                b, p, *lane = dsts[0]
                dx, dy = b.in_xy(p)
                pts = self._route(sx, sy, dx, dy, lane[0] if lane else sy + 60, lane[1] if len(lane) > 1 else 15)
                if pts:
                    s += f'    <P Name="Points">[{"; ".join(f"{a}, {c}" for a, c in pts)}]</P>\n'
                s += f'    <P Name="Dst">{b.sid}#in:{p}</P>\n'
            else:
                bx = sx + 15
                s += f'    <P Name="Points">[15, 0]</P>\n'
                for b, p, *lane in dsts:
                    dx, dy = b.in_xy(p)
                    s += '    <Branch>\n'
                    s += f'      <P Name="ZOrder">{self.model.new_sid()}</P>\n'
                    if dx > bx + 10:
                        pts = [(0, dy - sy)] if dy != sy else []
                    else:
                        ly = lane[0] if lane else sy + 60
                        xo = lane[1] if len(lane) > 1 else 15
                        pts = [(0, ly - sy), (dx - xo - bx, 0), (0, dy - ly)]
                    if pts:
                        s += f'      <P Name="Points">[{"; ".join(f"{a}, {c}" for a, c in pts)}]</P>\n'
                    s += f'      <P Name="Dst">{b.sid}#in:{p}</P>\n'
                    s += '    </Branch>\n'
            s += '  </Line>\n'
            out += s
        return out

    def xml(self, root=False):
        s = '<?xml version="1.0" encoding="utf-8"?>\n<System>\n'
        s += '  <P Name="Location">[80, 80, 1500, 900]</P>\n'
        if root:
            s += '  <P Name="Open">on</P>\n'
            s += '  <P Name="ReportName">simulink-default.rpt</P>\n'
            s += f'  <P Name="SIDHighWatermark">@@SIDHW@@</P>\n'
        def port(b):
            return int(dict(b.params).get('Port', 1))
        ins = sorted([b for b in self.blocks if b.btype == 'Inport'], key=port)
        outs = sorted([b for b in self.blocks if b.btype == 'Outport'], key=port)
        rest = [b for b in self.blocks if b.btype not in ('Inport', 'Outport')]
        # Simulink stores ports in port order; Port=1 is implicit
        for b in ins + rest + outs:
            s += b.xml()
        s += self.lines_xml()
        s += self.plines_xml()
        for sid, text, x, y, params in self.annotations:
            s += f'  <Annotation SID="{sid}">\n'
            s += f'    <P Name="Name">{esc(text)}</P>\n'
            s += f'    <P Name="Position">[{x}, {y}, {x + 10}, {y + 10}]</P>\n'
            s += f'    <P Name="InternalMargins">[0, 0, 0, 0]</P>\n'
            s += '    <P Name="HorizontalAlignment">left</P>\n'
            s += '    <P Name="VerticalAlignment">top</P>\n'
            for k, v in params:
                s += f'    <P Name="{k}">{esc(v)}</P>\n'
            s += f'    <P Name="ZOrder">{sid}</P>\n'
            s += '  </Annotation>\n'
        s += '</System>\n'
        return s

    def all_systems(self):
        yield self
        for c in self.children:
            yield from c.all_systems()
