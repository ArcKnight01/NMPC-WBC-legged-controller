"""Shared generator: one model -> native .drawio + equivalent .svg.

Responsibilities are kept apart:
  * architecture (nodes, data objects, groups, directed edges) - built by diagrams.py
  * display labels / data types                                  - datatypes.py
  * spatial layout (column / row grid)                           - Diagram.layout
  * connector routing (constrained orthogonal grid A*)           - Diagram.route
  * rendering / export                                           - Diagram.drawio / Diagram.svg
  * validation                                                   - validate.py

Labels use 'primary line(s)||subtitle line(s)'. Data boxes render the primary
part bold and the subtitle (data type) smaller and regular; components render
the primary part regular and the subtitle smaller. All geometry is on the
common grid G and all formatting constants come from style.py.
"""
import heapq, math, os
from xml.sax.saxutils import escape, quoteattr
from PIL import ImageFont
from style import *  # noqa: F401,F403  (shared formatting constants)
import style as S
import mathsvg

_fonts = {}


def font(bold, size=S.FS):
    k = (bold, size)
    if k not in _fonts:
        _fonts[k] = ImageFont.truetype(S.FONT_BOLD if bold else S.FONT_REG, size)
    return _fonts[k]


def tw(s, bold=False, size=S.FS):
    return font(bold, size).getlength(s)


def snap(v):
    return int(round(v / G)) * G


def floor_g(v):
    return int(math.floor(v / G)) * G


def split_label(label):
    if '||' in label:
        p, s = label.split('||', 1)
        return p.split('\n'), [l for l in s.split('\n') if l]
    return label.split('\n'), []


class Box:
    def __init__(s, id, label, x, y, w, h, kind, isgroup=False, members=()):
        s.id, s.label, s.x, s.y, s.w, s.h, s.kind = id, label, x, y, w, h, kind
        s.isgroup, s.members = isgroup, list(members)
        s.meta = {}

    @property
    def plines(s): return split_label(s.label)[0]

    @property
    def slines(s): return split_label(s.label)[1]

    @property
    def x2(s): return s.x + s.w

    @property
    def y2(s): return s.y + s.h

    @property
    def cx(s): return s.x + s.w / 2

    @property
    def cy(s): return s.y + s.h / 2

    @property
    def ext(s): return s.kind.startswith('ext:')

    @property
    def bold(s): return s.kind == 'data' or s.ext

    def text_size(s):
        """(width, height) of the label block."""
        return label_block(s.plines, s.slines, s.bold)

    def title_rect(s):
        return (s.x, s.y, s.x + tw(s.label, True, S.FS_GROUP) + 16, s.y + S.GROUP_TITLE_H)


class Edge:
    def __init__(s, src, dst, exit, entry, label, via):
        s.src, s.dst, s.exit, s.entry, s.label, s.via = src, dst, exit, entry, label, via
        s.pts = None
        s.id = None


DIRS = {'R': (1, 0), 'L': (-1, 0), 'B': (0, 1), 'T': (0, -1)}
STUB = S.TERM // G           # terminal straight segment, in grid cells
RUN = S.BEND_CLR // G        # minimum run between bends, in grid cells
INFL = S.BOX_CLR // G        # obstacle inflation around boxes, in grid cells


class Diagram:
    def __init__(s, did, title, colw=150, rowh=70, x0=60, y0=110, gap=S.COL_GAP):
        s.did, s.title = did, title
        s.colw, s.rowh, s.x0, s.y0, s.gap = colw, rowh, x0, y0, gap
        s.nodes, s.groups, s.edges = {}, {}, []
        s.gspecs = []
        s.colgap = {}
        s.uniform = True          # equal widths per column and category
        s.data = {}               # node id -> DataDef (metadata, not displayed symbols)
        s.bend_w = 14.0           # A* bend penalty (raised during the bend-minimisation pass)

    # ---------------- construction ----------------
    def n(s, id, label, col, row, kind, w=None, h=None):
        assert id not in s.nodes and id not in s.groups, id
        b = Box(id, label, 0, 0, 0, 0, kind)
        t, th = b.text_size()
        b.w = w or max(S.MIN_W, up(t + 2 * S.PAD_X, S.W_STEP))
        pad_y = S.PAD_Y_DATA if kind == 'data' else S.PAD_Y
        b.h = h or max(S.MIN_H, up(th + 2 * pad_y, S.H_STEP))
        b.fixed_w, b.fixed_h = w is not None, h is not None
        b.col, b.row = col, row
        s.nodes[id] = b
        return id

    def d(s, id, dd, col, row, w=None, h=None, extra=None, math=None):
        """Data object from a DataDef: name, type line (+ qualifier), optional notation line."""
        s.data[id] = dd
        lab = dd.label(extra, math)
        s.n(id, lab, col, row, 'data', w, h)
        s.nodes[id].meta = dd.meta()
        return id

    def ext(s, id, label, col, row, owner, w=None, h=None):
        """Collapsed external subsystem (dashed, titled) used as boundary endpoint."""
        return s.n(id, label, col, row, 'ext:' + owner, w, h)

    def g(s, id, title, members, kind, pad=S.GROUP_PAD, top=S.GROUP_TOP, extra=(0, 0, 0, 0)):
        s.gspecs.append((id, title, members, kind, pad, top, extra))
        s.groups[id] = None
        return id

    def e(s, src, dst, exit='R', entry='L', label=None, via=None):
        s.edges.append(Edge(src, dst, exit, entry, label, via))

    def box(s, i):
        return s.nodes.get(i) or s.groups[i]

    # ---------------- layout ----------------
    def _port_counts(s):
        cnt = {}
        for e in s.edges:
            b = s.nodes[e.src]
            if b.kind == 'data':
                cnt.setdefault((e.src, e.exit), set()).add('trunk')
            else:
                cnt.setdefault((e.src, e.exit), set()).add(id(e))
            cnt.setdefault((e.dst, e.entry), set()).add(id(e))
        return {k: len(v) for k, v in cnt.items()}

    def _grow_for_ports(s):
        for (nid, side), k in s._port_counts().items():
            b = s.nodes[nid]
            need = (k + 1) * S.PORT_SEP
            if side in 'LR' and b.h < need and not b.fixed_h:
                b.h = up(need, S.H_STEP)
            if side in 'TB' and b.w < need and not b.fixed_w:
                b.w = up(need, S.W_STEP)

    def _equalize_components(s):
        """Low-priority rule: non-data component boxes share a common size where possible.
        Each grows to the diagram's 75th-percentile natural width / height; boxes with longer
        labels keep their own size, explicit sizes are respected."""
        procs = [b for b in s.nodes.values() if b.kind != 'data' and not b.ext]
        if len(procs) < 2:
            return

        def p75(v):
            v = sorted(v)
            return v[min(len(v) - 1, int(round(0.75 * (len(v) - 1))))]
        tw_ = p75([b.w for b in procs if not b.fixed_w] or [0])
        th_ = p75([b.h for b in procs if not b.fixed_h] or [0])
        for b in procs:
            if not b.fixed_w:
                b.w = max(b.w, tw_)
            if not b.fixed_h:
                b.h = max(b.h, th_)

    def _toward_aspect(s):
        """Low-priority rule: grow component boxes toward a 4:3 width:height ratio, only into
        free vertical space (ASPECT_GAP kept to every box above / below), centre preserved."""
        procs = sorted((b for b in s.nodes.values() if b.kind != 'data' and not b.ext and not b.fixed_h),
                       key=lambda b: b.row)
        for b in procs:
            want = up(b.w / S.ASPECT, S.H_STEP)
            if want <= b.h:
                continue
            cy = b.y + b.h / 2
            half = want / 2
            for o in s.nodes.values():
                if o is b or not (o.x < b.x2 + G and b.x < o.x2 + G):
                    continue
                if o.cy >= cy:
                    half = min(half, o.y - S.ASPECT_GAP - cy)
                else:
                    half = min(half, cy - (o.y2 + S.ASPECT_GAP))
            # never enlarge the enclosing subsystem: stay within the vertical span of the other
            # members of the innermost group (direct node members)
            sib = [s.nodes[m] for (gid, _t, mem, *_r) in s.gspecs if b.id in mem
                   for m in mem if m in s.nodes and m != b.id]
            if not any(b.id in spec[2] for spec in s.gspecs):
                sib = None
            if sib is not None:
                if not sib:
                    continue
                half = min(half, cy - min(o.y for o in sib), max(o.y2 for o in sib) - cy)
            h = int(2 * half) // S.H_STEP * S.H_STEP
            if h > b.h:
                b.y = floor_g(cy - h / 2)
                b.h = h

    def layout(s):
        if getattr(s, 'equalize', True):
            s._equalize_components()
        s._grow_for_ports()
        cols = sorted(set(b.col for b in s.nodes.values()))
        if s.uniform:
            for c in cols:
                for cat in ('data', 'proc', 'ext'):
                    bs = [b for b in s.nodes.values() if b.col == c and not b.fixed_w and
                          (('data' if b.kind == 'data' else 'ext' if b.ext else 'proc') == cat)]
                    if bs:
                        w = max(b.w for b in bs)
                        for b in bs:
                            b.w = w
        hw = {c: max(b.w / 2 for b in s.nodes.values() if b.col == c) for c in cols}
        cx = {}
        for k, c in enumerate(cols):
            if k == 0:
                cx[c] = snap(s.x0 + hw[c])
            else:
                p = cols[k - 1]
                cx[c] = snap(max(cx[p] + (c - p) * s.colw,
                                 cx[p] + hw[p] + hw[c] + s.gap + s.colgap.get(c, 0)))
        for b in s.nodes.values():
            b.x = snap(cx[b.col] - b.w / 2)
            b.y = floor_g(s.y0 + b.row * s.rowh - b.h / 2)
        if getattr(s, 'aspect', True):
            s._toward_aspect()
        for spec in s.gspecs:
            s._g(*spec)
        bx, by, bx2, by2 = s.bounds()
        dx, dy = snap(S.OUTER_MARGIN - bx), snap(90 - by)
        for b in list(s.nodes.values()) + list(s.groups.values()):
            b.x += dx
            b.y += dy

    def _g(s, id, title, members, kind, pad, top, extra):
        rs = [s.box(m) for m in members]
        x = min(r.x for r in rs) - pad - extra[0]
        y = min(r.y for r in rs) - top - extra[1]
        x2 = max(r.x2 for r in rs) + pad + extra[2]
        y2 = max(r.y2 for r in rs) + pad + extra[3]
        w = max(x2 - x, up(tw(title, True, S.FS_GROUP) + 24, G))
        s.groups[id] = Box(id, title, x, y, w, y2 - y, kind, True, members)
        return id

    # ---------------- ports ----------------
    def _side_pos(s, b, side, k, idx):
        if side in 'LR':
            lo, hi = b.y, b.y2
        else:
            lo, hi = b.x, b.x2
        L = hi - lo
        if k == 1:
            return snap(lo + L / 2)
        step = max(S.PORT_SEP, snap(L / (k + 1)))
        span = step * (k - 1)
        start = snap(lo + L / 2 - span / 2)
        p = start + idx * step
        if p <= lo or p >= hi:
            raise ValueError(f'{s.did}: box {b.id} side {side} too small for {k} ports')
        return p

    def _assign_ports(s):
        out, inn = {}, {}
        for e in s.edges:
            if getattr(e, 'p0_fixed', None):
                e.p0 = e.p0_fixed
                e.skey = (e.src, e.exit, 'fixed', e.p0)
            else:
                out.setdefault((e.src, e.exit), []).append(e)
            if getattr(e, 'pe_fixed', None):
                e.pe = e.pe_fixed
            else:
                inn.setdefault((e.dst, e.entry), []).append(e)
        for (nid, side), es in out.items():
            b = s.nodes[nid]
            if b.kind == 'data':  # one output port per side -> shared trunk with junction dots
                for e in es:
                    e.p0 = s._pt(b, side, s._side_pos(b, side, 1, 0))
                    e.skey = (nid, side, 0)
            else:
                tgt = (lambda e: s.nodes[e.dst].cy) if side in 'LR' else (lambda e: s.nodes[e.dst].cx)
                es2 = sorted(es, key=tgt)
                ps = s._aligned(b, side, [tgt(e) for e in es2])
                for i, e in enumerate(es2):
                    e.p0 = s._pt(b, side, ps[i])
                    e.skey = (nid, side, i)
        for (nid, side), es in inn.items():
            b = s.nodes[nid]
            ks = s.entry_key.get((nid, side)) if hasattr(s, 'entry_key') else None

            def want(e):
                sb = s.nodes[e.src]
                if side in 'LR':
                    return e.p0[1] if e.exit in 'LR' else sb.cy
                return e.p0[0] if e.exit in 'TB' else sb.cx
            es2 = sorted(es, key=ks or (lambda e: (want(e), s.nodes[e.src].cx)))
            ps = s._aligned(b, side, [want(e) for e in es2]) if not ks else \
                [s._side_pos(b, side, len(es2), i) for i in range(len(es2))]
            for i, e in enumerate(es2):
                e.pe = s._pt(b, side, ps[i])

    def _aligned(s, b, side, wants):
        """Ports on a side, as close as possible to the desired coordinates (so that
        connectors run straight), in the given order, PORT_SEP apart and clear of corners."""
        lo, hi = (b.y, b.y2) if side in 'LR' else (b.x, b.x2)
        lo_s, hi_s = -(-(lo + G) // G) * G, ((hi - G) // G) * G
        k = len(wants)
        if (k - 1) * S.PORT_SEP > hi_s - lo_s:
            raise ValueError(f'{s.did}: box {b.id} side {side} too small for {k} ports')
        if k == 1 and not getattr(s, 'align_ports', True):
            return [snap((lo + hi) / 2)]
        out = []
        last = None
        for i, w in enumerate(wants):
            mn = lo_s if last is None else last + S.PORT_SEP
            mx = hi_s - (k - 1 - i) * S.PORT_SEP
            p = min(max(snap(w), mn), mx)
            out.append(p)
            last = p
        # an isolated port whose wish lies outside the box goes to the side centre, except on
        # top edges, where it is pushed towards the wish (away from upper-left subsystem titles)
        if k == 1 and side != 'T' and not (lo_s <= snap(wants[0]) <= hi_s):
            out = [snap((lo + hi) / 2)]
        return out

    @staticmethod
    def _pt(b, side, p):
        return {'R': (b.x2, p), 'L': (b.x, p), 'T': (p, b.y), 'B': (p, b.y2)}[side]

    # ---------------- routing ----------------
    def bounds(s):
        bs = list(s.nodes.values()) + list(s.groups.values())
        return (min(b.x for b in bs), min(b.y for b in bs),
                max(b.x2 for b in bs), max(b.y2 for b in bs))

    def route(s):
        if not getattr(s, 'preset_ports', False):
            s._assign_ports()
        bx, by, bx2, by2 = s.bounds()
        s.gx0, s.gy0 = (bx - 100) // G, (by - 100) // G
        s.gx1, s.gy1 = (bx2 + 100) // G, (by2 + 100) // G
        blocked = set()
        for b in s.nodes.values():
            for ix in range(b.x // G - INFL, -(-b.x2 // G) + INFL + 1):
                for iy in range(b.y // G - INFL, -(-b.y2 // G) + INFL + 1):
                    blocked.add((ix, iy))
        for g in s.groups.values():
            x, y, x2, y2 = g.title_rect()
            for ix in range(int(x) // G, int(x2) // G + 2):
                for iy in range(int(y) // G - 1, int(y2) // G + 1):
                    blocked.add((ix, iy))
        s.blocked = blocked
        order = list(range(len(s.edges)))
        prio = getattr(s, 'priority', None)
        if prio:  # important connectors (primary paths, row transitions) route first
            order = sorted(order, key=lambda i: 0 if (s.edges[i].src, s.edges[i].dst) in prio else 1)
        for i, e in enumerate(s.edges):
            e.id = f'e{i}'
        for attempt in range(getattr(s, 'max_attempts', 4)):
            if attempt:
                print(f'  {s.did}: reroute attempt {attempt}, failed={len(s.failed)}', flush=True)
            s.failed = []
            occ = s._base_occ()
            for i in order:
                e = s.edges[i]
                if getattr(e, 'fixed', False):
                    s._register(i, e, occ)
                    continue
                e.pts = None
                pts = s._route_one(e, occ) if e.via is None else s._route_via(e)
                e.pts = simplify(pts)
                s._register(i, e, occ)
            if not s.failed:
                break
            bad = [int(f[1:]) for f in s.failed]
            for e in s.edges:
                if e.id in s.failed and not getattr(e, 'keep_via', False):
                    e.via = None
            order = bad + [i for i in order if i not in bad]
            order = [i for i in order if getattr(s.edges[i], 'fixed', False)] + \
                    [i for i in order if not getattr(s.edges[i], 'fixed', False)]
        if not s.failed and getattr(s, 'straighten', True):
            s._straighten()

    # ---------------- bend minimisation (lowest-priority rule) ----------------
    def _base_occ(s, skip=None):
        """Occupancy of subsystem boundaries and of every terminal segment (except edge `skip`)."""
        occ = {}
        for g in s.groups.values():
            gk = ('grp', g.id)
            for a, b, o in (((g.x, g.y), (g.x2, g.y), 'GH'), ((g.x, g.y2), (g.x2, g.y2), 'GH'),
                            ((g.x, g.y), (g.x, g.y2), 'GV'), ((g.x2, g.y), (g.x2, g.y2), 'GV')):
                for c in cells_on((snap(a[0]), snap(a[1])), (snap(b[0]), snap(b[1]))):
                    occ.setdefault(c, []).append((-1, gk, o, False))
        # reserve every edge's terminal segments: no other edge may cross or run along them
        for i, e in enumerate(s.edges):
            if i == skip:
                continue
            for (a, b) in s._stubs(e):
                o = 'H' if a[1] == b[1] else 'V'
                for c in cells_on(a, b):
                    occ.setdefault(c, []).append((i, e.skey, o, True))
        return occ

    def _crossings(s, i, pts):
        e = s.edges[i]
        n = 0
        for j, f in enumerate(s.edges):
            if j == i or f.skey == e.skey or not f.pts:
                continue
            for s1 in segs(pts):
                for s2 in segs(f.pts):
                    if crossing(s1, s2):
                        n += 1
        return n

    def _contained(s, e, pts):
        for g in s.groups.values():
            mem = s._members(g.id)
            if e.src in mem and e.dst in mem and \
                    any(not (g.x < p[0] < g.x2 and g.y < p[1] < g.y2) for p in pts):
                return False
        return True

    def _members(s, gid):
        if not hasattr(s, '_mem_cache'):
            s._mem_cache = {}
        if gid not in s._mem_cache:
            out = set()
            for m in s.groups[gid].members:
                out |= (s._members(m) | {m}) if m in s.groups else {m}
            s._mem_cache[gid] = out
        return s._mem_cache[gid]

    def _port_free(s, i, node, side, pos, which):
        """Can edge i put its `which` ('p0'/'pe') port at `pos` on node/side?"""
        b = s.nodes[node]
        lo, hi = (b.y, b.y2) if side in 'LR' else (b.x, b.x2)
        if not (lo + G <= pos <= hi - G):
            return False
        k = 1 if side in 'LR' else 0
        for j, f in enumerate(s.edges):
            for (n2, sd2, p, w2) in ((f.src, f.exit, f.p0, 'p0'), (f.dst, f.entry, f.pe, 'pe')):
                if n2 != node or sd2 != side or (j == i and w2 == which):
                    continue
                if j != i and w2 == 'p0' and f.skey == s.edges[i].skey and which == 'p0':
                    continue
                if abs(p[k] - pos) < S.PORT_SEP:
                    return False
        return True

    def _straighten(s, passes=3):
        """Re-route each connector alone (all others fixed), also trying ports aligned with
        the opposite end, and keep the result only if it has fewer bends, no more crossings and
        still satisfies every other rule (the router enforces clearances; containment checked)."""
        bw = s.bend_w
        s.bend_w = 40.0
        try:
            for _ in range(passes):
                improved = False
                for i, e in enumerate(s.edges):
                    if getattr(e, 'fixed', False) or e.via is not None or len(e.pts) <= 2:
                        continue
                    old = (e.pts, e.p0, e.pe)
                    best = (len(e.pts) - 2, s._crossings(i, e.pts), e.pts, e.p0, e.pe)
                    cands = [(e.p0, e.pe)]
                    k = 1 if e.entry in 'LR' else 0
                    if e.entry in 'LR' and s._port_free(i, e.dst, e.entry, e.p0[1], 'pe'):
                        cands.append((e.p0, (e.pe[0], e.p0[1])))
                    sb = s.nodes[e.src]
                    if sb.kind != 'data' and e.entry in 'LR' and s._port_free(i, e.src, e.exit, e.pe[1], 'p0'):
                        cands.append(((e.p0[0], e.pe[1]), e.pe))
                    occ = None
                    for p0, pe in cands:
                        e.p0, e.pe = p0, pe
                        occ = s._base_occ(skip=i)
                        for (a, b) in s._stubs(e):
                            o = 'H' if a[1] == b[1] else 'V'
                            for c in cells_on(a, b):
                                occ.setdefault(c, []).append((i, e.skey, o, True))
                        for j, f in enumerate(s.edges):
                            if j != i:
                                s._register(j, f, occ)
                        fail0 = list(s.failed)
                        pts = simplify(s._route_one(e, occ, quiet=True))
                        failed = len(s.failed) > len(fail0)
                        s.failed = fail0
                        e.via = None
                        if failed or not s._contained(e, pts):
                            continue
                        cand = (len(pts) - 2, s._crossings(i, pts), pts, p0, pe)
                        if cand[1] <= best[1] and cand[0] < best[0]:
                            best = cand
                    e.pts, e.p0, e.pe = best[2], best[3], best[4]
                    if e.pts is not old[0]:
                        improved = True
                if not improved:
                    break
        finally:
            s.bend_w = bw

    def _stubs(s, e):
        dx, dy = DIRS[e.exit]
        ex, ey = DIRS[e.entry]
        p0, pe = e.p0, e.pe
        return [(p0, (p0[0] + dx * S.TERM, p0[1] + dy * S.TERM)),
                ((pe[0] + ex * S.TERM, pe[1] + ey * S.TERM), pe)]

    def _register(s, i, e, occ):
        pts = e.pts
        cells = {}
        for a, b in zip(pts, pts[1:]):
            o = 'H' if a[1] == b[1] else 'V'
            for c in cells_on(a, b):
                cells.setdefault(c, set()).add(o)
        corners = set((p[0] // G, p[1] // G) for p in pts[1:-1])
        for c, os_ in cells.items():
            for o in os_:
                occ.setdefault(c, []).append((i, e.skey, o, c in corners))
            if c in corners:  # cells next to a corner may not be crossed (jump/bend clearance)
                for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                    occ.setdefault((c[0] + dx, c[1] + dy), []).append((i, e.skey, 'N', False))

    def _route_via(s, e):
        """Manual route: via = list of alternating channel coordinates."""
        p0, pe = e.p0, e.pe
        d = DIRS[e.exit]
        pts = [p0]
        cur = p0
        horiz = d[1] == 0
        for c in e.via:
            nxt = (c, cur[1]) if horiz else (cur[0], c)
            pts.append(nxt)
            cur = nxt
            horiz = not horiz
        ed = DIRS[e.entry]
        ehoriz = ed[1] == 0
        if horiz and ehoriz:
            if cur[1] != pe[1]:
                mx = snap((cur[0] + pe[0]) / 2)
                pts += [(mx, cur[1]), (mx, pe[1])]
        elif (not horiz) and (not ehoriz):
            if cur[0] != pe[0]:
                my = snap((cur[1] + pe[1]) / 2)
                pts += [(cur[0], my), (pe[0], my)]
        elif horiz and not ehoriz:
            pts.append((pe[0], cur[1]))
        else:
            pts.append((cur[0], pe[1]))
        pts.append(pe)
        return pts

    def _route_one(s, e, occ, quiet=False):
        dx, dy = DIRS[e.exit]
        p0 = e.p0
        s1 = ((p0[0] // G) + dx * STUB, (p0[1] // G) + dy * STUB)
        ex, ey = DIRS[e.entry]  # entry side: direction *out of* target side
        pe = e.pe
        e1 = ((pe[0] // G) + ex * STUB, (pe[1] // G) + ey * STUB)
        inward = (-ex, -ey)
        BEND, CROSS, BACK, ADJ = s.bend_w, 30.0, 2.0, 1.5
        pen = getattr(s, 'pen', {})
        hint = getattr(e, 'hint', None)   # optional preferred track {'x': [...], 'y': [...]}

        def h(c):
            return (abs(c[0] - e1[0]) + abs(c[1] - e1[1])) * 1.0

        def occ_cost(c, d, turning):
            cost = 0.0
            o = 'H' if d[1] == 0 else 'V'
            for (j, sk, oo, corner) in occ.get(c, ()):
                if sk == e.skey:
                    if oo == o:
                        cost -= 0.6  # prefer sharing the trunk of identical data
                    continue
                if oo in ('GH', 'GV'):     # subsystem boundary: cross perpendicularly only
                    if oo[1] == o or turning:
                        return None
                    cost += 0.5
                    continue
                if oo == 'N':
                    if turning:
                        return None
                    for (j2, sk2, oo2, _) in occ.get(c, ()):
                        if j2 == j and oo2 in 'HV' and oo2 != o:
                            return None
                    continue
                if oo == o or corner or turning:
                    return None
                cost += CROSS
            # parallel-track separation: no independent parallel connector on adjacent cells
            for nb in ((c[0] + d[1], c[1] + d[0]), (c[0] - d[1], c[1] - d[0])):
                for (j, sk, oo, corner) in occ.get(nb, ()):
                    if sk != e.skey and (oo == o or oo == 'G' + o):
                        return None
            if cost == 0:
                for nb in ((c[0] + 2 * d[1], c[1] + 2 * d[0]), (c[0] - 2 * d[1], c[1] - 2 * d[0])):
                    for (j, sk, oo, corner) in occ.get(nb, ()):
                        if sk != e.skey and oo == o:
                            cost += ADJ
            return cost

        def free(c):
            return (c not in s.blocked) and s.gx0 <= c[0] <= s.gx1 and s.gy0 <= c[1] <= s.gy1

        start = (s1, (dx, dy), RUN)
        dist = {start: 0.0}
        prev = {}
        pq = [(h(s1), 0.0, s1, (dx, dy), RUN)]
        goal = None
        while pq:
            f, gcost, c, d, run = heapq.heappop(pq)
            if dist.get((c, d, run), 1e18) < gcost - 1e-9:
                continue
            if c == e1 and (d == inward or run >= RUN):
                goal = (c, d, run)
                break
            for nd in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                if nd == (-d[0], -d[1]):
                    continue
                turning = nd != d
                if turning and run < RUN:
                    continue
                nc = (c[0] + nd[0], c[1] + nd[1])
                if not free(nc) and nc != e1:
                    continue
                if turning:
                    oc = occ_cost(c, nd, True)
                    if oc is None:
                        continue
                oc = occ_cost(nc, nd, False)
                if oc is None:
                    continue
                step = 1.0 + (BACK if nd == (-1, 0) else 0) + oc + (BEND if turning else 0) + pen.get(nc, 0)
                if hint:
                    if nd[1] != 0 and 'x' in hint and nc[0] * G not in hint['x']:
                        step += 3.0
                    if nd[0] != 0 and 'y' in hint and nc[1] * G not in hint['y']:
                        step += 3.0
                nrun = 1 if turning else min(run + 1, RUN)
                ng = gcost + step
                if ng < dist.get((nc, nd, nrun), 1e18):
                    dist[(nc, nd, nrun)] = ng
                    prev[(nc, nd, nrun)] = (c, d, run)
                    heapq.heappush(pq, (ng + h(nc), ng, nc, nd, nrun))
        if goal is None:
            if not quiet:
                print(f'  ROUTE-FAIL {s.did}: {e.src}->{e.dst} (fallback)')
            s.failed.append(e.id)
            e.via = []
            return s._route_via(e)
        cells = []
        st = goal
        while st in prev:
            cells.append(st[0])
            st = prev[st]
        cells.append(s1)
        cells.reverse()
        return [p0] + [(c[0] * G, c[1] * G) for c in cells] + [pe]

    # ---------------- post-routing: z-order, jumps, junctions ----------------
    def _zorder(s):
        """Order edges so that, at independent crossings, the later edge (which carries
        the jump in both draw.io and SVG) is preferably the vertical one."""
        E = s.edges
        n = len(E)
        want = {}   # (a, b): number of crossings preferring a before b
        for i in range(n):
            for j in range(i + 1, n):
                if E[i].skey == E[j].skey:
                    continue
                for s1 in segs(E[i].pts):
                    for s2 in segs(E[j].pts):
                        if crossing(s1, s2):
                            if s1[0][1] == s1[1][1]:   # i horizontal, j vertical -> i before j
                                want[(i, j)] = want.get((i, j), 0) + 1
                            else:
                                want[(j, i)] = want.get((j, i), 0) + 1
        order = list(range(n))
        score = {i: 0 for i in order}
        for (a, b), w in want.items():
            score[a] -= w
            score[b] += w
        order.sort(key=lambda i: (score[i], i))
        pos = {k: p for p, k in enumerate(order)}
        improved = True
        while improved:   # adjacent-swap local search
            improved = False
            for p in range(n - 1):
                a, b = order[p], order[p + 1]
                if want.get((b, a), 0) > want.get((a, b), 0):
                    order[p], order[p + 1] = b, a
                    improved = True
        s.zorder = order
        s.horiz_jumps = sum(w for (a, b), w in want.items() if order.index(a) > order.index(b))

    def _junctions(s):
        """Filled dots where a shared data trunk genuinely branches."""
        by = {}
        for e in s.edges:
            by.setdefault(e.skey, []).append(e)
        dots = []
        for sk, es in by.items():
            if len(es) < 2:
                continue
            deg = {}
            unit = set()
            for e in es:
                for p, q in segs(e.pts):
                    for a, b in unit_steps(p, q):
                        k = (min(a, b), max(a, b))
                        if k not in unit:
                            unit.add(k)
                            deg[a] = deg.get(a, 0) + 1
                            deg[b] = deg.get(b, 0) + 1
            for p, k in deg.items():
                if k >= 3:
                    dots.append(p)
        s.junctions = sorted(set(dots))

    # ---------------- output ----------------
    def finalize(s):
        if not getattr(s, 'prelaid', False):
            s.layout()
        s.route()
        bx, by, bx2, by2 = s.bounds()
        for e in s.edges:
            for p in e.pts:
                bx, by, bx2, by2 = min(bx, p[0]), min(by, p[1]), max(bx2, p[0]), max(by2, p[1])
        dx, dy = max(0, snap(S.OUTER_MARGIN - bx)), max(0, snap(90 - by))
        if dx or dy:  # connectors routed around the outside: shift everything into the page
            for b in list(s.nodes.values()) + list(s.groups.values()):
                b.x += dx
                b.y += dy
            for e in s.edges:
                e.pts = [(p[0] + dx, p[1] + dy) for p in e.pts]
            bx, by, bx2, by2 = bx + dx, by + dy, bx2 + dx, by2 + dy
        s.content = (bx, by, bx2, by2)
        s._zorder()
        s._junctions()
        s._legend(bx, by2 + 50, max(bx2 - bx, 700))
        s.W = up(max(bx2, s.legend_box[2]) + S.OUTER_MARGIN, G)
        s.H = up(s.legend_box[3] + 40, G)

    def _legend(s, x, y, maxw):
        kinds = set(b.kind for b in s.nodes.values()) | set(g.kind for g in s.groups.values())
        items = [(k, t) for k, t in S.LEGEND if k in kinds or k == 'data']
        items.append(('grp', 'Subsystem boundary (dashed)'))
        if any(b.ext for b in s.nodes.values()):
            items.append(('ext', 'Adjacent subsystem interface (dashed, titled)'))
        s.legend_items = []
        x0 = x + 16 + tw('Legend', True) + 20
        cx, cy = x0, y + 12
        rowh = 26
        for k, t in items:
            wi = 30 + 8 + tw(t) + 26
            if cx + wi > x + maxw:
                cx, cy = x0, cy + rowh
            s.legend_items.append((k, t, cx, cy))
            cx += wi
        x2 = max(it[2] + 38 + tw(it[1]) for it in s.legend_items) + 12
        s.legend_box = (x, y, up(x2, G), cy + rowh + 2)

    # ----- drawio -----
    def html_label(s, b):
        p, sl = b.plines, b.slines
        fmt = lambda l: mathsvg.to_mathjax(l) if mathsvg.has_math(l) else escape(l)
        main = '<br>'.join(fmt(l) for l in p)
        if b.bold:
            main = f'<b>{main}</b>'
        if sl:
            sub = '<br>'.join(fmt(l) for l in sl)
            main += f'<br><span style="font-size:{S.FS_SUB}px;font-weight:normal">{sub}</span>'
        return main

    def style_of(s, b):
        if b.isgroup:
            return (f'rounded=0;whiteSpace=wrap;html=1;fillColor=none;strokeColor={S.GSTROKE[b.kind]};'
                    f'strokeWidth={S.GROUP_W};dashed=1;dashPattern={S.GROUP_DASH};fontFamily=Arial;'
                    f'fontSize={S.FS_GROUP};fontStyle=1;verticalAlign=top;align=left;spacingLeft=6;'
                    'spacingTop=0;connectable=0;container=0;')
        if b.ext:
            return (f'rounded=0;whiteSpace=wrap;html=1;fillColor=#ffffff;strokeColor={S.GSTROKE[b.kind[4:]]};'
                    f'strokeWidth={S.GROUP_W};dashed=1;dashPattern={S.EXT_DASH};fontFamily=Arial;'
                    f'fontSize={S.FS};fontColor=#000000;align=center;verticalAlign=middle;')
        f, st, sw, bold = S.KIND[b.kind]
        return (f'rounded=0;whiteSpace=wrap;html=1;fillColor={f};strokeColor={st};strokeWidth={sw};'
                f'fontFamily=Arial;fontSize={S.FS};fontColor=#000000;align=center;verticalAlign=middle;'
                'spacing=2;')

    def drawio(s):
        cells = ['<mxCell id="0" />', '<mxCell id="1" parent="0" />']

        def v(id, val, style, x, y, w, h):
            cells.append(f'<mxCell id={quoteattr(id)} value={quoteattr(val)} style={quoteattr(style)} '
                         f'vertex="1" parent="1"><mxGeometry x="{x}" y="{y}" width="{w}" height="{h}" '
                         'as="geometry" /></mxCell>')
        v('title', escape(s.title), f'text;html=1;fontFamily=Arial;fontSize={S.FS_TITLE};fontStyle=1;align=left;'
          'verticalAlign=middle;strokeColor=none;fillColor=none;', s.content[0], 30, 1400, 30)
        for g in s._groups_sorted():
            v(g.id, escape(g.label), s.style_of(g), g.x, g.y, g.w, g.h)
        for i in s.zorder:
            e = s.edges[i]
            b0, b1 = s.nodes[e.src], s.nodes[e.dst]
            ex, ey = rel(b0, e.pts[0])
            nx, ny = rel(b1, e.pts[-1])
            st = (f'edgeStyle=orthogonalEdgeStyle;rounded=0;html=1;jumpStyle=arc;jumpSize={2 * S.R_JUMP};'
                  f'endArrow=block;endFill=1;endSize={S.ARROW_L - 2};strokeColor={S.EDGE_COLOR};strokeWidth={S.EDGE_W};'
                  f'exitX={ex:.4f};exitY={ey:.4f};exitDx=0;exitDy=0;exitPerimeter=0;'
                  f'entryX={nx:.4f};entryY={ny:.4f};entryDx=0;entryDy=0;entryPerimeter=0;'
                  f'fontFamily=Arial;fontSize={S.FS_SUB};labelBackgroundColor=#ffffff;')
            pts = ''.join(f'<mxPoint x="{p[0]}" y="{p[1]}" />' for p in e.pts[1:-1])
            cells.append(f'<mxCell id="{e.id}" value={quoteattr(e.label or "")} style={quoteattr(st)} edge="1" '
                         f'parent="1" source="{e.src}" target="{e.dst}"><mxGeometry relative="1" as="geometry">'
                         f'<Array as="points">{pts}</Array></mxGeometry></mxCell>')
        for k, (x, y) in enumerate(s.junctions):
            r = S.DOT_R
            v(f'j{k}', '', f'ellipse;html=1;fillColor={S.EDGE_COLOR};strokeColor=none;connectable=0;'
              'resizable=0;', x - r, y - r, 2 * r, 2 * r)
        for b in s.nodes.values():
            v(b.id, s.html_label(b), s.style_of(b), b.x, b.y, b.w, b.h)
        lx, ly, lx2, ly2 = s.legend_box
        v('legend', '<b>Legend</b>', f'rounded=0;whiteSpace=wrap;html=1;fillColor=#ffffff;strokeColor=#808080;'
          f'strokeWidth=1;fontFamily=Arial;fontSize={S.FS};align=left;verticalAlign=middle;'
          'spacingLeft=10;connectable=0;', lx, ly, lx2 - lx, ly2 - ly)
        for i, (k, t, cx, cy) in enumerate(s.legend_items):
            v(f'legend_sw{i}', '', s._swatch_style(k), cx, cy, 30, 16)
            v(f'legend_tx{i}', escape(t), f'text;html=1;fontFamily=Arial;fontSize={S.FS};align=left;'
              'verticalAlign=middle;strokeColor=none;fillColor=none;spacingLeft=0;', cx + 38, cy - 2,
              up(tw(t) + 10, 2), 20)
        body = '\n        '.join(cells)
        return ('<?xml version="1.0" encoding="UTF-8"?>\n'
                f'<mxfile host="app.diagrams.net" type="device">\n'
                f'  <diagram id={quoteattr(s.did)} name={quoteattr(s.title)}>\n'
                f'    <mxGraphModel dx="1400" dy="900" grid="1" gridSize="{G}" guides="1" tooltips="1" connect="1" '
                f'arrows="1" fold="1" page="1" pageScale="1" pageWidth="{s.W}" pageHeight="{s.H}" math="1" shadow="0">\n'
                f'      <root>\n        {body}\n      </root>\n    </mxGraphModel>\n  </diagram>\n</mxfile>\n')

    def _swatch_style(s, k):
        if k == 'grp':
            return f'rounded=0;html=1;fillColor=none;strokeColor=#404040;strokeWidth={S.GROUP_W};dashed=1;dashPattern={S.GROUP_DASH};connectable=0;'
        if k == 'ext':
            return f'rounded=0;html=1;fillColor=#ffffff;strokeColor=#404040;strokeWidth={S.GROUP_W};dashed=1;dashPattern=4 2;connectable=0;'
        f, st, sw, _ = S.KIND[k]
        return f'rounded=0;html=1;fillColor={f};strokeColor={st};strokeWidth={sw};connectable=0;'

    def _groups_sorted(s):
        # outer groups first so nested dashed boxes draw on top; all behind components/connectors
        return sorted(s.groups.values(), key=lambda g: -g.w * g.h)

    # ----- svg -----
    def svg(s):
        o = [f'<svg xmlns="http://www.w3.org/2000/svg" xmlns:xlink="http://www.w3.org/1999/xlink" width="{s.W}" height="{s.H}" '
             f'viewBox="0 0 {s.W} {s.H}" font-family="{S.FONT_FAMILY}">',
             f'<rect x="0" y="0" width="{s.W}" height="{s.H}" fill="#ffffff"/>',
             f'<text data-cell="title" x="{s.content[0]}" y="51" font-size="{S.FS_TITLE}" font-weight="bold" '
             f'fill="#000000">{escape(s.title)}</text>']
        for g in s._groups_sorted():
            o.append(f'<g data-cell="{g.id}"><rect x="{g.x}" y="{g.y}" width="{g.w}" height="{g.h}" fill="none" '
                     f'stroke="{S.GSTROKE[g.kind]}" stroke-width="{S.GROUP_W}" stroke-dasharray="{S.GROUP_DASH}"/>'
                     f'<text x="{g.x + 7}" y="{g.y + 17}" font-size="{S.FS_GROUP}" font-weight="bold" fill="#000000">'
                     f'{escape(g.label)}</text></g>')
        jumps = compute_jumps(s.edges, s.zorder)
        for i in s.zorder:
            o.append(edge_svg(s.edges[i], jumps.get(i, {})))
        for k, (x, y) in enumerate(s.junctions):
            o.append(f'<circle data-cell="j{k}" cx="{x}" cy="{y}" r="{S.DOT_R}" fill="{S.EDGE_COLOR}"/>')
        for b in s.nodes.values():
            o.append(s._node_svg(b))
        lx, ly, lx2, ly2 = s.legend_box
        o.append(f'<g data-cell="legend"><rect x="{lx}" y="{ly}" width="{lx2 - lx}" height="{ly2 - ly}" '
                 f'fill="#ffffff" stroke="#808080" stroke-width="1"/><text x="{lx + 10}" y="{(ly + ly2) / 2 + 4.5}" '
                 f'font-size="{S.FS}" font-weight="bold">Legend</text>')
        for i, (k, t, cx, cy) in enumerate(s.legend_items):
            if k in ('grp', 'ext'):
                da = S.GROUP_DASH if k == 'grp' else '4 2'
                fill = 'none' if k == 'grp' else '#ffffff'
                o.append(f'<rect data-cell="legend_sw{i}" x="{cx}" y="{cy}" width="30" height="16" fill="{fill}" '
                         f'stroke="#404040" stroke-width="{S.GROUP_W}" stroke-dasharray="{da}"/>')
            else:
                f, st, sw, _ = S.KIND[k]
                o.append(f'<rect data-cell="legend_sw{i}" x="{cx}" y="{cy}" width="30" height="16" fill="{f}" '
                         f'stroke="{st}" stroke-width="{sw}"/>')
            o.append(f'<text data-cell="legend_tx{i}" x="{cx + 38}" y="{cy + 12.5}" font-size="{S.FS}">{escape(t)}</text>')
        o.append('</g></svg>')
        return '\n'.join(o)

    def label_lines(s, b):
        """[(text, size, bold, baseline_y)] vertically centred in the box."""
        rows = label_rows(b.plines, b.slines, b.bold)
        tot = sum(r[3] for r in rows)
        y = b.cy - tot / 2
        out = []
        for t, size, bold, lh, base in rows:
            out.append((t, size, bold, y + base))
            y += lh
        return out

    def _node_svg(s, b):
        if b.ext:
            st = S.GSTROKE[b.kind[4:]]
            rect = (f'<rect x="{b.x}" y="{b.y}" width="{b.w}" height="{b.h}" fill="#ffffff" stroke="{st}" '
                    f'stroke-width="{S.GROUP_W}" stroke-dasharray="{S.EXT_DASH}"/>')
        else:
            f, st, sw, bold = S.KIND[b.kind]
            rect = f'<rect x="{b.x}" y="{b.y}" width="{b.w}" height="{b.h}" fill="{f}" stroke="{st}" stroke-width="{sw}"/>'
        ts = []
        for k, (t, size, bold, y) in enumerate(s.label_lines(b)):
            if mathsvg.has_math(t):
                ts.append(mathsvg.svg_fragment(t, size, bold, b.cx, y, f'{s.did}-{b.id}-m{k}'))
                continue
            fw = ' font-weight="bold"' if bold else ''
            ts.append(f'<text x="{b.cx}" y="{y:.1f}" font-size="{size}"{fw} text-anchor="middle" '
                      f'fill="#000000">{escape(t)}</text>')
        return f'<g data-cell="{b.id}">{rect}{"".join(ts)}</g>'

    def write(s, folder, stem):
        os.makedirs(folder, exist_ok=True)
        dp = os.path.join(folder, stem + '.drawio')
        sp = os.path.join(folder, stem + '.svg')
        with open(dp, 'w') as f:
            f.write(s.drawio())
        with open(sp, 'w') as f:
            f.write(s.svg())
        return dp, sp


def label_rows(plines, slines, bold):
    """[(text, size, bold, line_height, baseline_offset)] for a label. Lines with $...$ are
    typeset (MathJax in draw.io, mathtext in SVG) at FS and get the height they need."""
    rows = [(l, S.FS, bold) for l in plines] + [(l, S.FS_SUB, False) for l in slines]
    out = []
    for t, size, b in rows:
        lh = S.LH if size == S.FS else S.LH_SUB
        if mathsvg.has_math(t):
            w, asc, dsc = mathsvg.metrics(t, size, b)
            lh = max(S.LH_SUB, up(asc + dsc + 3, 1))
            out.append((t, size, b, lh, (lh - asc - dsc) / 2 + asc))
        else:
            out.append((t, size, b, lh, lh / 2 + size * 0.36))
    return out


def label_block(plines, slines, bold):
    """(width, height) of a label block."""
    w, h = 0, 0
    for t, size, b, lh, _ in label_rows(plines, slines, bold):
        lw = mathsvg.metrics(t, size, b)[0] if mathsvg.has_math(t) else tw(t, b, size)
        w, h = max(w, lw), h + lh
    return w, h


def rel(b, p):
    return ((p[0] - b.x) / b.w, (p[1] - b.y) / b.h)


def simplify(pts):
    out = []
    for p in pts:
        p = (int(p[0]), int(p[1]))
        if out and out[-1] == p:
            continue
        out.append(p)
    i = 1
    while i < len(out) - 1:
        a, b, c = out[i - 1], out[i], out[i + 1]
        if (a[0] == b[0] == c[0]) or (a[1] == b[1] == c[1]):
            out.pop(i)
        else:
            i += 1
    return out


def cells_on(a, b):
    (x0, y0), (x1, y1) = a, b
    if y0 == y1:
        step = G if x1 >= x0 else -G
        xs = range(snap(x0), snap(x1) + step, step)
        return [(x // G, y0 // G) for x in xs]
    step = G if y1 >= y0 else -G
    ys = range(snap(y0), snap(y1) + step, step)
    return [(x0 // G, y // G) for y in ys]


def unit_steps(p, q):
    out = []
    if p[1] == q[1]:
        st = G if q[0] > p[0] else -G
        for x in range(p[0], q[0], st):
            out.append(((x, p[1]), (x + st, p[1])))
    else:
        st = G if q[1] > p[1] else -G
        for y in range(p[1], q[1], st):
            out.append(((p[0], y), (p[0], y + st)))
    return out


def segs(pts):
    return list(zip(pts, pts[1:]))


def crossing(s1, s2):
    """Proper perpendicular crossing point of two axis-aligned segments, or None."""
    (a, b), (c, d) = s1, s2
    h1, h2 = a[1] == b[1], c[1] == d[1]
    if h1 == h2:
        return None
    if not h1:
        (a, b), (c, d) = (c, d), (a, b)
    y = a[1]
    x = c[0]
    if min(a[0], b[0]) < x < max(a[0], b[0]) and min(c[1], d[1]) < y < max(c[1], d[1]):
        return (x, y)
    return None


def compute_jumps(edges, zorder=None):
    """Jumps are drawn on the later edge in z-order (the draw.io convention), so the
    SVG and the editable file show identical line jumps."""
    order = zorder if zorder is not None else list(range(len(edges)))
    J = {}
    for pi, i in enumerate(order):
        e = edges[i]
        for k, s1 in enumerate(segs(e.pts)):
            for j in order[:pi]:
                f = edges[j]
                if f.skey == e.skey:
                    continue
                for s2 in segs(f.pts):
                    p = crossing(s1, s2)
                    if p:
                        J.setdefault(i, {}).setdefault(k, []).append(p)
    return J


def edge_svg(e, jumps):
    pts = e.pts
    R_J = S.R_JUMP
    (ax, ay), (bx, by) = pts[-2], pts[-1]
    L = S.ARROW_L
    ux, uy = (bx - ax), (by - ay)
    n = math.hypot(ux, uy)
    ux, uy = ux / n, uy / n
    base = (bx - ux * L, by - uy * L)
    d = [f'M{pts[0][0]},{pts[0][1]}']
    for k, (p, q) in enumerate(segs(pts)):
        end = base if k == len(pts) - 2 else q
        js = jumps.get(k, [])
        horiz = p[1] == q[1]
        sgn = 1 if (q[0] - p[0] if horiz else q[1] - p[1]) > 0 else -1
        js = sorted(js, key=lambda c: (c[0] if horiz else c[1]) * sgn)
        for c in js:
            if horiz:
                d.append(f'L{c[0] - sgn * R_J},{c[1]} A{R_J},{R_J} 0 0 {1 if sgn > 0 else 0} {c[0] + sgn * R_J},{c[1]}')
            else:
                d.append(f'L{c[0]},{c[1] - sgn * R_J} A{R_J},{R_J} 0 0 {1 if sgn > 0 else 0} {c[0]},{c[1] + sgn * R_J}')
        d.append(f'L{end[0]:g},{end[1]:g}')
    px, py = -uy, ux
    W = S.ARROW_HW
    head = (f'{bx},{by} {base[0] + px * W:g},{base[1] + py * W:g} {base[0] - px * W:g},{base[1] - py * W:g}')
    out = (f'<g data-cell="{e.id}"><path d="{" ".join(d)}" fill="none" stroke="{S.EDGE_COLOR}" '
           f'stroke-width="{S.EDGE_W}"/><polygon points="{head}" fill="{S.EDGE_COLOR}" stroke="none"/>')
    if e.label:
        mx, my = label_pos(pts)
        w = tw(e.label, False, S.FS_SUB) + 6
        out += (f'<rect x="{mx - w / 2:.1f}" y="{my - 8}" width="{w:.1f}" height="16" fill="#ffffff"/>'
                f'<text x="{mx}" y="{my + 4}" font-size="{S.FS_SUB}" text-anchor="middle">{escape(e.label)}</text>')
    return out + '</g>'


def label_pos(pts):
    tot = sum(abs(q[0] - p[0]) + abs(q[1] - p[1]) for p, q in segs(pts))
    h = tot / 2
    for p, q in segs(pts):
        l = abs(q[0] - p[0]) + abs(q[1] - p[1])
        if h <= l:
            t = h / l
            return (p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t)
        h -= l
    return pts[-1]
