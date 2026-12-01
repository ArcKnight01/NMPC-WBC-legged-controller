"""Structural validation of a generated Diagram and of the written files."""
from lxml import etree
from dgen import tw, segs, crossing, compute_jumps, label_pos, G, unit_steps
import style as S


def inter(a, b, m=0):
    return a[0] < b[2] + m and b[0] < a[2] + m and a[1] < b[3] + m and b[1] < a[3] + m


def R(b):
    return (b.x, b.y, b.x2, b.y2)


def seg_hits_rect(p, q, r, shrink=0):
    x0, y0, x1, y1 = r[0] + shrink, r[1] + shrink, r[2] - shrink, r[3] - shrink
    if p[1] == q[1]:
        y = p[1]
        a, b = sorted((p[0], q[0]))
        return y0 < y < y1 and a < x1 and b > x0
    x = p[0]
    a, b = sorted((p[1], q[1]))
    return x0 < x < x1 and a < y1 and b > y0


def members_all(D, gid):
    out = set()
    for m in D.groups[gid].members:
        if m in D.groups:
            out |= members_all(D, m) | {m}
        else:
            out.add(m)
    return out


def validate(D, drawio_path, svg_path):
    errs, warns = [], []
    for f in getattr(D, 'failed', []):
        errs.append(f'route failed: {f}')
    nodes = D.nodes
    # 1. node overlaps / spacing
    ns = list(nodes.values())
    for i in range(len(ns)):
        for j in range(i + 1, len(ns)):
            if inter(R(ns[i]), R(ns[j]), 9):
                errs.append(f'node overlap/too close: {ns[i].id} / {ns[j].id}')
    # 2. labels fit (horizontal padding and vertical room)
    for b in ns:
        w, h = b.text_size()
        if w + 2 * (S.PAD_X - 4) > b.w:
            errs.append(f'label too wide: {b.id} ({w:.0f} > {b.w})')
        if h + 2 * ((S.PAD_Y_DATA if b.kind == 'data' else S.PAD_Y) - 3) > b.h:
            errs.append(f'label too tall: {b.id}')
    for b in ns:
        if b.kind == 'data' and len(b.plines) + len(b.slines) > 3:
            errs.append(f'data box {b.id} has {len(b.plines) + len(b.slines)} lines (max 3: name, type, notation)')
    for g in D.groups.values():
        if tw(g.label, True, S.FS_GROUP) + 16 > g.w:
            errs.append(f'group title too wide: {g.id}')
    # 3. groups: membership consistency, titles clear, no partial overlap
    for g in D.groups.values():
        mem = members_all(D, g.id)
        for b in ns:
            if inter(R(b), R(g)) and b.id not in mem:
                errs.append(f'node {b.id} intrudes group {g.id}')
            if inter(R(b), g.title_rect(), 2):
                errs.append(f'node {b.id} covers title of {g.id}')
        for h in D.groups.values():
            if h is g or not inter(R(g), R(h)):
                continue
            inside = h.x >= g.x and h.y >= g.y and h.x2 <= g.x2 and h.y2 <= g.y2
            outside = g.x >= h.x and g.y >= h.y and g.x2 <= h.x2 and g.y2 <= h.y2
            if not (inside or outside):
                errs.append(f'groups partially overlap: {g.id} / {h.id}')
            if inside and inter(R(h), g.title_rect(), 2):
                errs.append(f'group {h.id} covers title of {g.id}')
    # 4. edges
    lb = D.legend_box
    for e in D.edges:
        pts = e.pts
        for p, q in segs(pts):
            if p[0] != q[0] and p[1] != q[1]:
                errs.append(f'{e.id} diagonal segment {p}->{q}')
            for b in ns:
                own = b.id in (e.src, e.dst)
                if seg_hits_rect(p, q, R(b), 1 if own else -3):
                    errs.append(f'{e.id} ({e.src}->{e.dst}) passes through {b.id}')
            for g in D.groups.values():
                if seg_hits_rect(p, q, g.title_rect(), -1):
                    errs.append(f'{e.id} crosses title of group {g.id}')
            if seg_hits_rect(p, q, lb, -2):
                errs.append(f'{e.id} crosses legend')
        # every output leaves its producer through the right edge (Formatting Requirements 10)
        if e.exit != 'R':
            errs.append(f'{e.id} ({e.src}->{e.dst}) exits {e.exit} side; outputs must exit the right edge')
        # endpoints on boundary of src/dst
        b0, b1 = nodes[e.src], nodes[e.dst]
        if not on_side(b0, pts[0], e.exit):
            errs.append(f'{e.id} start not on {e.exit} side of {e.src}')
        if not on_side(b1, pts[-1], e.entry):
            errs.append(f'{e.id} end not on {e.entry} side of {e.dst}')
        # arrow direction consistency on last segment
        a, z = pts[-2], pts[-1]
        want = {'L': (1, 0), 'R': (-1, 0), 'T': (0, 1), 'B': (0, -1)}[e.entry]
        got = (sign(z[0] - a[0]), sign(z[1] - a[1]))
        if got != want:
            errs.append(f'{e.id} enters {e.dst} from wrong direction')
        if abs(z[0] - a[0]) + abs(z[1] - a[1]) < S.TERM:
            errs.append(f'{e.id} ({e.src}->{e.dst}) terminal segment < {S.TERM}px')
        a0, z0 = pts[0], pts[1]
        if abs(z0[0] - a0[0]) + abs(z0[1] - a0[1]) < S.TERM:
            errs.append(f'{e.id} ({e.src}->{e.dst}) lead-out segment < {S.TERM}px')
        for p, q in segs(pts)[1:-1]:
            if abs(q[0] - p[0]) + abs(q[1] - p[1]) < S.BEND_CLR:
                errs.append(f'{e.id} ({e.src}->{e.dst}) bends closer than {S.BEND_CLR}px at {p}')
        for p, q in segs(pts):
            for b in ns:
                if b.id in (e.src, e.dst):
                    continue
                if seg_hits_rect(p, q, R(b), -(S.BOX_CLR - 1)) and not seg_hits_rect(p, q, R(b), -3):
                    warns.append(f'{e.id} ({e.src}->{e.dst}) within {S.BOX_CLR}px of {b.id}')
        if e.label:
            mx, my = label_pos(pts)
            w = tw(e.label, False, 10) + 6
            lr = (mx - w / 2, my - 7, mx + w / 2, my + 7)
            for b in ns:
                if inter(lr, R(b)):
                    errs.append(f'{e.id} label overlaps {b.id}')
        k0, k1 = nodes[e.src].kind, nodes[e.dst].kind
        if 'data' not in (k0, k1) and not (k0.startswith('ext:') or k1.startswith('ext:')):
            warns.append(f'{e.id} process->process ({e.src}->{e.dst}) without data box')
    # 5. independent connectors: overlap, touching, parallel separation, crossing clearance
    E = D.edges
    corners = {e.id: set(e.pts[1:-1]) for e in E}
    heads = {e.id: e.pts[-1] for e in E}
    junc = set(getattr(D, 'junctions', []))
    for i in range(len(E)):
        for j in range(i + 1, len(E)):
            if E[i].skey == E[j].skey:
                continue
            tag = f'{E[i].id}({E[i].src}->{E[i].dst}) / {E[j].id}({E[j].src}->{E[j].dst})'
            for s1 in segs(E[i].pts):
                for s2 in segs(E[j].pts):
                    if collinear_overlap(s1, s2):
                        errs.append(f'edges overlap: {tag}')
                    d = parallel_gap(s1, s2)
                    if d is not None and 0 < d < S.PAR_SEP:
                        errs.append(f'parallel connectors {d}px apart (< {S.PAR_SEP}): {tag}')
                    c = crossing(s1, s2)
                    if c:
                        near = [p for p in corners[E[i].id] | corners[E[j].id] | junc |
                                {heads[E[i].id], heads[E[j].id], E[i].pts[0], E[j].pts[0]}
                                if abs(p[0] - c[0]) + abs(p[1] - c[1]) < S.JUNC_CLR]
                        if near:
                            errs.append(f'crossing too close to bend/junction/port: {tag} at {c}')
                    else:
                        t = touch(s1, s2)
                        if t:
                            errs.append(f'edges touch (T-junction) {tag} at {t}')
    # internal connectors stay inside the subsystem that contains both endpoints
    mem = {gid: members_all(D, gid) for gid in D.groups}
    for e in E:
        for gid, g in D.groups.items():
            if e.src in mem[gid] and e.dst in mem[gid]:
                if any(not (g.x < p[0] < g.x2 and g.y < p[1] < g.y2) for p in e.pts):
                    errs.append(f'{e.id} ({e.src}->{e.dst}) leaves its subsystem {gid}')
    # junction dots must sit on exactly one shared-data trunk, at a real branch
    for p in junc:
        owners = {e.skey for e in E if any(on_seg(p, s) for s in segs(e.pts))}
        if len(owners) != 1:
            errs.append(f'junction dot at {p} not on a single shared trunk ({len(owners)} owners)')
    for i in range(len(E)):
        for j in range(i + 1, len(E)):
            if E[i].skey != E[j].skey:
                continue
            # branches of identical data must diverge at a dot (not at an unmarked point)
            pi, pj = E[i].pts, E[j].pts
            k = common_prefix_end(pi, pj)
            if k is not None and k not in junc and k != pi[0]:
                errs.append(f'branch {E[i].id}/{E[j].id} diverges at {k} without junction dot')
    # 6. files
    tree = etree.parse(drawio_path)
    cells = tree.findall('.//mxCell')
    ids = [c.get('id') for c in cells]
    if len(ids) != len(set(ids)):
        errs.append('duplicate mxCell ids')
    verts = {c.get('id'): c for c in cells if c.get('vertex') == '1'}
    edges = [c for c in cells if c.get('edge') == '1']
    for c in edges:
        if c.get('source') not in verts or c.get('target') not in verts:
            errs.append(f'drawio edge {c.get("id")} has dangling endpoint')
    for c in cells:
        if c.get('vertex') == '1' and c.find('mxGeometry') is None:
            errs.append(f'vertex {c.get("id")} lacks geometry')
    if any(c.get('style', '').find('image') >= 0 for c in cells):
        errs.append('embedded image found')
    st = etree.parse(svg_path)
    svg_ids = set(el.get('data-cell') for el in st.iter() if el.get('data-cell'))
    dio_ids = set(ids) - {'0', '1'}
    if svg_ids != dio_ids:
        errs.append(f'svg/drawio id mismatch: only svg {sorted(svg_ids - dio_ids)[:5]}, only drawio {sorted(dio_ids - svg_ids)[:5]}')
    # geometry equivalence for boxes
    ns_svg = {'s': 'http://www.w3.org/2000/svg'}
    for g in st.iter('{http://www.w3.org/2000/svg}g'):
        cid = g.get('data-cell')
        if cid in verts:
            r = g.find('s:rect', ns_svg)
            geo = verts[cid].find('mxGeometry')
            if r is not None and cid != 'legend':
                a = [float(r.get(k)) for k in ('x', 'y', 'width', 'height')]
                b = [float(geo.get(k)) for k in ('x', 'y', 'width', 'height')]
                if any(abs(u - v) > 0.01 for u, v in zip(a, b)):
                    errs.append(f'geometry mismatch {cid}')
    for c in edges:
        e = next(x for x in D.edges if x.id == c.get('id'))
        dpts = [(float(p.get('x')), float(p.get('y'))) for p in c.findall('.//mxPoint')]
        if [tuple(map(float, p)) for p in e.pts[1:-1]] != dpts:
            errs.append(f'edge waypoints mismatch {e.id}')
    stats = dict(nodes=len(ns), groups=len(D.groups), edges=len(E), W=D.W, H=D.H,
                 jumps=sum(len(v) for d in compute_jumps(E, D.zorder).values() for v in d.values()),
                 horiz_jumps=getattr(D, 'horiz_jumps', 0), dots=len(junc),
                 bends=sum(len(e.pts) - 2 for e in E), max_bends=max((len(e.pts) - 2 for e in E), default=0))
    return errs, sorted(set(warns)), stats


def sign(v):
    return (v > 0) - (v < 0)


def on_side(b, p, side):
    if side == 'R':
        return p[0] == b.x2 and b.y < p[1] < b.y2
    if side == 'L':
        return p[0] == b.x and b.y < p[1] < b.y2
    if side == 'T':
        return p[1] == b.y and b.x < p[0] < b.x2
    return p[1] == b.y2 and b.x < p[0] < b.x2


def collinear_overlap(s1, s2):
    (a, b), (c, d) = s1, s2
    if a[1] == b[1] == c[1] == d[1]:
        lo1, hi1 = sorted((a[0], b[0]))
        lo2, hi2 = sorted((c[0], d[0]))
        return min(hi1, hi2) - max(lo1, lo2) > 0
    if a[0] == b[0] == c[0] == d[0]:
        lo1, hi1 = sorted((a[1], b[1]))
        lo2, hi2 = sorted((c[1], d[1]))
        return min(hi1, hi2) - max(lo1, lo2) > 0
    return False


def touch(s1, s2):
    """Endpoint of one segment lying on the other (ambiguous junction)."""
    for (a, b), (c, d) in ((s1, s2), (s2, s1)):
        for p in (a, b):
            if c[1] == d[1] == p[1] and min(c[0], d[0]) <= p[0] <= max(c[0], d[0]):
                return p
            if c[0] == d[0] == p[0] and min(c[1], d[1]) <= p[1] <= max(c[1], d[1]):
                return p
    return None


def parallel_gap(s1, s2):
    """Distance between two parallel segments whose extents overlap, else None."""
    (a, b), (c, d) = s1, s2
    if a[1] == b[1] and c[1] == d[1]:
        lo = max(min(a[0], b[0]), min(c[0], d[0]))
        hi = min(max(a[0], b[0]), max(c[0], d[0]))
        return abs(a[1] - c[1]) if hi - lo > 0 else None
    if a[0] == b[0] and c[0] == d[0]:
        lo = max(min(a[1], b[1]), min(c[1], d[1]))
        hi = min(max(a[1], b[1]), max(c[1], d[1]))
        return abs(a[0] - c[0]) if hi - lo > 0 else None
    return None


def on_seg(p, s):
    (a, b) = s
    if a[1] == b[1] == p[1]:
        return min(a[0], b[0]) <= p[0] <= max(a[0], b[0])
    if a[0] == b[0] == p[0]:
        return min(a[1], b[1]) <= p[1] <= max(a[1], b[1])
    return False


def common_prefix_end(p1, p2):
    """Last point shared by two polylines leaving the same port, walking unit steps."""
    def walk(pts):
        out = [pts[0]]
        for p, q in segs(pts):
            for a, b in unit_steps((int(p[0]), int(p[1])), (int(q[0]), int(q[1]))):
                out.append(b)
        return out
    w1, w2 = walk(p1), walk(p2)
    if w1[0] != w2[0]:
        return None
    k = 0
    while k + 1 < min(len(w1), len(w2)) and w1[k + 1] == w2[k + 1]:
        k += 1
    if k + 1 >= min(len(w1), len(w2)):
        return None
    return w1[k]
