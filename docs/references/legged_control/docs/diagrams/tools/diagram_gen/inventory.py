"""Architecture inventory: components, data objects, directed dependencies,
subsystem memberships and external interfaces of every generated diagram.

The inventory is independent of layout and display labels, so a layout
revision can be checked for silent technical changes.

usage:
    python3 inventory.py dump  <generator_dir> <out.json>   # inventory of a generator tree
    python3 inventory.py diff  <before.json> <after.json>   # compare two inventories
"""
import importlib, json, os, sys


def _kind_class(kind):
    if kind == 'data':
        return 'data'
    if kind.startswith('ext:'):
        return 'interface'
    return 'component'


def inventory_of(D):
    """Layout-free description of one Diagram (call before or after finalize)."""
    nodes = {}
    for b in D.nodes.values():
        nodes[b.id] = dict(kind=b.kind, cls=_kind_class(b.kind))
    groups = {}
    for gid, g in D.groups.items():
        spec = next((s for s in getattr(D, 'gspecs', []) if s[0] == gid), None)
        if g is not None:
            groups[gid] = dict(kind=g.kind, members=sorted(g.members))
        elif spec is not None:
            groups[gid] = dict(kind=spec[3], members=sorted(spec[2]))
    edges = sorted({f'{e.src}->{e.dst}' for e in D.edges})
    ext = sorted(b.id for b in D.nodes.values() if b.kind.startswith('ext:'))
    return dict(nodes=nodes, groups=groups, edges=edges, interfaces=ext)


def dump(gen_dir, out):
    sys.path.insert(0, os.path.abspath(gen_dir))
    for m in ('dgen', 'diagrams', 'combine', 'style', 'datatypes'):
        sys.modules.pop(m, None)
    import diagrams
    inv = {}
    for key, fn in diagrams.ALL:
        D, folder, stem = fn()
        inv[key] = inventory_of(D)
    try:
        import combine
        C, _, _ = combine.combined()
        inv['combined'] = inventory_of(C)
        inv['combined']['unmatched'] = sorted(getattr(C, 'unmatched', []))
    except Exception as ex:  # combined diagram is optional for the inventory
        inv['combined_error'] = repr(ex)
    with open(out, 'w') as f:
        json.dump(inv, f, indent=1, sort_keys=True)
    return inv


def diff(a_path, b_path, quiet=False):
    A = json.load(open(a_path))
    B = json.load(open(b_path))
    problems = []
    for key in sorted(set(A) | set(B)):
        if key.endswith('_error'):
            continue
        if key not in A or key not in B:
            problems.append(f'{key}: diagram present only in {"after" if key in B else "before"}')
            continue
        a, b = A[key], B[key]
        na, nb = set(a['nodes']), set(b['nodes'])
        for n in sorted(na - nb):
            problems.append(f'{key}: component removed: {n}')
        for n in sorted(nb - na):
            problems.append(f'{key}: component added: {n}')
        for n in sorted(na & nb):
            if a['nodes'][n]['kind'] != b['nodes'][n]['kind']:
                problems.append(f'{key}: classification changed: {n} {a["nodes"][n]["kind"]} -> {b["nodes"][n]["kind"]}')
        ea, eb = set(a['edges']), set(b['edges'])
        for e in sorted(ea - eb):
            problems.append(f'{key}: dependency removed: {e}')
        for e in sorted(eb - ea):
            problems.append(f'{key}: dependency added: {e}')
        ga, gb = a['groups'], b['groups']
        for g in sorted(set(ga) | set(gb)):
            if g not in ga or g not in gb:
                problems.append(f'{key}: subsystem {"removed" if g in ga else "added"}: {g}')
                continue
            if ga[g]['members'] != gb[g]['members']:
                problems.append(f'{key}: membership changed: {g} {sorted(set(ga[g]["members"]) ^ set(gb[g]["members"]))}')
            if ga[g]['kind'] != gb[g]['kind']:
                problems.append(f'{key}: subsystem colour changed: {g}')
        if a['interfaces'] != b['interfaces']:
            problems.append(f'{key}: external interfaces changed: {sorted(set(a["interfaces"]) ^ set(b["interfaces"]))}')
        if a.get('unmatched') != b.get('unmatched'):
            problems.append(f'{key}: unmatched inter-group links changed: {a.get("unmatched")} -> {b.get("unmatched")}')
    if not quiet:
        for p in problems:
            print('  DIFF', p)
        tot = {k: (len(v['nodes']), len(v['edges']), len(v['groups'])) for k, v in B.items() if isinstance(v, dict)}
        print(f'compared {len(tot)} diagrams; {len(problems)} differences')
    return problems


if __name__ == '__main__':
    cmd = sys.argv[1]
    if cmd == 'dump':
        inv = dump(sys.argv[2], sys.argv[3])
        print({k: (len(v['nodes']), len(v['edges']), len(v['groups'])) for k, v in inv.items() if isinstance(v, dict)})
    elif cmd == 'diff':
        sys.exit(1 if diff(sys.argv[2], sys.argv[3]) else 0)
