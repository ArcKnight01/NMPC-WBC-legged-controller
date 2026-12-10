"""Build the expanded MPC child diagrams and the WBC split diagrams with the EECE555x_Project_Diagrams generator.

The generator is imported read-only from the diagrams repository; nothing there is written. The new views
are appended to its diagram tree at run time and built with `build.py --check --output-dir <this folder>`,
so the outputs land here under the same folder layout the repository would use
(high level/components/<Component>/subcomponents/...).

    python3 build_expanded.py                 # every view
    python3 build_expanded.py mpc_sqp_lq      # chosen views
    python3 build_expanded.py --list          # keys, names and parents

The repository path defaults to the sibling checkout; set DIAGRAMS_REPO to override.
To adopt a view in the repository, copy its function into the matching d_*.py and its TREE line into
diagrams.py (see README.md)."""
import os
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
REPO = Path(os.environ.get('DIAGRAMS_REPO', HERE.parents[5] / 'EECE555x_Project_Diagrams'))
sys.path.insert(0, str(REPO / 'tools' / 'diagram_gen'))
sys.path.insert(0, str(HERE))

import diagrams  # noqa: E402
import build  # noqa: E402
import d_mpc_expanded  # noqa: E402
import d_wbc_split  # noqa: E402

NEW = d_mpc_expanded.TREE + d_wbc_split.TREE
diagrams.TREE.extend(NEW)
diagrams._BY.update({t[0]: t for t in NEW})
diagrams.ALL.extend((k, diagrams._wrap(k, f)) for (k, f, *_r) in NEW)


def main(argv):
    if '--list' in argv:
        for key, _fn, parent, name, kind in NEW:
            print(f'{key}: {diagrams.location(key)[0]} | parent={parent} | {kind}')
        return 0
    targets = [a for a in argv if not a.startswith('-')] or [k for k, *_r in NEW]
    reports = HERE / '.reports'
    return build.main(targets + ['--check', '--output-dir', str(HERE), '--report-dir', str(reports), '--quiet'])


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
