"""Build, validate and (optionally) rasterise previews.

usage: python3 build.py [name ...] [--png]
"""
import os, sys, subprocess, importlib
sys.path.insert(0, os.path.dirname(__file__))
from validate import validate

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
PNG_DIR = os.environ.get('PNG_DIR', '/tmp')


def main():
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    png = '--png' in sys.argv
    import diagrams
    importlib.reload(diagrams)
    todo = [(k, f) for k, f in diagrams.ALL if not args or k in args]
    ok = True
    for key, fn in todo:
        D, folder, stem = fn()
        D.finalize()
        dp, sp = D.write(os.path.join(ROOT, folder), stem)
        errs, warns, st = validate(D, dp, sp)
        print(f'== {key}: {st}')
        for e in errs:
            print('  ERR ', e)
        for w in warns:
            print('  warn', w)
        ok &= not errs
        if png:
            out = os.path.join(PNG_DIR, stem + '.png')
            subprocess.run(['google-chrome', '--headless=new', '--disable-gpu', '--hide-scrollbars',
                            f'--screenshot={out}', f'--window-size={D.W},{D.H}', 'file://' + sp],
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=60)
    print('ALL OK' if ok else 'ERRORS')


if __name__ == '__main__':
    main()
