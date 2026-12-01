"""Vector PDF export of every diagram SVG for LaTeX (exports/<stem>.pdf).

Each PDF page is sized exactly to its diagram (1 CSS px = 0.75 pt), so a 13 px
label prints at 9.75 pt and a 12 px subtitle at 9 pt. Text stays text and all
geometry stays vector (headless Chrome print-to-PDF of the inline SVG).

usage: python3 export_pdf.py [stem ...]
"""
import glob, os, re, subprocess, sys, tempfile

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
OUT = os.path.join(ROOT, 'exports')


def svgs():
    pats = ['high_level/*.svg', 'components/*/*.svg']
    out = []
    for p in pats:
        out += sorted(glob.glob(os.path.join(ROOT, p)))
    return out


def export(svg, out_dir=OUT):
    txt = open(svg, encoding='utf-8').read()
    m = re.search(r'<svg[^>]*\swidth="([\d.]+)"[^>]*\sheight="([\d.]+)"', txt)
    w, h = float(m.group(1)), float(m.group(2))
    stem = os.path.splitext(os.path.basename(svg))[0]
    os.makedirs(out_dir, exist_ok=True)
    pdf = os.path.join(out_dir, stem + '.pdf')
    with tempfile.TemporaryDirectory() as td:
        html = os.path.join(td, 'page.html')
        with open(html, 'w', encoding='utf-8') as f:
            f.write('<!doctype html><html><head><meta charset="utf-8"><style>'
                    f'@page {{ size: {w}px {h}px; margin: 0 }} html, body {{ margin: 0; padding: 0 }}'
                    f'svg {{ display: block; width: {w}px; height: {h}px }}'
                    '</style></head><body>' + txt[txt.index('<svg'):] + '</body></html>')
        subprocess.run(['google-chrome', '--headless=new', '--disable-gpu', '--no-first-run',
                        f'--user-data-dir={td}/prof', '--no-pdf-header-footer',
                        f'--print-to-pdf={pdf}', 'file://' + html],
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=120, check=True)
    return pdf, w, h


if __name__ == '__main__':
    want = set(sys.argv[1:])
    for s in svgs():
        stem = os.path.splitext(os.path.basename(s))[0]
        if want and stem not in want:
            continue
        pdf, w, h = export(s)
        print(f'{stem}: {w * 0.75 / 72:.1f} x {h * 0.75 / 72:.1f} in -> {os.path.relpath(pdf, ROOT)}')
