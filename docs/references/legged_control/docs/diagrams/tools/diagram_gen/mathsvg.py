"""Mathematical typesetting for label lines that contain $...$ segments.

draw.io renders these lines with MathJax (math=1, inline \\( \\) delimiters).
The SVG export renders the same TeX offline with matplotlib mathtext using the
Computer Modern font set (the closest offline match to MathJax's TeX fonts);
text outside $...$ keeps the label font. Glyphs are emitted as vector paths, so
the SVG and the PDF exported from it need no math fonts installed.
"""
import io, re
import matplotlib
matplotlib.use('Agg')
from matplotlib import rcParams
from matplotlib.font_manager import FontProperties
from matplotlib.mathtext import MathTextParser, math_to_image
import style as S

rcParams['mathtext.fontset'] = 'cm'
rcParams['svg.fonttype'] = 'path'
rcParams['svg.hashsalt'] = 'legged_control'

_parser = MathTextParser('path')
_cache = {}


def has_math(line):
    return line.count('$') >= 2


def _prop(size, bold):
    return FontProperties(fname=S.FONT_BOLD if bold else S.FONT_REG, size=size)


def segments(line):
    """[(is_math, text)] for a line with $...$ segments (empty text segments dropped)."""
    out = []
    for k, p in enumerate(line.split('$')):
        if p:
            out.append((k % 2 == 1, p))
    return out


def _mt(tex):
    """MathJax TeX -> matplotlib mathtext dialect (\\boldsymbol is not available there)."""
    return re.sub(r'\\boldsymbol\{', r'\\mathbf{', tex)


def _math_metrics(tex, bold):
    w, h, d, _, _ = _parser.parse('$' + _mt(tex) + '$', dpi=72, prop=_prop(S.FS_MATH, bold))
    return w, h - d, d


def _text_w(t, size, bold):
    from PIL import ImageFont
    f = ImageFont.truetype(S.FONT_BOLD if bold else S.FONT_REG, size)
    return f.getlength(t)


def metrics(line, size, bold=False):
    """(width, ascent, descent) in px. Text segments use the label `size`; math segments are
    typeset at FS_MATH (Computer Modern reads smaller than Arial at the same size)."""
    W, A, Dd = 0.0, 0.0, 0.0
    for is_m, t in segments(line):
        if is_m:
            w, a, d = _math_metrics(t, bold)
        else:
            w, a, d = _text_w(t, size, bold), size * 0.75, size * 0.22
        W, A, Dd = W + w, max(A, a), max(Dd, d)
    return W, A, Dd


def _math_svg(tex, bold, x0, baseline, uid):
    key = (tex, bold)
    if key not in _cache:
        buf = io.StringIO()
        math_to_image('$' + _mt(tex) + '$', buf, prop=_prop(S.FS_MATH, bold), dpi=72, format='svg')
        _cache[key] = buf.getvalue()
    svg = _cache[key]
    w, asc, dsc = _math_metrics(tex, bold)
    body = svg[svg.index('>', svg.index('<svg')) + 1:svg.rindex('</svg>')]
    body = re.sub(r'<metadata>.*?</metadata>', '', body, flags=re.S)
    body = re.sub(r'<g id="patch_1">.*?</g>', '', body, count=1, flags=re.S)
    ids = set(re.findall(r'id="([^"]+)"', body))
    for i in sorted(ids, key=len, reverse=True):
        body = body.replace(f'id="{i}"', f'id="{uid}-{i}"').replace(f'#{i})', f'#{uid}-{i})') \
                   .replace(f'"#{i}"', f'"#{uid}-{i}"')
    H = float(re.search(r'<svg[^>]*\sheight="([\d.]+)pt"', svg).group(1))
    return f'<g transform="translate({x0:.2f},{baseline - (H - dsc):.2f})">{body}</g>'


def svg_fragment(line, size, bold, x_center, baseline, uid):
    """SVG for a mixed text / math line centred at x_center on `baseline`."""
    from xml.sax.saxutils import escape
    W = metrics(line, size, bold)[0]
    x = x_center - W / 2
    out = []
    for k, (is_m, t) in enumerate(segments(line)):
        if is_m:
            out.append(_math_svg(t, bold, x, baseline, f'{uid}-{k}'))
            x += _math_metrics(t, bold)[0]
        else:
            fw = ' font-weight="bold"' if bold else ''
            out.append(f'<text x="{x:.2f}" y="{baseline:.1f}" font-size="{size}"{fw} fill="#000000" '
                       f'xml:space="preserve">{escape(t)}</text>')
            x += _text_w(t, size, bold)
    return ''.join(out)


def to_mathjax(line):
    """draw.io HTML label text: $...$ -> \\( ... \\) at FS_MATH, the rest HTML-escaped."""
    from xml.sax.saxutils import escape
    out = []
    for is_m, t in segments(line):
        out.append(f'<span style="font-size:{S.FS_MATH}px">\\(' + escape(t) + '\\)</span>' if is_m else escape(t))
    return ''.join(out)
