"""Bagimliliksiz minimal SVG cizgi grafigi (matplotlib yokken rapor grafikleri icin)."""
import math

PALETTE = ['#595959', '#0072BD', '#D95319', '#77AC30', '#7E2F8E', '#000000']


def _nice_ticks(lo, hi, n=5):
    if hi <= lo:
        hi = lo + 1.0
    raw = (hi - lo) / n
    mag = 10 ** math.floor(math.log10(raw))
    step = min((s * mag for s in (1, 2, 2.5, 5, 10) if s * mag >= raw), default=10 * mag)
    start = math.ceil(lo / step) * step
    ticks = []
    v = start
    while v <= hi + 1e-9 * step:
        ticks.append(round(v, 10))
        v += step
    return ticks


def _fmt(v):
    if abs(v) >= 100 or v == int(v):
        return f'{v:.0f}'
    return f'{v:.3g}'


class Panel:
    def __init__(self, title='', xlabel='', ylabel='', xlim=None, ylim=None, step=False):
        self.title, self.xlabel, self.ylabel = title, xlabel, ylabel
        self.xlim, self.ylim = xlim, ylim
        self.series = []
        self.vlines = []

    def line(self, x, y, label=None, color=None, dash=None, width=1.6, step=False):
        self.series.append(dict(x=list(map(float, x)), y=list(map(float, y)), label=label,
                                color=color, dash=dash, width=width, step=step))

    def vline(self, x, label=''):
        self.vlines.append((x, label))


def render(panels, path, width=900, panel_h=300, cols=1):
    rows = math.ceil(len(panels) / cols)
    pw = width / cols
    H = rows * panel_h
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{H}" '
           f'viewBox="0 0 {width} {H}" font-family="Helvetica,Arial,sans-serif" font-size="12">',
           f'<rect width="{width}" height="{H}" fill="white"/>']
    for i, p in enumerate(panels):
        ox, oy = (i % cols) * pw, (i // cols) * panel_h
        L, R, T, B = 62, 150, 28, 42
        w, h = pw - L - R, panel_h - T - B
        xs = [v for s in p.series for v in s['x']]
        ys = [v for s in p.series for v in s['y'] if math.isfinite(v)]
        x0, x1 = p.xlim if p.xlim else (min(xs), max(xs))
        if p.ylim:
            y0, y1 = p.ylim
        else:
            sel = [v for s in p.series for xv, v in zip(s['x'], s['y'])
                   if x0 <= xv <= x1 and math.isfinite(v)] or ys
            y0, y1 = min(sel), max(sel)
            pad = 0.06 * (y1 - y0 if y1 > y0 else 1)
            y0, y1 = y0 - pad, y1 + pad
        X = lambda v: ox + L + (v - x0) / (x1 - x0) * w  # noqa: E731
        Y = lambda v: oy + T + (1 - (v - y0) / (y1 - y0)) * h  # noqa: E731
        out.append(f'<text x="{ox + L + w / 2}" y="{oy + 18}" text-anchor="middle" '
                   f'font-weight="bold" font-size="13">{p.title}</text>')
        for tv in _nice_ticks(y0, y1):
            out.append(f'<line x1="{ox + L}" x2="{ox + L + w}" y1="{Y(tv):.1f}" y2="{Y(tv):.1f}" '
                       f'stroke="#e5e5e5"/>')
            out.append(f'<text x="{ox + L - 6}" y="{Y(tv) + 4:.1f}" text-anchor="end" '
                       f'fill="#444">{_fmt(tv)}</text>')
        for tv in _nice_ticks(x0, x1, 8):
            out.append(f'<line x1="{X(tv):.1f}" x2="{X(tv):.1f}" y1="{oy + T}" y2="{oy + T + h}" '
                       f'stroke="#f0f0f0"/>')
            out.append(f'<text x="{X(tv):.1f}" y="{oy + T + h + 16}" text-anchor="middle" '
                       f'fill="#444">{_fmt(tv)}</text>')
        out.append(f'<rect x="{ox + L}" y="{oy + T}" width="{w}" height="{h}" fill="none" '
                   f'stroke="#888"/>')
        out.append(f'<text x="{ox + L + w / 2}" y="{oy + panel_h - 8}" text-anchor="middle">'
                   f'{p.xlabel}</text>')
        out.append(f'<text transform="translate({ox + 16},{oy + T + h / 2}) rotate(-90)" '
                   f'text-anchor="middle">{p.ylabel}</text>')
        clip = f'c{i}'
        out.append(f'<clipPath id="{clip}"><rect x="{ox + L}" y="{oy + T}" width="{w}" '
                   f'height="{h}"/></clipPath>')
        for xv, lab in p.vlines:
            out.append(f'<line x1="{X(xv):.1f}" x2="{X(xv):.1f}" y1="{oy + T}" y2="{oy + T + h}" '
                       f'stroke="#999" stroke-dasharray="3,3"/>')
            out.append(f'<text x="{X(xv) + 3:.1f}" y="{oy + T + 12}" fill="#777" '
                       f'font-size="11">{lab}</text>')
        ly = oy + T + 6
        for k, s in enumerate(p.series):
            col = s['color'] or PALETTE[k % len(PALETTE)]
            pts = []
            prev = None
            for xv, yv in zip(s['x'], s['y']):
                if not (x0 - 1e-9 <= xv <= x1 + 1e-9) or not math.isfinite(yv):
                    continue
                if s['step'] and prev is not None:
                    pts.append(f'{X(xv):.1f},{Y(prev):.1f}')
                pts.append(f'{X(xv):.1f},{Y(yv):.1f}')
                prev = yv
            dash = f' stroke-dasharray="{s["dash"]}"' if s['dash'] else ''
            out.append(f'<polyline clip-path="url(#{clip})" fill="none" stroke="{col}" '
                       f'stroke-width="{s["width"]}"{dash} points="{" ".join(pts)}"/>')
            if s['label']:
                out.append(f'<line x1="{ox + L + w + 10}" x2="{ox + L + w + 30}" y1="{ly + 6}" '
                           f'y2="{ly + 6}" stroke="{col}" stroke-width="2.5"{dash}/>')
                out.append(f'<text x="{ox + L + w + 35}" y="{ly + 10}">{s["label"]}</text>')
                ly += 18
    out.append('</svg>')
    with open(path, 'w') as fh:
        fh.write('\n'.join(out))


def _tikz_color(hexcol):
    h = hexcol.lstrip('#')
    if len(h) == 3:
        h = ''.join(ch * 2 for ch in h)
    return '{rgb,255:red,%d;green,%d;blue,%d}' % (int(h[0:2], 16), int(h[2:4], 16), int(h[4:6], 16))


def _tex(s):
    rep = {'_': r'\_', '%': r'\%', '&': r'\&', '#': r'\#', '−': '$-$', '₁': '$_1$', '₂': '$_2$',
           '₃': '$_3$', 'ν': r'$\nu$', 'ẑ': r'$\hat z$', 'f̂': r'$\hat f$', '*': '$^*$'}
    for k, v in rep.items():
        s = s.replace(k, v)
    return s


def render_tikz(panels, path, width_cm=15.0, panel_h_cm=5.0, max_pts=700):
    """Ayni Panel listesini TikZ (.tex) olarak yazar; rapora \\input ile eklenir."""
    W, H = width_cm - 4.2, panel_h_cm - 1.3      # cizim alani (sag tarafta lejant)
    out = [r'\begin{tikzpicture}[font=\scriptsize]']
    for i, p in enumerate(panels):
        oy = -i * panel_h_cm
        xs = [v for s in p.series for v in s['x']]
        x0, x1 = p.xlim if p.xlim else (min(xs), max(xs))
        if p.ylim:
            y0, y1 = p.ylim
        else:
            sel = [v for s in p.series for xv, v in zip(s['x'], s['y'])
                   if x0 <= xv <= x1 and math.isfinite(v)]
            y0, y1 = min(sel), max(sel)
            pad = 0.06 * (y1 - y0 if y1 > y0 else 1)
            y0, y1 = y0 - pad, y1 + pad
        X = lambda v: (v - x0) / (x1 - x0) * W  # noqa: E731
        Y = lambda v: oy + (v - y0) / (y1 - y0) * H  # noqa: E731
        out.append(r'\node[font=\small\bfseries] at (%.3f,%.3f) {%s};' % (W / 2, oy + H + 0.35, _tex(p.title)))
        for tv in _nice_ticks(y0, y1):
            out.append(r'\draw[black!12] (0,%.3f) -- (%.3f,%.3f); \node[left] at (0,%.3f) {%s};'
                       % (Y(tv), W, Y(tv), Y(tv), _fmt(tv)))
        for tv in _nice_ticks(x0, x1, 8):
            out.append(r'\draw[black!7] (%.3f,%.3f) -- (%.3f,%.3f); \node[below] at (%.3f,%.3f) {%s};'
                       % (X(tv), oy, X(tv), oy + H, X(tv), oy, _fmt(tv)))
        out.append(r'\draw[black!60] (0,%.3f) rectangle (%.3f,%.3f);' % (oy, W, oy + H))
        if p.xlabel:
            out.append(r'\node at (%.3f,%.3f) {%s};' % (W / 2, oy - 0.65, _tex(p.xlabel)))
        if p.ylabel:
            out.append(r'\node[rotate=90] at (-1.05,%.3f) {%s};' % (oy + H / 2, _tex(p.ylabel)))
        out.append(r'\begin{scope} \clip (0,%.3f) rectangle (%.3f,%.3f);' % (oy, W, oy + H))
        for xv, lab in p.vlines:
            out.append(r'\draw[black!45,dashed] (%.3f,%.3f) -- (%.3f,%.3f);' % (X(xv), oy, X(xv), oy + H))
        for k, s in enumerate(p.series):
            col = _tikz_color(s['color'] or PALETTE[k % len(PALETTE)])
            pts = [(xv, yv) for xv, yv in zip(s['x'], s['y'])
                   if x0 - 1e-9 <= xv <= x1 + 1e-9 and math.isfinite(yv)]
            if len(pts) > max_pts:
                stp = math.ceil(len(pts) / max_pts)
                pts = pts[::stp]
            if not pts:
                continue
            coords = []
            prev = None
            for xv, yv in pts:
                yc = min(max(yv, y0 - (y1 - y0)), y1 + (y1 - y0))
                if s['step'] and prev is not None:
                    coords.append('(%.3f,%.3f)' % (X(xv), Y(prev)))
                coords.append('(%.3f,%.3f)' % (X(xv), Y(yc)))
                prev = yc
            dash = ',dashed' if s['dash'] else ''
            out.append(r'\draw[color=%s,line width=%.2fpt%s] %s;' % (col, 0.55 * s['width'], dash,
                                                                     ' -- '.join(coords)))
        out.append(r'\end{scope}')
        ly = oy + H - 0.2
        for k, s in enumerate(p.series):
            if not s['label']:
                continue
            col = _tikz_color(s['color'] or PALETTE[k % len(PALETTE)])
            dash = ',dashed' if s['dash'] else ''
            out.append(r'\draw[color=%s,line width=1.2pt%s] (%.3f,%.3f) -- (%.3f,%.3f); '
                       r'\node[right] at (%.3f,%.3f) {%s};'
                       % (col, dash, W + 0.25, ly, W + 0.75, ly, W + 0.75, ly, _tex(s['label'])))
            ly -= 0.42
    out.append(r'\end{tikzpicture}')
    with open(path, 'w') as fh:
        fh.write('\n'.join(out) + '\n')
