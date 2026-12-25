"""results/traces_py/*.csv -> results/figures/*.svg (plot_results.m'nin Python yedegi)."""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import numpy as np  # noqa: E402
from svgplot import Panel, render as _render_svg, render_tikz, PALETTE  # noqa: E402

RES = os.path.join(HERE, '..', '..', 'results')
TR = os.path.join(RES, 'traces_py')
FIG = os.path.join(RES, 'figures')
TIKZ = os.path.join(HERE, '..', '..', 'report', 'fig')


def render(panels, path, **kw):
    _render_svg(panels, path, **kw)
    base = os.path.splitext(os.path.basename(path))[0]
    render_tikz(panels, os.path.join(TIKZ, base + '.tex'))
FTC = ['FTC yok', 'Parite+RLS', 'Çoklu EKF', 'SMO']
CTRL = {1: 'LQR', 2: 'PID'}


def load(name, c, f):
    fn = os.path.join(TR, f'{name}_c{c}_f{f}.csv')
    if not os.path.exists(fn):
        return None
    d = np.genfromtxt(fn, delimiter=',', names=True)
    return d


def main():
    os.makedirs(FIG, exist_ok=True)
    os.makedirs(TIKZ, exist_ok=True)
    for c in (1, 2):
        # 1) gercek irtifa
        pa = Panel(f'{CTRL[c]}: barometrede −1 m bias (t = 15 s), gerçek irtifa', '', 'z [m]',
                   xlim=(0, 30), ylim=(4.8, 6.15))
        pb = Panel('Yakınlaştırma', 't [s]', 'z [m]', xlim=(14.5, 18), ylim=(4.9, 5.2))
        dl = None
        for f in range(4):
            d = load('S1' if f == 0 else 'S2', c, f)
            if d is None:
                continue
            dl = d
            for p in (pa, pb):
                p.line(d['t'], d['z'], FTC[f], PALETTE[f])
        d = dl
        if d is not None:
            for p in (pa, pb):
                p.line(d['t'], d['zref'], 'z_ref', '#000', dash='5,4', width=1)
                p.vline(15, 'arıza')
        render([pa, pb], os.path.join(FIG, f'z_step_{CTRL[c]}.svg'))

        # 2) ariza kestirimi
        panels = []
        for sc, tt in (('S2', 'basamak bias −1 m'), ('S3b_ramp', 'rampa (drift) −0.1 m/s')):
            p = Panel(f'{CTRL[c]}: arıza kestirimi, {tt}', 't [s]', 'f, f̂ [m]', xlim=(13, 30))
            d0 = None
            for f in (1, 2, 3):
                d = load(sc, c, f)
                if d is None:
                    continue
                p.line(d['t'], d['fhat'], FTC[f], PALETTE[f])
                d0 = d
            if d0 is not None:
                p.line(d0['t'], d0['ftrue'], 'gerçek f', '#000', dash='5,4', width=1.2)
            panels.append(p)
        render(panels, os.path.join(FIG, f'fhat_{CTRL[c]}.svg'))

        # 3) itki ve alarm
        pu = Panel(f'{CTRL[c]}: uygulanan itki U₁', '', 'U₁ [N]', xlim=(14.5, 17.5))
        pal = Panel('Alarm (ofsetli)', 't [s]', 'alarm', xlim=(14.5, 17.5), ylim=(-0.1, 1.35))
        for f in range(4):
            d = load('S1' if f == 0 else 'S2', c, f)
            if d is None:
                continue
            pu.line(d['t'], d['U1'], FTC[f], PALETTE[f], width=1.2)
            if f:
                pal.line(d['t'], d['alarm'] + 0.06 * f, FTC[f], PALETTE[f], step=True)
        render([pu, pal], os.path.join(FIG, f'thrust_alarm_{CTRL[c]}.svg'))

        # 4) rampa: gercek irtifa
        p = Panel(f'{CTRL[c]}: rampa (drift) arızası, gerçek irtifa', 't [s]', 'z [m]',
                  xlim=(10, 30))
        for f in range(4):
            d = load('S1_ramp' if f == 0 else 'S3b_ramp', c, f)
            if d is not None:
                p.line(d['t'], d['z'], FTC[f], PALETTE[f])
        render([p], os.path.join(FIG, f'z_ramp_{CTRL[c]}.svg'), panel_h=320)

    # 5) yontem tani sinyalleri (LQR, S2)
    panels = []
    names = {1: ['r_br', 'r_bg', 'r_rg', 'RLS'], 2: ['J₁', 'J₂', 'J₃', 'j*'], 3: ['ν', 'e_f', 'ẑ', 'f̂ ham']}
    for f in (1, 2, 3):
        d = load('S2', 1, f)
        if d is None:
            continue
        p = Panel(f'Tanı sinyalleri: {FTC[f]} (LQR, S2)', 't [s]', '', xlim=(14, 18))
        idx = (1, 2, 3) if f != 3 else (1, 2, 4)
        for k in idx:
            y = d[f'info{k}']
            if f == 2:
                y = np.log10(np.maximum(y, 1e-3))
            p.line(d['t'], y, names[f][k - 1] + (' (log10)' if f == 2 else ''), PALETTE[k])
        panels.append(p)
    if panels:
        render(panels, os.path.join(FIG, 'diagnostics_LQR.svg'), panel_h=260)
    print('Grafikler:', FIG)


if __name__ == '__main__':
    main()
