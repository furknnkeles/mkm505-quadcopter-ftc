"""results/metrics_<engine>.csv -> report/tab/*.tex (rapor ve sunum tablolari).

Kullanim: python3 -I sim/py/make_tables.py [py|simulink|loop]
"""
import csv
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, '..', '..')
FTC = {0: 'FTC yok', 1: 'Parite+RLS', 2: 'Çoklu EKF', 3: 'SMO'}
CTRL = {1: 'LQR', 2: 'PID'}


def load(engine):
    with open(os.path.join(ROOT, 'results', f'metrics_{engine}.csv')) as fh:
        rows = list(csv.DictReader(fh))
    for r in rows:
        for k, v in r.items():
            if k != 'scenario':
                try:
                    r[k] = float(v)
                except ValueError:
                    r[k] = float('nan')
    return rows


def sel(rows, **kw):
    out = []
    for r in rows:
        ok = True
        for k, v in kw.items():
            rv = r[k]
            if isinstance(v, str):
                ok &= rv == v
            else:
                ok &= abs(rv - v) < 1e-9
        if ok:
            out.append(r)
    return out


def f(v, d=3, unit=''):
    if v is None or (isinstance(v, float) and math.isnan(v)):
        return '--'
    if isinstance(v, float) and math.isinf(v):
        return r'$\infty$'
    return f'{v:.{d}f}{unit}'


def mean_std(vals):
    vals = [v for v in vals if not math.isnan(v)]
    if not vals:
        return float('nan'), float('nan')
    m = sum(vals) / len(vals)
    s = math.sqrt(sum((v - m) ** 2 for v in vals) / max(1, len(vals) - 1))
    return m, s


def write(name, lines):
    d = os.path.join(ROOT, 'report', 'tab')
    os.makedirs(d, exist_ok=True)
    with open(os.path.join(d, name + '.tex'), 'w') as fh:
        fh.write('\n'.join(lines) + '\n')


def main():
    engine = sys.argv[1] if len(sys.argv) > 1 else 'py'
    R = load(engine)

    # --- Tablo 1: S2 ana karsilastirma (S1 referansli)
    L = [r'\begin{tabular}{llrrrrrr}', r'\toprule',
         r'Kontrolcü & Yöntem & RMSE$_z$ [m] & $e_{\max}$ [m] & $t_d$ [s] & $t_{rec}$ [s] & '
         r'$|f-\hat f|$ [cm] & $J_u$ \\', r'\midrule']
    for c in (1, 2):
        for ftc in (0, 1, 2, 3):
            r = sel(R, scenario='S1' if ftc == 0 else 'S2', ctrl=c, ftc=ftc)
            if not r:
                continue
            r = r[0]
            L.append(f"{CTRL[c] if ftc == 0 else ''} & {FTC[ftc]} & {f(r['rmse_post'], 4)} & "
                     f"{f(r['emax_post'])} & {f(r['t_detect'], 2)} & {f(r['t_recover'], 2)} & "
                     f"{f(100 * r['fhat_err'], 1)} & {f(r['J_u'], 4)} \\\\")
        L.append(r'\midrule' if c == 1 else r'\bottomrule')
    L.append(r'\end{tabular}')
    write('tab_S2', L)

    # --- Tablo 2: yanlis alarm (S0 + S0_man + S3d_mass0 arizasiz)
    L = [r'\begin{tabular}{llrrrr}', r'\toprule',
         r'Kontrolcü & Yöntem & S0 & S0 manevra & kütle +\%10 & RMSE$_z$ S0 [m] \\', r'\midrule']
    for c in (1, 2):
        for ftc in (0, 1, 2, 3):
            a = sel(R, scenario='S0', ctrl=c, ftc=ftc)
            b = sel(R, scenario='S0_man', ctrl=c, ftc=ftc)
            m = sel(R, scenario='S3d_mass0', ctrl=c, ftc=ftc)
            if not a:
                continue
            fa = lambda x: f(x[0]['false_alarms'], 0) if x else '--'  # noqa: E731
            L.append(f"{CTRL[c] if ftc == 0 else ''} & {FTC[ftc]} & {fa(a)} & {fa(b)} & {fa(m)} & "
                     f"{f(a[0]['rmse_all'], 4)} \\\\")
        L.append(r'\midrule' if c == 1 else r'\bottomrule')
    L.append(r'\end{tabular}')
    write('tab_S0', L)

    # --- Tablo 3: duyarlilik (RMSE_post ve f-hat hatasi), her senaryo bir sutun
    cols = [('S3a_mag', dict(fault_mag=-0.3), r'$-0.3$ m'), ('S3a_mag', dict(fault_mag=-0.5), r'$-0.5$ m'),
            ('S2', {}, r'$-1$ m'), ('S3a_mag', dict(fault_mag=-2.0), r'$-2$ m'),
            ('S3b_ramp', {}, 'rampa'), ('S3c_noise2', {}, r'gürültü$\times 2$'),
            ('S3d_mass', {}, r'kütle$+$\%10'), ('S4_man', {}, 'manevra')]
    for metric, nm, scale, d in (('rmse_post', 'tab_S3_rmse', 1.0, 4), ('t_detect', 'tab_S3_td', 1.0, 2),
                                 ('fhat_err', 'tab_S3_fhat', 100.0, 1)):
        L = [r'\begin{tabular}{ll' + 'r' * len(cols) + '}', r'\toprule',
             'Kontrolcü & Yöntem & ' + ' & '.join(c[2] for c in cols) + r' \\', r'\midrule']
        for c in (1, 2):
            for ftc in ((0, 1, 2, 3) if metric == 'rmse_post' else (1, 2, 3)):
                cells = []
                for sc, extra, _ in cols:
                    s = sc
                    if ftc == 0:
                        s = {'S2': 'S1', 'S3b_ramp': 'S1_ramp', 'S3d_mass': 'S3d_mass'}.get(sc)
                    r = sel(R, scenario=s, ctrl=c, ftc=ftc, **extra) if s else []
                    cells.append(f(scale * r[0][metric], d) if r else '--')
                first = (ftc == 0) or (metric != 'rmse_post' and ftc == 1)
                L.append(f"{CTRL[c] if first else ''} & {FTC[ftc]} & " + ' & '.join(cells) + r' \\')
            L.append(r'\midrule' if c == 1 else r'\bottomrule')
        L.append(r'\end{tabular}')
        write(nm, L)

    # --- Tablo 4: tohum tekrari (S2 + S3e_seed: 5 tohum) ortalama +- std
    L = [r'\begin{tabular}{llrrr}', r'\toprule',
         r'Kontrolcü & Yöntem & RMSE$_z$ [m] & $t_d$ [s] & $|f-\hat f|$ [cm] \\', r'\midrule']
    for c in (1, 2):
        for ftc in (1, 2, 3):
            rr = sel(R, scenario='S2', ctrl=c, ftc=ftc) + sel(R, scenario='S3e_seed', ctrl=c, ftc=ftc)
            if not rr:
                continue
            ms = [mean_std([r[k] * s for r in rr]) for k, s in
                  (('rmse_post', 1), ('t_detect', 1), ('fhat_err', 100))]
            L.append(f"{CTRL[c] if ftc == 1 else ''} & {FTC[ftc]} & "
                     f"{f(ms[0][0], 4)} $\\pm$ {f(ms[0][1], 4)} & {f(ms[1][0], 2)} $\\pm$ {f(ms[1][1], 2)} & "
                     f"{f(ms[2][0], 2)} $\\pm$ {f(ms[2][1], 2)} \\\\")
        L.append(r'\midrule' if c == 1 else r'\bottomrule')
    L.append(r'\end{tabular}')
    write('tab_seeds', L)

    # --- Tablo 5: hesaplama yuku (Simulink + saf MATLAB dongu; FTC yok'a gore)
    loop_path = os.path.join(ROOT, 'results', 'metrics_loop.csv')
    R_loop = load('loop') if os.path.exists(loop_path) else []
    L = [r'\begin{tabular}{lrrrr}', r'\toprule',
         r'Yöntem & Simulink [s] & oran & Saf MATLAB [s] & oran \\', r'\midrule']
    base = sel(R, scenario='S1', ctrl=1, ftc=0)
    base_l = sel(R_loop, scenario='S1', ctrl=1, ftc=0) if R_loop else []
    for ftc in (0, 1, 2, 3):
        r = sel(R, scenario='S1' if ftc == 0 else 'S2', ctrl=1, ftc=ftc)
        rl = sel(R_loop, scenario='S1' if ftc == 0 else 'S2', ctrl=1, ftc=ftc) if R_loop else []
        if r and base:
            ls = f(rl[0]['wall_time'], 3) if rl else '--'
            lr = f(rl[0]['wall_time'] / base_l[0]['wall_time'], 2) if (rl and base_l) else '--'
            L.append(f"{FTC[ftc]} & {f(r[0]['wall_time'], 3)} & "
                     f"{f(r[0]['wall_time'] / base[0]['wall_time'], 2)} & {ls} & {lr} \\\\")
    L += [r'\bottomrule', r'\end{tabular}']
    write('tab_cost', L)
    print('Tablolar: report/tab/')


if __name__ == '__main__':
    main()


# ============================================================ 6 konfigurasyon siralamasi
RANK_METRICS = [('rmse_post', 'RMSE$_z$'), ('emax_post', '$e_{\\max}$'), ('t_detect', '$t_d$'),
                ('fhat_err', '$|f-\\hat f|$'), ('t_recover', '$t_{rec}$'), ('J_u', '$J_u$')]


def _avg_ranks(vals):
    """Kucukten buyuge siralama; esit degerlerde ortalama (kesirli) sira."""
    order = sorted(vals.items(), key=lambda kv: kv[1])
    ranks = {}
    i = 0
    while i < len(order):
        j = i
        tol = 1e-6 * max(1.0, abs(order[i][1]))
        while j + 1 < len(order) and abs(order[j + 1][1] - order[i][1]) <= tol:
            j += 1
        avg_r = (i + j + 2) / 2.0
        for p in range(i, j + 1):
            ranks[order[p][0]] = avg_r
        i = j + 1
    return ranks


def ranking(R):
    """8 farkli ariza senaryosunda esit agirlikli ortalama ve kesirli sira (plot_configs.m ile ayni)."""
    cfgs = [(c, ft) for c in (1, 2) for ft in (1, 2, 3)]
    agg = {}
    for c, ft in cfgs:
        rc = [r for r in R if r['ctrl'] == c and r['ftc'] == ft]
        groups = [
            [r for r in rc if r['scenario'] == 'S3a_mag' and abs(r['fault_mag'] + 0.3) < 1e-9],
            [r for r in rc if r['scenario'] == 'S3a_mag' and abs(r['fault_mag'] + 0.5) < 1e-9],
            [r for r in rc if r['scenario'] in ('S2', 'S3e_seed')],
            [r for r in rc if r['scenario'] == 'S3a_mag' and abs(r['fault_mag'] + 2.0) < 1e-9],
            [r for r in rc if r['scenario'] == 'S3b_ramp'],
            [r for r in rc if r['scenario'] == 'S3c_noise2'],
            [r for r in rc if r['scenario'] == 'S3d_mass'],
            [r for r in rc if r['scenario'] == 'S4_man'],
        ]
        a = {}
        for k, _ in RANK_METRICS:
            gvals = []
            for g in groups:
                if not g:
                    continue
                vals = [r[k] for r in g]
                if k == 't_recover':        # NaN = 30 s icinde banda donmedi -> ceza: kalan sure
                    vals = [v if not math.isnan(v) else 15.0 for v in vals]
                vals = [v for v in vals if not math.isnan(v)]
                if vals:
                    gvals.append(sum(vals) / len(vals))
            a[k] = sum(gvals) / len(gvals) if gvals else float('nan')
        a['false_alarms'] = sum(r['false_alarms'] for r in rc)
        a['n'] = sum(len(g) for g in groups)
        agg[(c, ft)] = a
    ranks = {cf: {} for cf in cfgs}
    for k, _ in RANK_METRICS:
        rk_k = _avg_ranks({cf: agg[cf][k] for cf in cfgs})
        for cf in cfgs:
            ranks[cf][k] = rk_k[cf]
    for cf in cfgs:
        ranks[cf]['mean'] = sum(ranks[cf][k] for k, _ in RANK_METRICS) / len(RANK_METRICS)
    final = sorted(cfgs, key=lambda cf: (ranks[cf]['mean'], agg[cf]['rmse_post']))
    return agg, ranks, final


def write_ranking(R):
    agg, ranks, final = ranking(R)
    L = [r'\begin{tabular}{rl' + 'r' * len(RANK_METRICS) + 'rr}', r'\toprule',
         r'Sıra & Konfigürasyon & ' + ' & '.join(n for _, n in RANK_METRICS) +
         r' & Ort. sıra & Yanlış alarm \\', r'\midrule']
    for i, cf in enumerate(final):
        c, ft = cf
        cells = []
        for k, _ in RANK_METRICS:
            v = agg[cf][k]
            s = {'fhat_err': f(100 * v, 1), 't_detect': f(v, 2), 't_recover': f(v, 2),
                 'J_u': f(v, 4)}.get(k, f(v, 4))
            rk = ranks[cf][k]
            rs = f'{int(rk)}' if abs(rk - round(rk)) < 1e-9 else f'{rk:.1f}'
            cells.append(f'{s}\\,({rs})')
        name = f'{CTRL[c]} + {FTC[ft]}'
        if i == 0:
            name = r'\textbf{' + name + '}'
        L.append(f'{i + 1} & {name} & ' + ' & '.join(cells) +
                 f" & {ranks[cf]['mean']:.2f} & {int(agg[cf]['false_alarms'])} \\\\")
    L += [r'\bottomrule', r'\end{tabular}']
    write('tab_rank', L)
    best = final[0]
    with open(os.path.join(ROOT, 'report', 'tab', 'best.tex'), 'w') as fh:
        fh.write(f'{CTRL[best[0]]} + {FTC[best[1]]}')
    return agg, ranks, final


if __name__ == '__main__' and len(sys.argv) > 1:
    agg, ranks, final = write_ranking(load(sys.argv[1]))
    for i, cf in enumerate(final):
        print(i + 1, CTRL[cf[0]], FTC[cf[1]], 'ort.sira=%.2f' % ranks[cf]['mean'],
              {k: round(agg[cf][k], 4) for k, _ in RANK_METRICS}, 'FA=', agg[cf]['false_alarms'], 'n=', agg[cf]['n'])


def write_abstract(R, final):
    """Ozet paragrafi icin sayilar (CSV'den)."""
    best = final[0]
    s1 = sel(R, scenario='S1', ctrl=best[0], ftc=0)[0]
    s2 = sel(R, scenario='S2', ctrl=best[0], ftc=best[1])[0]
    fa = sum(r['false_alarms'] for r in R if r['ftc'] > 0)
    nrun = len(R)
    txt = (f"Toplam {nrun} Simulink koşusunda (arızasız, basamak, rampa, genlik, gürültü, kütle ve "
           f"manevra senaryoları) hiçbir FTC yönteminde yanlış alarm oluşmamıştır ({int(fa)} yanlış alarm). "
           f"$-1$~m barometre bias'ında FTC'siz durumda arıza sonrası irtifa RMSE'si "
           f"{s1['rmse_post']:.3f}~m iken, en iyi konfigürasyon olan \\textbf{{{CTRL[best[0]]} + {FTC[best[1]]}}} "
           f"ile {s2['rmse_post']:.4f}~m'ye ($e_{{\\max}}$ {100 * s2['emax_post']:.1f}~cm, tespit "
           f"{1000 * s2['t_detect']:.0f}~ms, kestirim hatası {100 * s2['fhat_err']:.1f}~cm) düşmüştür.")
    with open(os.path.join(ROOT, 'report', 'tab', 'abstract_numbers.tex'), 'w') as fh:
        fh.write(txt + '\n')


if __name__ == '__main__' and len(sys.argv) > 1:
    write_abstract(load(sys.argv[1]), final)
