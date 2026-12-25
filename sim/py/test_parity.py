"""Parite + RLS (ftc_type=1) testleri, LQR (ctrl_type=1).   python3 -I test_parity.py [hizli]"""
import os
import sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import core
import ftc_parity as fp

FAST = len(sys.argv) > 1


def run(ftc_type=1, **cfg):
    P = core.params(ftc_type=ftc_type, ctrl_type=1, **cfg)
    P['par'] = fp.design(P)
    o = core.sim_loop(P, fp.ParityFTC() if ftc_type == 1 else None)
    return o, core.metrics(o)


def fmt(v, f='%.3f'):
    return 'nan' if (v is None or (isinstance(v, float) and np.isnan(v))) else f % v


def row(name, M, o=None):
    extra = ''
    if o is not None:
        P = o['P']
        post = o['t'] >= P['t_fault'] + 1.0
        if P['fault_type'] != 0:
            e = np.abs(o['ftrue'][post] - o['info'][post, 3])
            extra = ' max|f-fhat|(t>tf+1)=%s' % fmt(float(e.max()) if e.size else np.nan)
    print('%-30s FA=%d t_det=%s fhat_err=%s rmse_post=%s emax_post=%s t_rec=%s rmse_all=%s%s'
          % (name, M['false_alarms'], fmt(M['t_detect']), fmt(M['fhat_err'], '%.4f'),
             fmt(M['rmse_post'], '%.4f'), fmt(M['emax_post'], '%.4f'), fmt(M['t_recover'], '%.2f'),
             fmt(M['rmse_all'], '%.4f'), extra))


def main():
    P = core.params(ftc_type=1)
    d = fp.design(P)
    print('--- tasarim (noise_scale=1)')
    print('sigma_r [br bg rg] =', np.round(d['sig_r'], 5), ' gamma =', np.round(d['gamma'], 4),
          ' k_sigma =', d['k_sigma'])
    print('h (satir: artik, sutun: [b r g]) =', np.round(d['h'], 6).tolist())
    print('max|W H_o| = %.2e  max|W H_u| = %.2e  max|W_zdot| = %.2e'
          % (np.abs(d['W'] @ d['Ho']).max(), np.abs(d['WHu']).max(), np.abs(d['W'][:, 3::4]).max()))
    d2 = fp.design(P, decouple_zdot=False)
    print('zdot ayrilmadan optimum: sigma_r =', np.round(d2['sig_r'], 5),
          ' max|W_zdot| = %.1e' % np.abs(d2['W'][:, 3::4]).max())
    print('analitik MDF (50%% / 99%% tespit): %.3f / %.3f m' % (d['mdf50'], d['mdf99']))

    print('\n--- S0 yanlis alarm')
    seeds = range(1, 3 if FAST else 6)
    tot = 0
    zmax = np.zeros(3)
    for cfg in [dict(), dict(ref_type=1), dict(noise_scale=2), dict(mass_scale=1.1),
                dict(ref_type=1, noise_scale=2, mass_scale=1.1)]:
        fa = []
        for sd in seeds:
            o, M = run(fault_type=0, seed=sd, **cfg)
            fa.append(M['false_alarms'])
            ok = o['t'] >= 0.2
            zmax = np.maximum(zmax, np.abs(o['info'][ok, :3]).max(0) / o['P']['par']['sig_r'])
        tot += sum(fa)
        print('%-40s seeds=%d FA=%s' % (cfg, len(fa), fa))
    print('S0 toplam FA = %d,  max|r_i|/sigma_i = %s' % (tot, np.round(zmax, 2)))
    # tasarim nominal gurultuyle, kosum x2 gurultuyle (gurultu bilinmiyor)
    Pn = core.params(ftc_type=1, ctrl_type=1, fault_type=0, noise_scale=2)
    Pn['par'] = fp.design(core.params(ftc_type=1))
    o = core.sim_loop(Pn, fp.ParityFTC())
    print('S0 noise x2 ama esik nominal gurultuden: FA=%d' % core.metrics(o)['false_alarms'])

    print('\n--- S1 (FTC yok) vs S2 (parite) ve duyarlilik')
    cases = [('step -1 (S1, ftc=0)', 0, dict()), ('step -1 (S2)', 1, dict()),
             ('step -0.3', 1, dict(fault_mag=-0.3)), ('step -0.5', 1, dict(fault_mag=-0.5)),
             ('step -2', 1, dict(fault_mag=-2.0)), ('step +1', 1, dict(fault_mag=1.0)),
             ('ramp -0.1 (S1, ftc=0)', 0, dict(fault_type=2)), ('ramp -0.1', 1, dict(fault_type=2)),
             ('step -1 noise x2', 1, dict(noise_scale=2)), ('step -1 mass x1.1', 1, dict(mass_scale=1.1)),
             ('ramp noise x2', 1, dict(fault_type=2, noise_scale=2)),
             ('ramp mass x1.1', 1, dict(fault_type=2, mass_scale=1.1))]
    for name, ft, cfg in cases:
        o, M = run(ftc_type=ft, **cfg)
        row(name, M, o if ft == 1 else None)

    print('\n--- S2 tohum dagilimi (-1 m)')
    td, fe = [], []
    for sd in seeds:
        o, M = run(seed=sd)
        td.append(M['t_detect'])
        fe.append(M['fhat_err'])
    print('t_detect =', np.round(td, 3), ' fhat_err =', np.round(fe, 4))

    print('\n--- ampirik MDF (basamak, %d tohum, T_end=30): tespit (<=1 s / <=15 s), alarm yukselen kenar' % len(seeds))
    for mag in [0.06, 0.08, 0.10, 0.12, 0.14, 0.16, 0.20]:
        d1, d15, edges, frac = 0, 0, [], []
        for sd in seeds:
            o, M = run(fault_mag=-mag, seed=sd)
            td = M['t_detect']
            d1 += int(not np.isnan(td) and td <= 1.0)
            d15 += int(not np.isnan(td))
            post = o['t'] >= o['P']['t_fault']
            al = (o['alarm'][post] > 0.5).astype(int)
            edges.append(int(np.sum(np.diff(np.concatenate([[0], al])) == 1)))
            frac.append(float(al.mean()))
        print('  |f| = %.2f m : <=1 s %d/%d, <=15 s %d/%d, kenar=%s, alarm orani=%s'
              % (mag, d1, len(seeds), d15, len(seeds), edges, np.round(frac, 2)))

if __name__ == '__main__':
    main()
