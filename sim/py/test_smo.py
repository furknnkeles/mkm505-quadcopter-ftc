"""SMO (ftc_type=3) test betigi.  Calistirma:  python3 -I sim/py/test_smo.py"""
import os
import sys
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import core       # noqa: E402
import ftc_smo    # noqa: E402


def run(ftc_type=3, **cfg):
    P = core.params(ftc_type=ftc_type, ctrl_type=1, **cfg)
    P['smo'] = ftc_smo.design(P)
    o = core.sim_loop(P, ftc_smo.SMOFTC() if ftc_type == 3 else core.NoFTC())
    M = core.metrics(o)
    # ek: kalici durum yeniden olusturma hatasi (son 5 s, ham f_hat) ve S0 gurultu istatistigi
    last = o['t'] >= o['t'][-1] - 5
    M['fraw_err'] = float(np.mean(np.abs(o['ftrue'][last] - o['info'][last, 3])))
    pre = o['t'] < (P['t_fault'] if P['fault_type'] else np.inf)
    pre &= o['t'] >= 1.0
    M['fraw_max_pre'] = float(np.max(np.abs(o['info'][pre, 3])))
    M['fraw_std_pre'] = float(np.std(o['info'][pre, 3]))
    return M, o


def fmt(name, M):
    f = lambda v: ' nan ' if v is None or (isinstance(v, float) and np.isnan(v)) else f'{v:6.3f}'
    return (f"{name:<28s} FA={M['false_alarms']:d} td={f(M['t_detect'])} "
            f"|f-fh|={f(M['fhat_err'])} raw={f(M['fraw_err'])} rmse_post={f(M['rmse_post'])} "
            f"emax={f(M['emax_post'])} trec={f(M['t_recover'])} max|fr|pre={f(M['fraw_max_pre'])} "
            f"std={f(M['fraw_std_pre'])}")


def main():
    P = core.params(ftc_type=3)
    s = ftc_smo.design(P)
    print('SMO tasarim:')
    for k in ('lam_f', 'rho', 'eps', 'l1', 'l2', 'lf', 'tau_f', 'nsub', 'gam', 'N',
              'gam_off', 'N_off', 'k_sl', 'kh', 'bias_rel'):
        print(f'  {k:8s} = {s[k]}')
    print('  eig(A_e)   =', np.round(s['eig_Ae'], 4))
    print('  P_lyap     =', np.diag(s['Plyap']))
    print("  eig(A_e'P+PA_e) =", np.round(s['eig_Q'], 4))
    print('  F (E_s\'P = F C) =', s['F'])
    print('  kh (tek adim, nsub=1) =', s['k_sl'] * P['Ts'])
    print()

    print('--- S0 (ariza yok) ---')
    worst = 0.0
    for sc in [dict(), dict(ref_type=1), dict(noise_scale=2), dict(mass_scale=1.1),
               dict(ref_type=1, noise_scale=2, mass_scale=1.1)]:
        for seed in range(1, 6):
            M, _ = run(fault_type=0, seed=seed, **sc)
            worst = max(worst, M['fraw_max_pre'])
            print(fmt(f'S0 {sc} s{seed}', M))
    print(f'S0 en kotu max|f_raw| = {worst:.4f} m  (gamma = {s["gam"]})\n')

    print('--- S1 (FTC yok) / S2 (SMO) ---')
    cases = [('S2 step -1', dict(fault_type=1, fault_mag=-1.0)),
             ('step -0.3', dict(fault_type=1, fault_mag=-0.3)),
             ('step -0.5', dict(fault_type=1, fault_mag=-0.5)),
             ('step -2', dict(fault_type=1, fault_mag=-2.0)),
             ('ramp -0.1', dict(fault_type=2, ramp_rate=-0.1)),
             ('step -1 noise x2', dict(fault_type=1, fault_mag=-1.0, noise_scale=2)),
             ('step -1 mass x1.1', dict(fault_type=1, fault_mag=-1.0, mass_scale=1.1)),
             ('step -1 ref_type 1', dict(fault_type=1, fault_mag=-1.0, ref_type=1))]
    for name, cfg in cases:
        M1, _ = run(ftc_type=0, **cfg)
        print(fmt('S1 ' + name, M1))
        for seed in (1, 2, 3):
            M, _ = run(seed=seed, **cfg)
            print(fmt(f'SMO {name} s{seed}', M))


if __name__ == '__main__':
    main()
