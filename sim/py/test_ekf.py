"""Coklu EKF FTC testleri (LQR, ctrl_type=1).  Calistir:  python3 -I sim/py/test_ekf.py"""
import os
import sys
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import core            # noqa: E402
import ftc_ekf         # noqa: E402


def run(ftc_type=2, **cfg):
    P = core.params(ftc_type=ftc_type, ctrl_type=1, **cfg)
    P['ekf'] = ftc_ekf.design(P)
    o = core.sim_loop(P, ftc_ekf.EKFBankFTC() if ftc_type == 2 else None)
    M = core.metrics(o)
    # ek olcutler: secim degisimi sayisi, ariza sonrasi f_hat hatasi
    js = o['info'][:, 3]
    M['n_switch'] = int(np.sum(np.diff(js) != 0))
    M['alarm_end'] = int(o['alarm'][-1])
    return o, M


def fmt(v, w=8, p=3):
    if isinstance(v, float) and np.isnan(v):
        return 'nan'.rjust(w)
    return f'{v:{w}.{p}f}' if isinstance(v, float) else str(v).rjust(w)


def table(rows):
    keys = ['false_alarms', 't_detect', 'fhat_err', 'rmse_post', 'emax_post', 't_recover',
            'n_switch', 'wall_time']
    print(f"{'case':34s}" + ''.join(k[:9].rjust(10) for k in keys))
    for name, M in rows:
        print(f'{name:34s}' + ''.join(fmt(M[k], 10) for k in keys))


def main():
    rows = []
    # ---- S0: saglikli -> yanlis alarm
    fa = 0
    for seed in range(1, 6):
        for cfg in (dict(), dict(ref_type=1), dict(noise_scale=2.0), dict(mass_scale=1.1),
                    dict(ref_type=1, noise_scale=2.0, mass_scale=1.1)):
            o, M = run(fault_type=0, seed=seed, **cfg)
            n = int(np.sum(np.diff(np.concatenate([[0], o['alarm']])) == 1))
            fa += n
            if n or M['n_switch']:
                print('  S0 alarm/switch:', seed, cfg, n, M['n_switch'],
                      'maxJ=', o['info'][50:, :3].max(axis=0).round(2))
    print(f'S0 toplam yanlis alarm (25 kosu, 30 s): {fa}')
    o, M = run(fault_type=0)
    print('S0 nominal J ortalama:', o['info'][100:, :3].mean(axis=0).round(3),
          ' th_hat/th:', None)

    # ---- S1 vs S2
    _, M = run(ftc_type=0, fault_type=1);           rows.append(('S1 step -1 (no FTC)', M))
    o2, M = run(fault_type=1);                       rows.append(('S2 step -1 EKF', M))
    for mag in (-0.3, -0.5, -2.0):
        _, M = run(fault_type=1, fault_mag=mag);     rows.append((f'S2 step {mag}', M))
    _, M = run(ftc_type=0, fault_type=2);            rows.append(('S1 ramp -0.1 (no FTC)', M))
    _, M = run(fault_type=2);                        rows.append(('S2 ramp -0.1 EKF', M))
    _, M = run(fault_type=1, noise_scale=2.0);       rows.append(('S2 step -1 noise x2', M))
    _, M = run(fault_type=1, mass_scale=1.1);        rows.append(('S2 step -1 mass x1.1', M))
    _, M = run(ftc_type=0, fault_type=1, mass_scale=1.1); rows.append(('S1 step -1 mass x1.1', M))
    _, M = run(fault_type=2, noise_scale=2.0, mass_scale=1.1)
    rows.append(('S2 ramp noise2 mass1.1', M))
    _, M = run(ftc_type=0, fault_type=0);            rows.append(('S0 no FTC (nominal)', M))
    _, M = run(fault_type=0);                        rows.append(('S0 EKF (nominal)', M))
    table(rows)

    # seed istatistigi: -1 m basamak
    td, fe = [], []
    for seed in range(1, 11):
        _, M = run(fault_type=1, seed=seed)
        td.append(M['t_detect']); fe.append(M['fhat_err'])
    print(f'-1 m, 10 tohum: t_detect ort {np.mean(td):.3f} maks {np.max(td):.3f} s; '
          f'|f-fhat| ort {np.mean(fe)*100:.2f} maks {np.max(fe)*100:.2f} cm')
    t = o2['t']
    i = int(np.argmax(o2['alarm'] > 0))
    print('S2 -1 m: z hatasi alarm civari (ref-z) maks |e| [t_f, t_f+1s]:',
          round(float(np.max(np.abs(o2['ref'][(t >= 15) & (t < 16), 2]
                                     - o2['X'][(t >= 15) & (t < 16), 2]))), 4), 'alarm idx t=', t[i])


if __name__ == '__main__':
    main()
