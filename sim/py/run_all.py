"""run_all.m'nin Python ikizi: ayni senaryo listesi, ayni olcutler.

Kullanim:  python3 -I sim/py/run_all.py [--quick]
Cikti: results/metrics_py.csv, results/traces_py/<senaryo>_c<ctrl>_f<ftc>.csv (secili kosular)
"""
import csv
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import numpy as np  # noqa: E402
import core  # noqa: E402

RES = os.path.join(HERE, '..', '..', 'results')


def load_modules():
    mods = {}
    try:
        import ftc_parity
        mods[1] = (ftc_parity.design, ftc_parity.ParityFTC, 'par')
    except ImportError:
        pass
    try:
        import ftc_ekf
        mods[2] = (ftc_ekf.design, ftc_ekf.EKFBankFTC, 'ekf')
    except ImportError:
        pass
    try:
        import ftc_smo
        mods[3] = (ftc_smo.design, ftc_smo.SMOFTC, 'smo')
    except ImportError:
        pass
    try:
        import pid
        pid_cls = pid.PID
    except ImportError:
        pid_cls = None
    return mods, pid_cls


def scenario_list():
    """run_all.m scenario_list() ile ayni."""
    S = []

    def mk(name, keep, **cfg):
        S.append(dict(name=name, keep=keep, cfg=cfg))

    for c in (1, 2):
        for f in (0, 1, 2, 3):
            mk('S0', True, ctrl_type=c, ftc_type=f, fault_type=0)
            mk('S0_man', False, ctrl_type=c, ftc_type=f, fault_type=0, ref_type=1)
        mk('S1', True, ctrl_type=c, ftc_type=0, fault_type=1)
        mk('S1_ramp', True, ctrl_type=c, ftc_type=0, fault_type=2)
        for f in (1, 2, 3):
            mk('S2', True, ctrl_type=c, ftc_type=f, fault_type=1)
            for a in (-0.3, -0.5, -2.0):
                mk('S3a_mag', False, ctrl_type=c, ftc_type=f, fault_type=1, fault_mag=a)
            mk('S3b_ramp', True, ctrl_type=c, ftc_type=f, fault_type=2)
            mk('S3c_noise2', False, ctrl_type=c, ftc_type=f, fault_type=1, noise_scale=2.0)
            mk('S3d_mass', False, ctrl_type=c, ftc_type=f, fault_type=1, mass_scale=1.1)
            mk('S3d_mass0', False, ctrl_type=c, ftc_type=f, fault_type=0, mass_scale=1.1)
            mk('S4_man', False, ctrl_type=c, ftc_type=f, fault_type=1, ref_type=1)
            for sd in (2, 3, 4, 5):
                mk('S3e_seed', False, ctrl_type=c, ftc_type=f, fault_type=1, seed=sd)
        mk('S3d_mass', False, ctrl_type=c, ftc_type=0, fault_type=1, mass_scale=1.1)
        mk('S3d_mass0', False, ctrl_type=c, ftc_type=0, fault_type=0, mass_scale=1.1)
    return S


def run_one(cfg, mods, pid_cls):
    P = core.params(**cfg)
    ftc = None
    f = P['ftc_type']
    if f:
        design, cls, key = mods[f]
        P[key] = design(P)
        ftc = cls()
    pid = pid_cls() if P['ctrl_type'] == 2 else None
    return core.sim_loop(P, ftc, pid)


FIELDS = ['scenario', 'ctrl', 'ftc', 'fault_type', 'fault_mag', 'ramp_rate', 'noise_scale',
          'mass_scale', 'seed', 'ref_type', 'rmse_all', 'rmse_post', 'emax_post', 't_detect',
          'false_alarms', 't_recover', 'fhat_err', 'J_u', 'wall_time', 'false_alarm_dur']


def main():
    quick = '--quick' in sys.argv
    mods, pid_cls = load_modules()
    os.makedirs(os.path.join(RES, 'traces_py'), exist_ok=True)
    rows = []
    base_man = {}
    S = scenario_list()
    for i, s in enumerate(S):
        cfg = s['cfg']
        f, c = cfg.get('ftc_type', 0), cfg.get('ctrl_type', 1)
        if (f and f not in mods) or (c == 2 and pid_cls is None):
            continue
        if quick and s['name'] not in ('S0', 'S1', 'S2', 'S3b_ramp'):
            continue
        o = run_one(cfg, mods, pid_cls)
        if s['name'] == 'S0_man':
            base_man[(c, f)] = o
        o_base = base_man.get((c, f)) if s['name'] == 'S4_man' else None
        M = core.metrics(o, o_base=o_base)
        P = o['P']
        row = [s['name'], P['ctrl_type'], P['ftc_type'], P['fault_type'], P['fault_mag'],
               P['ramp_rate'], P['noise_scale'], P['mass_scale'], P['seed'], P['ref_type']]
        row += [M[k] for k in FIELDS[10:]]
        rows.append(row)
        print(f"[{i+1:3d}/{len(S)}] {s['name']:<10} ctrl={c} ftc={f} rmse_post={M['rmse_post']:.4f} "
              f"t_d={M['t_detect']:.3f} fhat_err={M['fhat_err']:.4f} FA={M['false_alarms']}", flush=True)
        if s['keep']:
            fn = os.path.join(RES, 'traces_py', f"{s['name']}_c{c}_f{f}.csv")
            dec = slice(None, None, 2)   # 50 Hz yeterli
            cols = np.column_stack([o['t'], o['X'][:, 2], o['ref'][:, 2], o['y'][:, 2],
                                    o['yaux'], o['ycorr'][:, 2], o['fhat'], o['ftrue'],
                                    o['alarm'], o['Uapp'][:, 0], o['info'], o['X'][:, 0:2]])[dec]
            hdr = 't,z,zref,zbaro,zradar,zgps,zcorr,fhat,ftrue,alarm,U1,info1,info2,info3,info4,x,y'
            np.savetxt(fn, cols, delimiter=',', header=hdr, comments='', fmt='%.6g')
    with open(os.path.join(RES, 'metrics_py.csv'), 'w', newline='') as fh:
        w = csv.writer(fh)
        w.writerow(FIELDS)
        w.writerows(rows)
    print('Kaydedildi:', os.path.join(RES, 'metrics_py.csv'))


if __name__ == '__main__':
    main()
