"""Kaskat PID testi/ayari: LQR ile adil karsilastirma.

Calistirma:  python3 -I sim/py/test_pid.py
  - tasarim kutuplari (ideal ic dongu varsayimiyla surekli zaman)
  - z basamak (ref_type=1, t=22 s 5->6 m) ve x basamak (yalnizca bu betikte) yaniti
  - S0, S1, ref basamagi, mass_scale=1.1 icin core.metrics tablosu (LQR vs PID)
  - nominal hover'da motor doyumu kontrolu, MATLAB/Python kazanc esitligi kontrolu
"""
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import core  # noqa: E402
from pid import PID  # noqa: E402


# ------------------------------------------------------------------ yardimcilar
def run(ctrl, **cfg):
    P = core.params(ctrl_type=ctrl, **cfg)
    return core.sim_loop(P, pid=PID())


def run_with_ref(ctrl, ref_fn, **cfg):
    """Referansi gecici olarak degistirerek kos (reference_gen dosyasi degismez)."""
    orig = core.reference_gen
    core.reference_gen = ref_fn
    try:
        return run(ctrl, **cfg)
    finally:
        core.reference_gen = orig


def step_info(t, yv, t0, y0, y1, tol=0.02):
    m = t >= t0
    tt, yy = t[m] - t0, (yv[m] - y0) / (y1 - y0)
    def first(level):
        i = np.where(yy >= level)[0]
        return tt[i[0]] if i.size else np.nan
    tr = first(0.9) - first(0.1)
    os_ = max(0.0, (yy.max() - 1) * 100)
    out = np.where(np.abs(yy - 1) > tol)[0]
    ts = tt[out[-1] + 1] if out.size and out[-1] + 1 < len(tt) else (0.0 if not out.size else np.nan)
    return tr, os_, ts


def motor_sat_fraction(o):
    P = o['P']
    F = (P['M_mix_inv'] @ o['U'].T).T
    sat = (F <= 0.0) | (F >= P['F_max'])
    return float(np.mean(np.any(sat, axis=1)))


def design_poles(P):
    G = P['pid']
    b_att = np.array([P['l'] / P['Ixx'], P['l'] / P['Iyy'], 1 / P['Izz']])
    print('Tasarim kutuplari (surekli zaman, ideal ic dongu / ideal turev):')
    for i, ax in enumerate('xyz'):
        r = np.roots([1, G['Kd_pos'][i], G['Kp_pos'][i], G['Ki_pos'][i]])
        print(f'  PID {ax}: s^3+{G["Kd_pos"][i]:g}s^2+{G["Kp_pos"][i]:g}s+{G["Ki_pos"][i]:g}'
              f'  -> {np.array2string(np.sort_complex(r), precision=3)}')
    for i, ax in enumerate(['phi', 'theta', 'psi']):
        b = b_att[i]
        r = np.roots([1, b * G['Kd_att'][i], b * G['Kp_att'][i], b * G['Ki_att'][i]])
        print(f'  PID {ax}: s^3+{b*G["Kd_att"][i]:.2f}s^2+{b*G["Kp_att"][i]:.2f}s+'
              f'{b*G["Ki_att"][i]:.2f}  -> {np.array2string(np.sort_complex(r), precision=3)}')
    K, Ki = P['K_outer'], P['K_inner']
    for i, ax in enumerate('xyz'):
        r = np.roots([1, K[i, i + 3], K[i, i]])
        print(f'  LQR {ax}: s^2+{K[i,i+3]:.3f}s+{K[i,i]:.3f} -> {np.array2string(r, precision=3)}')
    for i, ax in enumerate(['phi', 'theta', 'psi']):
        b = b_att[i]
        r = np.roots([1, b * Ki[i, i + 3], b * Ki[i, i]])
        print(f'  LQR {ax}: s^2+{b*Ki[i,i+3]:.2f}s+{b*Ki[i,i]:.2f} -> {np.array2string(r, precision=3)}')


def check_matlab_equal():
    """params_ftc.m icindeki P.pid.* degerleri core.params()['pid'] ile ayni mi?"""
    path = os.path.join(HERE, '..', 'params_ftc.m')
    txt = open(path).read()
    G = core.params()['pid']
    ok = True
    for k, v in G.items():
        m = re.search(r'P\.pid\.' + k + r'\s*=\s*(\[[^\]]*\]|[-+0-9.eE]+)', txt)
        if not m:
            print(f'  EKSIK: P.pid.{k} params_ftc.m icinde yok'); ok = False; continue
        s = m.group(1).strip('[]')
        mv = np.array([float(x) for x in re.split(r'[;,\s]+', s) if x])
        if mv.size != np.size(v) or not np.allclose(mv, v):
            print(f'  FARK: P.pid.{k}: MATLAB {mv}  Python {v}'); ok = False
    print('MATLAB/Python PID kazanclari ayni' if ok else 'MATLAB/Python PID kazanclari FARKLI!')
    return ok


# ------------------------------------------------------------------ ana
def main():
    np.set_printoptions(precision=3, suppress=True)
    P = core.params()
    check_matlab_equal()
    design_poles(P)

    print('\nz basamak (t=22 s, 5->6 m, ariza yok): rise10-90 / asim / %2 yerlesme')
    for c, name in ((1, 'LQR'), (2, 'PID')):
        o = run(c, fault_type=0, ref_type=1)
        tr, os_, ts = step_info(o['t'], o['X'][:, 2], 22.0, 5.0, 6.0)
        print(f'  {name}: tr={tr:.2f} s  OS={os_:.1f} %  ts={ts:.2f} s  '
              f'maxU1={o["U"][:,0].max():.2f} N  motor doyum orani={motor_sat_fraction(o)*100:.1f} %')

    def ref_x(t, P):
        r = np.zeros(12)
        r[2] = P['z0']
        if t >= 5:
            r[0] = 1.0
        return r
    print('\nx basamak (t=5 s, 0->1 m, yalnizca test betiginde):')
    for c, name in ((1, 'LQR'), (2, 'PID')):
        o = run_with_ref(c, ref_x, fault_type=0, T_end=25.0)
        tr, os_, ts = step_info(o['t'], o['X'][:, 0], 5.0, 0.0, 1.0)
        print(f'  {name}: tr={tr:.2f} s  OS={os_:.1f} %  ts={ts:.2f} s  '
              f'max|theta|={np.abs(o["X"][:,7]).max():.3f} rad  '
              f'max|z-5|={np.abs(o["X"][:,2]-5).max():.3f} m  '
              f'motor doyum={motor_sat_fraction(o)*100:.1f} %')

    def ref_big(t, P):
        r = np.zeros(12)
        r[2] = P['z0']
        if t >= 5:
            r[0], r[1], r[2], r[8] = 5.0, -3.0, P['z0'] + 3.0, 0.5
        return r
    print('\nBuyuk basamak / anti-windup testi (t=5 s: x 5 m, y -3 m, z +3 m, psi 0.5 rad):')
    for c, name in ((1, 'LQR'), (2, 'PID')):
        o = run_with_ref(c, ref_big, fault_type=0, T_end=30.0)
        s = []
        for i, lab, y0, y1 in ((0, 'x', 0, 5), (1, 'y', 0, -3), (2, 'z', 5, 8), (8, 'psi', 0, 0.5)):
            tr, os_, ts = step_info(o['t'], o['X'][:, i], 5.0, y0, y1)
            s.append(f'{lab}: tr={tr:.2f} OS={os_:.1f}% ts={ts:.2f}')
        print(f'  {name}: ' + ' | '.join(s) + f' | doyum={motor_sat_fraction(o)*100:.1f} %')

    scen = [('S0 nominal', dict(fault_type=0)),
            ('S1 bias-1m', dict(fault_type=1, fault_mag=-1.0)),
            ('ref step', dict(fault_type=0, ref_type=1)),
            ('mass x1.1', dict(fault_type=0, mass_scale=1.1))]
    keys = ['rmse_all', 'rmse_post', 'emax_post', 't_recover', 'J_u']
    print('\nMetrikler (core.metrics) + ek: ss_z = son 5 s ort. (z_ref - z), xy_rms, doyum %')
    print(f'{"senaryo":12s} {"ctrl":4s} ' + ' '.join(f'{k:>9s}' for k in keys)
          + f' {"ss_z":>8s} {"z_end":>7s} {"xy_rms":>8s} {"sat%":>6s}')
    for sname, cfg in scen:
        for c, name in ((1, 'LQR'), (2, 'PID')):
            o = run(c, **cfg)
            M = core.metrics(o)
            last = o['t'] >= o['t'][-1] - 5
            ss = np.mean(o['ref'][last, 2] - o['X'][last, 2])
            zend = np.mean(o['X'][last, 2])
            xy = np.sqrt(np.mean(o['X'][:, 0] ** 2 + o['X'][:, 1] ** 2))
            print(f'{sname:12s} {name:4s} ' + ' '.join(f'{M[k]:9.4f}' for k in keys)
                  + f' {ss:8.4f} {zend:7.3f} {xy:8.4f} {motor_sat_fraction(o)*100:6.1f}')
            assert np.all(np.isfinite(o['X'])) and np.abs(o['X'][:, 6:8]).max() < 0.5, 'kararsiz'


if __name__ == '__main__':
    main()
