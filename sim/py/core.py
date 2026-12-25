"""Python ikizi: sim/params_ftc.m + sim/blocks/*.m + sim/sim_loop.m ile birebir ayni algoritma.

MATLAB lisansi olmadan modul gelistirme/ayar/dogrulama icin. Asil teslim MATLAB/Simulink'tir.
Moduller (pid, ftc_parity, ftc_ekf, ftc_smo) ayni isimli .py dosyalarinda, MATLAB
karsiliklariyla ayni matematigi uygular.
"""
import time
import numpy as np


# ---------------------------------------------------------------- yardimcilar
def dlqr(A, B, Q, R):
    S = Q.copy()
    for _ in range(20000):
        K = np.linalg.solve(R + B.T @ S @ B, B.T @ S @ A)
        Sn = A.T @ S @ A - A.T @ S @ B @ K + Q
        if np.linalg.norm(Sn - S) < 1e-10 * max(1.0, np.linalg.norm(S)):
            S = Sn
            break
        S = Sn
    return np.linalg.solve(R + B.T @ S @ B, B.T @ S @ A)


def expm(M):
    # Pade yerine olcekle-kare: kucuk matrisler icin yeterli
    n = M.shape[0]
    nrm = np.linalg.norm(M, 1)
    s = max(0, int(np.ceil(np.log2(nrm))) + 1) if nrm > 0 else 0
    A = M / (2 ** s)
    E = np.eye(n)
    term = np.eye(n)
    for k in range(1, 20):
        term = term @ A / k
        E = E + term
    for _ in range(s):
        E = E @ E
    return E


def c2d(A, B, Ts):
    n, m = A.shape[0], B.shape[1]
    M = np.zeros((n + m, n + m))
    M[:n, :n] = A
    M[:n, n:] = B
    E = expm(M * Ts)
    return E[:n, :n], E[:n, n:]


# ---------------------------------------------------------------- parametreler
def params(**cfg):
    P = dict(ctrl_type=1, ftc_type=0, fault_type=1, fault_mag=-1.0, ramp_rate=-0.1,
             t_fault=15.0, noise_scale=1.0, mass_scale=1.0, seed=1, T_end=30.0,
             ref_type=0, z0=5.0)
    P.update(cfg)
    P['m_nom'] = 0.480
    P['m_true'] = P['m_nom'] * P['mass_scale']
    P['l'] = 0.17
    P['Ixx'], P['Iyy'], P['Izz'] = 5.6e-3, 5.6e-3, 8.1e-3
    P['g'] = 9.81
    P['Ts'] = 0.01
    P['trim'] = np.array([P['m_nom'] * P['g'], 0, 0, 0])

    P['c_yaw'] = 0.016
    P['F_max'] = 2.5 * P['m_nom'] * P['g'] / 4
    c = P['c_yaw']
    P['M_mix'] = np.array([[1, 1, 1, 1], [0, 1, 0, -1], [-1, 0, 1, 0], [c, -c, c, -c]], float)
    P['M_mix_inv'] = np.linalg.inv(P['M_mix'])

    g, Ts = P['g'], P['Ts']
    A = np.zeros((12, 12))
    A[0:3, 3:6] = np.eye(3)
    A[6:9, 9:12] = np.eye(3)
    A[3, 7] = g
    A[4, 6] = -g
    B = np.zeros((12, 4))
    B[5, 0] = 1 / P['m_nom']
    B[9, 1] = P['l'] / P['Ixx']
    B[10, 2] = P['l'] / P['Iyy']
    B[11, 3] = 1 / P['Izz']
    P['A'], P['B'] = A, B

    A_out = np.block([[np.eye(3), np.eye(3) * Ts], [np.zeros((3, 3)), np.eye(3)]])
    B_out = np.vstack([0.5 * Ts ** 2 * np.eye(3), Ts * np.eye(3)])
    P['K_outer'] = dlqr(A_out, B_out, np.diag([10, 10, 10, 15, 15, 2.0]), 0.1 * np.eye(3))
    Ad, Bd = c2d(A, B, Ts)
    P['K_inner'] = dlqr(Ad[6:12, 6:12], Bd[6:12, 1:4], np.diag([50, 50, 50, 1, 1, 1.0]), np.eye(3))
    P['max_angle'] = 0.26

    # PID varsayilanlari (pid.py / params_ftc.m ile ayni tutulmali)
    P['pid'] = dict(Kp_pos=np.array([3.0, 3.0, 12.0]), Ki_pos=np.array([0.05, 0.05, 2.0]),
                    Kd_pos=np.array([4.0, 4.0, 7.0]), Kaw_pos=np.array([0.1, 0.1, 0.7]), wf_pos=30.0,
                    a_lim=np.array([2.55, 2.55, 6.0]),
                    Kp_att=np.array([6.0, 6.0, 3.8]), Ki_att=np.array([0.5, 0.5, 0.3]),
                    Kd_att=np.array([1.05, 1.05, 0.6]), Kaw_att=np.array([0.2, 0.2, 0.2]), wf_att=50.0,
                    tau_lim=np.array([1.5, 1.5, 0.05]))

    sig_main = np.array([0.01, 0.01, 0.03, 0.01, 0.01, 0.01, 1e-3, 1e-3, 1e-3, 1e-3, 1e-3, 1e-3])
    sig_aux = np.array([0.02, 0.10])
    P['sig_main'] = P['noise_scale'] * sig_main
    P['sig_aux'] = P['noise_scale'] * sig_aux

    # Nominal gurultu kovaryansi kullanilir (noise_scale uygulanmaz)
    P['alt'] = dict(Ad=np.array([[1, Ts], [0, 1.0]]), Bd=np.array([Ts ** 2 / 2, Ts]),
                    C=np.array([[1, 0], [1, 0], [1, 0], [0, 1.0]]),
                    R=np.diag(np.array([sig_main[2], sig_aux[0], sig_aux[1],
                                        sig_main[5]]) ** 2))
    X0 = np.zeros(12)
    X0[2] = P['z0']
    P['X0'] = X0
    return P


# ---------------------------------------------------------------- bloklar
def plant_dynamics(X, U, P):
    m, l, Ixx, Iyy, Izz, g = P['m_true'], P['l'], P['Ixx'], P['Iyy'], P['Izz'], P['g']
    phi, th, psi = X[6], X[7], X[8]
    p, q, r = X[9], X[10], X[11]
    U1, U2, U3, U4 = U
    Xd = np.zeros(12)
    Xd[0:3] = X[3:6]
    Xd[3] = (np.cos(phi) * np.sin(th) * np.cos(psi) + np.sin(phi) * np.sin(psi)) * U1 / m
    Xd[4] = (np.cos(phi) * np.sin(th) * np.sin(psi) - np.sin(phi) * np.cos(psi)) * U1 / m
    Xd[5] = -g + np.cos(phi) * np.cos(th) * U1 / m
    Xd[6:9] = X[9:12]
    Xd[9] = q * r * (Iyy - Izz) / Ixx + (l / Ixx) * U2
    Xd[10] = p * r * (Izz - Ixx) / Iyy + (l / Iyy) * U3
    Xd[11] = p * q * (Ixx - Iyy) / Izz + (1 / Izz) * U4
    return Xd


def actuator_mixer(U_cmd, P):
    F = P['M_mix_inv'] @ U_cmd
    F = np.clip(F, 0.0, P['F_max'])
    return P['M_mix'] @ F


def fault_signal(t, P):
    if t >= P['t_fault']:
        if P['fault_type'] == 1:
            return P['fault_mag']
        if P['fault_type'] == 2:
            return P['ramp_rate'] * (t - P['t_fault'])
    return 0.0


def sensors(X, n14, t, P):
    f = fault_signal(t, P)
    y = X + P['sig_main'] * n14[:12]
    y[2] += f
    yaux = np.array([X[2], X[2]]) + P['sig_aux'] * n14[12:14]
    return y, yaux, f


def reference_gen(t, P):
    ref = np.zeros(12)
    ref[2] = P['z0']
    if P['ref_type'] == 1 and t >= 22:
        ref[2] = P['z0'] + 1
    return ref


def lqr_cascade(ref, y, P):
    g = P['g']
    a = P['K_outer'] @ (ref[0:6] - y[0:6])
    dU1 = a[2] * P['m_nom']
    psi = y[8]
    ax_b = a[0] * np.cos(psi) + a[1] * np.sin(psi)
    ay_b = -a[0] * np.sin(psi) + a[1] * np.cos(psi)
    th_d = np.clip(ax_b / g, -P['max_angle'], P['max_angle'])
    ph_d = np.clip(-ay_b / g, -P['max_angle'], P['max_angle'])
    x_in_ref = np.array([ph_d, th_d, ref[8], 0, 0, 0])
    tau = P['K_inner'] @ (x_in_ref - y[6:12])
    return np.concatenate([[dU1], tau])


class NoFTC:
    def reset(self, P):
        pass

    def step(self, y, yaux, dU_prev, P):
        return y.copy(), 0.0, 0, np.zeros(4)


# ---------------------------------------------------------------- dongu
def sim_loop(P, ftc=None, pid=None):
    """ftc: reset(P)/step(y,yaux,dU_prev,P)->(ycorr,fhat,alarm,info) olan nesne.
    pid: reset(P)/step(ref,y,P)->dU olan nesne; ctrl_type==2 ise gerekir."""
    ftc = ftc or NoFTC()
    ftc.reset(P)
    if P['ctrl_type'] == 2:
        pid.reset(P)
    Ts = P['Ts']
    N = int(round(P['T_end'] / Ts)) + 1
    rng = np.random.default_rng(P['seed'])
    X = P['X0'].copy()
    dU_prev = np.zeros(4)
    o = {k: np.zeros((N, w)) for k, w in
         dict(X=12, ref=12, y=12, yaux=2, ycorr=12, info=4, U=4, Uapp=4).items()}
    for k in ('fhat', 'alarm', 'ftrue'):
        o[k] = np.zeros(N)
    o['t'] = np.arange(N) * Ts
    t0 = time.perf_counter()
    for k in range(N):
        t = o['t'][k]
        y, yaux, ftrue = sensors(X, rng.standard_normal(14), t, P)
        ycorr, fhat, alarm, info = ftc.step(y, yaux, dU_prev, P)
        ref = reference_gen(t, P)
        dU = pid.step(ref, ycorr, P) if P['ctrl_type'] == 2 else lqr_cascade(ref, ycorr, P)
        U = P['trim'] + dU
        Uapp = actuator_mixer(U, P)
        o['X'][k], o['ref'][k], o['y'][k], o['yaux'][k] = X, ref, y, yaux
        o['ycorr'][k], o['fhat'][k], o['alarm'][k], o['info'][k] = ycorr, fhat, alarm, info
        o['U'][k], o['Uapp'][k], o['ftrue'][k] = U, Uapp, ftrue
        k1 = plant_dynamics(X, Uapp, P)
        k2 = plant_dynamics(X + Ts / 2 * k1, Uapp, P)
        k3 = plant_dynamics(X + Ts / 2 * k2, Uapp, P)
        k4 = plant_dynamics(X + Ts * k3, Uapp, P)
        X = X + Ts / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
        dU_prev = Uapp - P['trim']
    o['wall_time'] = time.perf_counter() - t0
    o['P'] = P
    return o


# ---------------------------------------------------------------- olcutler
def metrics(o, band=0.05, o_base=None):
    """compute_metrics.m ile ayni tanimlar.
    o_base verilirse (ornegin S4_man icin S0_man), hata arizasiz referans
    yorungesine gore hesaplanir: e_z = o_base['X'][:, 2] - o['X'][:, 2]."""
    P = o['P']
    t, Ts = o['t'], P['Ts']
    ez = (o_base['X'][:, 2] - o['X'][:, 2]) if o_base is not None else (o['ref'][:, 2] - o['X'][:, 2])
    tf = P['t_fault'] if P['fault_type'] != 0 else np.inf
    post = t >= min(tf, t[-1])
    pre = t < tf
    M = {}
    M['rmse_all'] = float(np.sqrt(np.mean(ez ** 2)))
    M['rmse_post'] = float(np.sqrt(np.mean(ez[post] ** 2))) if np.isfinite(tf) else np.nan
    M['emax_post'] = float(np.max(np.abs(ez[post]))) if np.isfinite(tf) else float(np.max(np.abs(ez)))
    al = o['alarm'] > 0.5
    # yanlis alarm: ariza oncesi alarm yukselen kenar sayisi ve toplam suresi [s]
    a_pre = al & pre
    M['false_alarms'] = int(np.sum(np.diff(np.concatenate([[0], a_pre.astype(int)])) == 1))
    M['false_alarm_dur'] = float(np.sum(a_pre) * Ts)
    idx = np.where(al & (t >= tf))[0]
    M['t_detect'] = float(t[idx[0]] - tf) if (np.isfinite(tf) and idx.size) else np.nan
    # toparlanma: arizadan sonra |ez| < band'a kalici donus
    if np.isfinite(tf):
        bad = np.where((np.abs(ez) >= band) & post)[0]
        if bad.size == 0:
            M['t_recover'] = 0.0
        elif bad[-1] >= len(t) - 1 - int(1.0 / Ts):
            M['t_recover'] = np.nan          # son 1 s icinde hala bant disi
        else:
            M['t_recover'] = float(t[bad[-1] + 1] - tf)
    else:
        M['t_recover'] = np.nan
    last = t >= t[-1] - 5
    M['fhat_err'] = float(np.mean(np.abs(o['ftrue'][last] - o['fhat'][last])))
    u0 = P['trim']
    # M_mix ve F_i in [0, F_max] icin gercek fiziksel maks. degerler:
    #   U1_max = 4*F_max, U2_max = F_max, U3_max = F_max, U4_max = 2*c_yaw*F_max
    umax = np.array([4 * P['F_max'], P['F_max'], P['F_max'], 2 * P['c_yaw'] * P['F_max']])
    M['J_u'] = float(Ts * np.sum(((o['Uapp'] - u0) / umax) ** 2))
    M['wall_time'] = o['wall_time']
    return M
