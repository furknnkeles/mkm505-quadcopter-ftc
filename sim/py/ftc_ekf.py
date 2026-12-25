"""Coklu EKF bankasi + sanal irtifa sensoru (ftc_type = 2).

sim/blocks/ftc_ekf_design.m ve sim/blocks/ftc_ekf.m ile BIREBIR ayni matematik.
Durum  x = [z; zdot; th],  th = 1/m (rastgele yuruyus, kutle uyusmazligini yakalar)
Surec  z(k+1)    = z + Ts*zd + Ts^2/2*a
       zd(k+1)   = zd + Ts*a ,          a = U1*cos(phi)*cos(theta)*th - g
       th(k+1)   = th
Olcum  ym = [z_baro; z_radar; z_gps; zdot],  filtre j: y_j = S_j*ym = S_j*H*x + v
       EKF1 = radar+GPS+zdot (baro HARIC) -> sanal sensor
       EKF2 = baro+GPS+zdot   (radar haric)
       EKF3 = baro+radar+zdot (GPS haric)  -> saglikli durumda varsayilan
"""
import numpy as np


def design(P):
    Ts = P['Ts']
    e = {}
    e['nf'] = 3                      # filtre sayisi
    e['nm'] = 3                      # filtre basina olcum sayisi
    # secim matrisleri S_j (3x4), ym = [baro; radar; gps; zdot]
    S = np.zeros((3, 3, 4))
    S[0] = [[0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]   # EKF1: radar, gps, zdot
    S[1] = [[1, 0, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]   # EKF2: baro, gps, zdot
    S[2] = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 0, 1]]   # EKF3: baro, radar, zdot
    e['S'] = S
    e['H'] = np.array([[1, 0, 0], [1, 0, 0], [1, 0, 0], [0, 1, 0.0]])  # ym = H x
    Rfull = P['alt']['R']
    e['R'] = np.array([S[j] @ Rfull @ S[j].T for j in range(3)])
    # surec gurultusu: modellenmemis ivme (aci gurultusu, RK4/ZOH farki, doyum)
    sig_a = 0.3                      # [m/s^2]
    G = np.array([Ts ** 2 / 2, Ts, 0.0])
    e['Q'] = np.outer(G, G) * sig_a ** 2 + np.diag([1e-8, 0.0, (2e-3) ** 2 * Ts])
    e['th0'] = 1.0 / P['m_nom']
    e['P0'] = np.diag([0.05 ** 2, 0.05 ** 2, (0.25 / P['m_nom']) ** 2])
    e['W'] = 25                      # yenilik penceresi [ornek] = 0.25 s
    e['J_th'] = 2.5                  # mevcut filtreden ayrilmak icin mutlak esik
    e['kappa'] = 0.5                 # histerezis: J_yeni < kappa*J_mevcut
    e['N_dwell'] = 3                 # aday kosulunun kesintisiz suresi [ornek]
    e['N_min'] = 50                  # iki gecis arasi min. bekleme [ornek]
    e['N_arm'] = 50                  # baslangicta karar yok [ornek]
    e['j_def'] = 3                   # varsayilan filtre (baro+radar)
    e['J_ok'] = 1.6                  # varsayilana donus esigi
    e['N_back'] = 200                # varsayilana donus icin bekleme [ornek]
    e['N_reinit'] = 100              # yalitim boyunca EKF2/3'u EKF1'den yeniden baslatma periyodu
    e['alpha_f'] = Ts / 0.2          # f_hat alcak geciren (tau = 0.2 s)
    return e


class EKFBankFTC:
    def reset(self, P):
        e = P['ekf']
        self.x = np.zeros((3, 3))
        self.Pc = np.zeros((3, 3, 3))
        self.buf = np.zeros((3, e['W']))
        self.k = 0
        self.jsel = e['j_def']
        self.cnt = 0
        self.cnt_back = 0
        self.since = 0
        self.ninit = 0
        self.fhat = 0.0
        self.first = True
        self.c_prev = 1.0

    def step(self, y, yaux, dU_prev, P):
        e = P['ekf']
        Ts, g = P['Ts'], P['g']
        ym = np.array([y[2], yaux[0], yaux[1], y[5]])
        U1 = P['trim'][0] + dU_prev[0]
        c_now = np.cos(y[6]) * np.cos(y[7])
        if self.first:
            self.c_prev = c_now
            # Her filtre yalnizca kendi kullandigi sensorlerden baslatilir
            inits = [yaux[0], y[2], 0.5 * (y[2] + yaux[0])]
            for j in range(3):
                self.x[j] = [inits[j], y[5], e['th0']]
                self.Pc[j] = e['P0']
        c = self.c_prev
        F = np.array([[1, Ts, Ts ** 2 / 2 * U1 * c], [0, 1, Ts * U1 * c], [0, 0, 1.0]])
        wi = self.k % e['W']
        nu = np.zeros(3)
        for j in range(3):
            x = self.x[j]
            Pj = self.Pc[j]
            if not self.first:
                a = U1 * c * x[2] - g
                x = np.array([x[0] + Ts * x[1] + Ts ** 2 / 2 * a, x[1] + Ts * a, x[2]])
                Pj = F @ Pj @ F.T + e['Q']
            Hj = e['S'][j] @ e['H']
            r = e['S'][j] @ ym - Hj @ x
            Sj = Hj @ Pj @ Hj.T + e['R'][j]
            Sinv = np.linalg.inv(Sj)
            K = Pj @ Hj.T @ Sinv
            x = x + K @ r
            IKH = np.eye(3) - K @ Hj
            Pj = IKH @ Pj @ IKH.T + K @ e['R'][j] @ K.T      # Joseph formu
            self.x[j], self.Pc[j] = x, Pj
            self.buf[j, wi] = r @ Sinv @ r
        self.first = False
        self.c_prev = c_now
        self.k += 1
        nw = min(self.k, e['W'])
        J = self.buf[:, :nw].sum(axis=1) / (e['nm'] * nw)

        # ---------------- karar mantigi (histerezis + bekleme)
        self.since += 1
        jc = self.jsel - 1
        cand = int(np.argmin(J))
        if self.k > e['N_arm']:
            if cand != jc and J[jc] > e['J_th'] and J[cand] < e['kappa'] * J[jc]:
                self.cnt += 1
            else:
                self.cnt = 0
            jd = e['j_def'] - 1
            if jc != jd and J[jd] < e['J_ok']:
                self.cnt_back += 1
            else:
                self.cnt_back = 0
            if self.cnt >= e['N_dwell'] and self.since >= e['N_min']:
                self.jsel = cand + 1
                self.cnt = 0
                self.cnt_back = 0
                self.since = 0
                self.ninit = 0
            elif self.cnt_back >= e['N_back'] and self.since >= e['N_min']:
                self.jsel = e['j_def']
                self.cnt = 0
                self.cnt_back = 0
                self.since = 0

        alarm = 1 if self.jsel == 1 else 0
        ycorr = y.copy()
        ycorr[2] = self.x[self.jsel - 1, 0]
        if alarm:
            # baro yalitildi: EKF2/3 bozuk -> EKF1'den periyodik yeniden baslat
            if self.ninit == 0:
                for j in (1, 2):
                    self.x[j] = self.x[0]
                    self.Pc[j] = self.Pc[0]
                self.ninit = e['N_reinit']
            self.ninit -= 1
            raw = y[2] - self.x[0, 0]
            if self.since == 0:
                self.fhat = raw
            else:
                self.fhat += e['alpha_f'] * (raw - self.fhat)
            fhat = self.fhat
        else:
            self.fhat = 0.0
            fhat = 0.0
        info = np.array([J[0], J[1], J[2], float(self.jsel)])
        return ycorr, fhat, alarm, info
