"""Parite uzayi + RLS (ftc_type = 1) -- sim/blocks/ftc_parity_design.m ve ftc_parity.m'nin Python ikizi.

Irtifa alt sistemi x = [z; zdot], olcumler y_a = [z_b; z_r; z_g; zdot], pencere s = 15.
    Y_k = H_o x_{k-s} + H_u U_k + sum_j V_j f_j + n,   U_k = [a_{k-s} .. a_{k-1}]
Yapilandirilmis artiklar (her biri W_i H_o = 0, W_i V_dislanan = 0, W_i V_zdot = 0):
    r_br : baro-radar  (GPS'ten bagimsiz)     h_b = 1
    r_bg : baro-GPS    (radardan bagimsiz)    h_b = 1
    r_rg : radar-GPS   (barodan bagimsiz)     h_r = 1, h_b = 0
Yalitim tablosu: baro arizali <=> F_br & F_bg & ~F_rg.
RLS: [r_br; r_bg] = [h_br; h_bg] f + e,  Cov(e) = W R_stack W' (tam 2x2), unutma lambda.
"""
import numpy as np


def _left_null(M, tol=1e-9):
    """W M = 0 olan satirlarin ortonormal tabani (SVD ile; MATLAB tarafi ayni)."""
    _, S, Vt = np.linalg.svd(M.T)
    r = int(np.sum(S > tol * S[0]))
    return Vt[r:, :]


def design(P, s=15, k_sigma=7.0, decouple_zdot=True, lam=0.90, n_on=3, n_off=20,
           off_ratio=0.6, rls_reset=True):
    alt = P['alt']
    Ad, Bd, C, R = alt['Ad'], alt['Bd'].reshape(2, 1), alt['C'], alt['R']
    p, n = C.shape                                    # 4 olcum, 2 durum
    L = s + 1
    # H_o, H_u
    Ho = np.zeros((p * L, n))
    Hu = np.zeros((p * L, s))
    Ai = np.eye(n)
    for i in range(L):
        Ho[p * i:p * (i + 1), :] = C @ Ai
        Ai = Ad @ Ai
        for j in range(i):                            # a_{k-s+j}, j < i
            Hu[p * i:p * (i + 1), j] = (C @ np.linalg.matrix_power(Ad, i - 1 - j) @ Bd).ravel()
    # ariza yon matrisleri: V[c] = kanal c'nin pencere boyunca tum ornekleri
    V = []
    for c in range(p):
        Vc = np.zeros((p * L, L))
        for i in range(L):
            Vc[p * i + c, i] = 1.0
        V.append(Vc)
    one = np.ones(L)
    Rs = np.kron(np.eye(L), R)
    # (dislanan sensor, duyarli olunacak sensor) : r_br, r_bg, r_rg
    spec = [(2, 0), (1, 0), (0, 1)]
    W = np.zeros((3, p * L))
    for i, (ex, se) in enumerate(spec):
        blocks = [Ho, V[ex]] + ([V[3]] if decouple_zdot else [])
        N = _left_null(np.hstack(blocks))
        v = V[se] @ one                               # sabit bias yonu
        a = np.linalg.solve(N @ Rs @ N.T, N @ v)      # genellestirilmis Rayleigh optimumu
        w = a @ N
        W[i] = w / (w @ v)                            # h_sens = 1 -> artik [m] cinsinden
    WHu = W @ Hu
    Sig = W @ Rs @ W.T                                # artiklarin kovaryansi (3x3)
    sig_r = np.sqrt(np.diag(Sig))
    h = np.array([[W[i] @ V[c] @ one for c in range(3)] for i in range(3)])  # 3x3: artik x [b r g]
    gamma = k_sigma * sig_r
    # analitik en kucuk tespit edilebilir baro bias'i (r_br ve r_bg ikisi de esigi asmali)
    hb = h[:2, 0]
    mdf50 = float(np.max(gamma[:2] / np.abs(hb)))
    mdf99 = float(np.max((gamma[:2] + 2.326 * sig_r[:2]) / np.abs(hb)))
    Rrls = Sig[:2, :2]
    return dict(s=s, L=L, p=p, W=W, WHu=WHu, Ho=Ho, Hu=Hu, Sig=Sig, sig_r=sig_r, h=h,
                gamma=gamma, gamma_off=off_ratio * gamma, k_sigma=k_sigma,
                phi=hb.copy(), Rrls=Rrls, lam=lam, p0=1e4 * Rrls[0, 0], rls_reset=int(rls_reset),
                n_on=n_on, n_off=n_off, mdf50=mdf50, mdf99=mdf99,
                decouple_zdot=int(decouple_zdot))


class ParityFTC:
    def reset(self, P):
        par = P['par']
        self.Y = np.zeros((par['p'], par['L']))       # sutun j = zaman k-s+j
        self.U = np.zeros(par['s'])                   # [a_{k-s} .. a_{k-1}]
        self.nfill = 0
        self.cnt_on = np.zeros(3, int)
        self.cnt_off = np.zeros(3, int)
        self.F = np.zeros(3, int)
        self.theta = 0.0
        self.Prls = par['p0']
        self.alarm_prev = 0
        self.c_prev = None

    def step(self, y, yaux, dU_prev, P):
        par = P['par']
        c_now = np.cos(y[6]) * np.cos(y[7])
        if self.c_prev is None:
            self.c_prev = c_now
        # bilinen giris: bir onceki adimda uygulanan ivme a_{k-1}
        a_prev = (P['trim'][0] + dU_prev[0]) * self.c_prev / P['m_nom'] - P['g']
        self.c_prev = c_now
        self.Y[:, :-1] = self.Y[:, 1:]
        self.Y[:, -1] = [y[2], yaux[0], yaux[1], y[5]]   # HAM olcumler
        self.U[:-1] = self.U[1:]
        self.U[-1] = a_prev
        if self.nfill < par['L']:
            self.nfill += 1
        buf_full = self.nfill >= par['L']
        r = np.zeros(3)
        if buf_full:
            r = par['W'] @ self.Y.ravel(order='F') - par['WHu'] @ self.U
            # kanal bazli kalicilik + histerezis
            for i in range(3):
                if abs(r[i]) > par['gamma'][i]:
                    self.cnt_on[i] += 1
                else:
                    self.cnt_on[i] = 0
                if abs(r[i]) < par['gamma_off'][i]:
                    self.cnt_off[i] += 1
                else:
                    self.cnt_off[i] = 0
                if self.F[i] == 0 and self.cnt_on[i] >= par['n_on']:
                    self.F[i] = 1
                elif self.F[i] == 1 and self.cnt_off[i] >= par['n_off']:
                    self.F[i] = 0
        # yalitim tablosu: giris = F_br & F_bg & ~F_rg ; tutma = alarm & F_br & ~F_rg
        # (yalitildiktan sonra en duyarli artik r_br yeterli; marjinal arizada alarm titremez)
        a_set = self.F[0] == 1 and self.F[1] == 1 and self.F[2] == 0
        a_keep = self.alarm_prev == 1 and self.F[0] == 1 and self.F[2] == 0
        alarm = int(a_set or a_keep)
        if buf_full:
            if alarm == 1 and self.alarm_prev == 0 and par['rls_reset']:
                self.Prls = par['p0']
            # vektor RLS (skaler parametre f), agirlik = artik kovaryansi
            phi = par['phi']
            z = r[:2]
            S = par['lam'] * par['Rrls'] + self.Prls * np.outer(phi, phi)
            K = self.Prls * np.linalg.solve(S, phi)    # S simetrik
            self.theta = self.theta + K @ (z - phi * self.theta)
            self.Prls = (self.Prls - (K @ phi) * self.Prls) / par['lam']
        self.alarm_prev = alarm
        ycorr = y.copy()
        fhat = 0.0
        if alarm:
            fhat = self.theta
            ycorr[2] = y[2] - fhat
        return ycorr, fhat, alarm, np.array([r[0], r[1], r[2], self.theta])
