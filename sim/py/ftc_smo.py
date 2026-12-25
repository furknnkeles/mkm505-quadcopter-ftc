"""SMO (Tan & Edwards 2002) barometre sensor-arizasi yeniden olusturma -- ftc_type = 3.

sim/blocks/ftc_smo_design.m + sim/blocks/ftc_smo.m ile birebir ayni matematik.

Artirilmis durum x_a = [z; zdot; z_f],  z_f: barometrenin birinci derece filtresi
    z_f' = -lam_f z_f + lam_f z_b ,  z_b = z + f + n
    x_a' = A_s x_a + B_s a + E_s f ,  E_s = [0; 0; lam_f]
Cikislar y = [z_radar; zdot; z_f]  (C = I3, z_f kendi hesapladigimiz sinyal)
Gozleyici:  xh' = A_s xh + B_s a + L (y - xh) + E_s nu,  nu = rho*sat(e_f/eps)
Yeniden olusturma: f_hat = LPF_tau_f(nu)   (esdeger cikis enjeksiyonu)
"""
import numpy as np


def design(P):
    lam_f = 10.0      # barometre on-filtresi [rad/s]
    rho = 3.0         # kayma kazanci, > sup|f| (2 m basamak, 1.5 m rampa)
    eps = 0.05        # sinir tabakasi [m]
    l1, l2, lf = 2.0, 5.0, 1.0   # A_e = A_s - L C kutuplari: -l1, -l2, -lf
    tau_f = 0.10      # nu alcak geciren filtre zaman sabiti [s]
    nsub = 30         # Ts basina ic alt adim (ileri Euler, h = Ts/nsub)
    gam, N = 0.10, 10            # alarm esigi [m], ardisik ornek sayisi
    gam_off, N_off = 0.05, 50    # birakma histerezisi

    A_s = np.array([[0, 1, 0], [0, 0, 0], [lam_f, 0, -lam_f]], float)
    B_s = np.array([0, 1, 0], float)
    E_s = np.array([0, 0, lam_f], float)
    # L: satir 1 -> z_hat' = zdot_olc + l1 (z_r - z_hat) (tamamlayici filtre)
    #    satir 2 -> v_hat' = a + l2 (zdot_olc - v_hat)
    #    satir 3 -> A_e(3,:) = [lam_f 0 -lf]
    L = np.array([[l1, 1, 0], [0, l2, 0], [0, 0, lf - lam_f]], float)
    A_e = A_s - L
    # Lyapunov P = diag(p1,p2,p3) (p3=1); A_e'P+PA_e<0  <=>  p1 > lam_f^2/(4 l1 lf)
    Pl = np.diag([lam_f ** 2 / (2 * l1 * lf), 1.0, 1.0])
    Q = A_e.T @ Pl + Pl @ A_e
    F = (E_s @ Pl)[None, :]          # E_s'P = F C,  C = I3  ->  F = [0 0 lam_f]
    h = P['Ts'] / nsub
    k_sl = lf + lam_f * rho / eps    # sinir tabakasi icindeki esdeger kutup [rad/s]
    return dict(lam_f=lam_f, rho=rho, eps=eps, l1=l1, l2=l2, lf=lf, tau_f=tau_f,
                nsub=nsub, h=h, gam=gam, N=N, gam_off=gam_off, N_off=N_off,
                A_s=A_s, B_s=B_s, E_s=E_s, L=L, A_e=A_e, eig_Ae=np.linalg.eigvals(A_e),
                Plyap=Pl, eig_Q=np.linalg.eigvalsh(Q), F=F, k_sl=k_sl,
                kh=k_sl * h,                         # ayrik kararlilik: < 2 (hedef << 1)
                bias_rel=lf * eps / (lam_f * rho))   # kalici durum: nu = f/(1+bias_rel)


class SMOFTC:
    def reset(self, P):
        self.init = False

    def step(self, y, yaux, dU_prev, P):
        s = P['smo']
        zb, zr, vm = y[2], yaux[0], y[5]
        c_now = np.cos(y[6]) * np.cos(y[7])
        if not self.init:
            self.init = True
            self.zf = zb
            self.xh = np.array([zr, vm, zb])
            self.fr = 0.0
            self.alarm = 0
            self.con = 0
            self.coff = 0
            self.c_prev = c_now
        a = (P['trim'][0] + dU_prev[0]) * self.c_prev / P['m_nom'] - P['g']
        self.c_prev = c_now
        lam, rho, eps, h, L = s['lam_f'], s['rho'], s['eps'], s['h'], s['L']
        ym = np.zeros(3)
        nu = 0.0
        ef = 0.0
        for _ in range(int(s['nsub'])):
            ym[0], ym[1], ym[2] = zr, vm, self.zf
            e = ym - self.xh
            ef = e[2]
            nu = rho * min(1.0, max(-1.0, ef / eps))
            dxh = s['A_s'] @ self.xh + s['B_s'] * a + L @ e + s['E_s'] * nu
            dzf = -lam * self.zf + lam * zb
            dfr = (nu - self.fr) / s['tau_f']
            self.xh = self.xh + h * dxh
            self.zf = self.zf + h * dzf
            self.fr = self.fr + h * dfr
        fr = self.fr
        # alarm + histerezis
        if self.alarm == 0:
            self.con = self.con + 1 if abs(fr) > s['gam'] else 0
            if self.con >= s['N']:
                self.alarm, self.coff = 1, 0
        else:
            self.coff = self.coff + 1 if abs(fr) < s['gam_off'] else 0
            if self.coff >= s['N_off']:
                self.alarm, self.con = 0, 0
        ycorr = y.copy()
        fhat = 0.0
        if self.alarm == 1:
            fhat = fr
            ycorr[2] = y[2] - fhat
        info = np.array([nu, ef, self.xh[0], fr])
        return ycorr, fhat, self.alarm, info
