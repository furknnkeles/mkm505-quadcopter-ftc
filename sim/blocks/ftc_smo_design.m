function smo = ftc_smo_design(P)
%FTC_SMO_DESIGN  Kayan kipli gozleyici (Tan & Edwards 2002) tasarimi, ftc_type = 3.
%   Artirilmis durum x_a = [z; zdot; z_f], z_f: barometrenin 1. derece filtresi
%       z_f' = -lam_f*z_f + lam_f*z_b,   z_b = z + f + n
%       x_a' = A_s*x_a + B_s*a + E_s*f,  E_s = [0;0;lam_f]  (sensor arizasi -> giris arizasi)
%   Cikislar y = [z_radar; zdot; z_f]  ->  C = I3
%   Gozleyici: xh' = A_s*xh + B_s*a + L*(y - xh) + E_s*nu,  nu = rho*sat(e_f/eps)
%   f_hat = LPF_tau_f(nu)  (esdeger cikis enjeksiyonu)
%
%   Hata dinamigi: e' = A_e*e + E_s*(f - nu),  A_e = A_s - L*C
%     A_e = [-l1 0 0; 0 -l2 0; lam_f 0 -lf]   (ucgen -> kutuplar -l1, -l2, -lf)
%     L satir 1: z_hat' = zdot_olc + l1*(z_r - z_hat)   (tamamlayici filtre; model
%                ivmesinden bagimsiz -> kutle uyusmazligi f_hat'a sizmaz)
%   Lyapunov: P_l = diag(p1,1,1), A_e'P_l + P_l*A_e < 0  <=>  p1 > lam_f^2/(4*l1*lf)
%             E_s'*P_l = F*C  ->  F = [0 0 lam_f]  (nu yalnizca e_f'ye bagli)
%   Sinir tabakasi icinde: e_f' = -(lf + lam_f*rho/eps)*e_f + lam_f*f
%     kalici durum nu = f/(1 + bias_rel),  bias_rel = lf*eps/(lam_f*rho)  (= %0.17)
%   Ayriklastirma: Ts icinde nsub ileri-Euler alt adimi (olcumler ZOH),
%     k_sl*h = (lf + lam_f*rho/eps)*Ts/nsub = 0.200 (nsub = 1 icin 6.01: kararsiz)
smo.lam_f = 10.0;     % on-filtre [rad/s]
smo.rho   = 3.0;      % kayma kazanci > sup|f| (2 m basamak, 1.5 m rampa)
smo.eps   = 0.05;     % sinir tabakasi [m]
smo.l1 = 2.0;  smo.l2 = 5.0;  smo.lf = 1.0;
smo.tau_f = 0.10;     % nu alcak geciren filtre [s]
smo.nsub  = 30;       % alt adim sayisi
smo.h     = P.Ts / smo.nsub;
smo.gam   = 0.10;  smo.N     = 10;    % alarm: |f_hat| > gam, N ardisik ornek
smo.gam_off = 0.05; smo.N_off = 50;   % birakma histerezisi

lam = smo.lam_f;
smo.A_s = [0 1 0; 0 0 0; lam 0 -lam];
smo.B_s = [0; 1; 0];
smo.E_s = [0; 0; lam];
smo.L   = [smo.l1 1 0; 0 smo.l2 0; 0 0 smo.lf - lam];
smo.A_e = smo.A_s - smo.L;
smo.eig_Ae = real(eig(smo.A_e));
smo.Plyap = diag([lam^2/(2*smo.l1*smo.lf), 1, 1]);
Q = smo.A_e' * smo.Plyap + smo.Plyap * smo.A_e;
smo.eig_Q = eig((Q + Q')/2);
smo.F = smo.E_s' * smo.Plyap;          % C = I3
smo.k_sl = smo.lf + lam * smo.rho / smo.eps;
smo.kh = smo.k_sl * smo.h;
smo.bias_rel = smo.lf * smo.eps / (lam * smo.rho);
end
