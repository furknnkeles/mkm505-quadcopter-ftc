function ekf = ftc_ekf_design(P)
%FTC_EKF_DESIGN  Coklu EKF bankasi (ftc_type = 2) sayisal parametreleri.
%   Durum x = [z; zdot; th], th = 1/m (rastgele yuruyus -> kutle uyusmazligi)
%   ym = [z_baro; z_radar; z_gps; zdot] = H*x + v ;  filtre j: y_j = S_j*ym
%     EKF1 = radar+GPS+zdot (baro HARIC, sanal sensor)
%     EKF2 = baro+GPS+zdot  (radar haric)
%     EKF3 = baro+radar+zdot(GPS haric, saglikli durumda varsayilan)
%   Python ikizi: sim/py/ftc_ekf.py (design) ile birebir ayni.
Ts = P.Ts;
ekf.nf = 3;                         % filtre sayisi
ekf.nm = 3;                         % filtre basina olcum sayisi
S = zeros(3,4,3);
S(:,:,1) = [0 1 0 0; 0 0 1 0; 0 0 0 1];    % EKF1: radar, gps, zdot
S(:,:,2) = [1 0 0 0; 0 0 1 0; 0 0 0 1];    % EKF2: baro, gps, zdot
S(:,:,3) = [1 0 0 0; 0 1 0 0; 0 0 0 1];    % EKF3: baro, radar, zdot
ekf.S = S;
ekf.H = [1 0 0; 1 0 0; 1 0 0; 0 1 0];      % ym = H*x
R = zeros(3,3,3);
for j = 1:3
    R(:,:,j) = S(:,:,j) * P.alt.R * S(:,:,j)';
end
ekf.R = R;
% surec gurultusu: modellenmemis ivme (aci gurultusu, RK4/ZOH farki, doyum)
sig_a = 0.3;                                % [m/s^2]
G = [Ts^2/2; Ts; 0];
ekf.Q  = (G*G') * sig_a^2 + diag([1e-8, 0, (2e-3)^2 * Ts]);
ekf.th0 = 1 / P.m_nom;
ekf.P0 = diag([0.05^2, 0.05^2, (0.25/P.m_nom)^2]);
ekf.W        = 25;          % yenilik penceresi [ornek] = 0.25 s
ekf.J_th     = 2.5;         % mevcut filtreden ayrilmak icin mutlak esik
ekf.kappa    = 0.5;         % histerezis: J_yeni < kappa*J_mevcut
ekf.N_dwell  = 3;           % aday kosulunun kesintisiz suresi [ornek]
ekf.N_min    = 50;          % iki gecis arasi min. bekleme [ornek]
ekf.N_arm    = 50;          % baslangicta karar yok [ornek]
ekf.j_def    = 3;           % varsayilan filtre (baro+radar)
ekf.J_ok     = 1.6;         % varsayilana donus esigi
ekf.N_back   = 200;         % varsayilana donus icin bekleme [ornek]
ekf.N_reinit = 100;         % yalitim boyunca EKF2/3'u EKF1'den yeniden baslatma periyodu
ekf.alpha_f  = Ts / 0.2;    % f_hat alcak geciren (tau = 0.2 s)
end
