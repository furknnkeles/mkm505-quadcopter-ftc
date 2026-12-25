function P = params_ftc(cfg)
%PARAMS_FTC  Tum simulasyon parametreleri tek bir yapida (P).
%   P = params_ftc()      varsayilan: LQR, FTC yok, -1 m basamak bias t=15 s
%   P = params_ftc(cfg)   cfg alanlari varsayilanlarin uzerine yazar, ornek:
%       cfg.ctrl_type  = 1 (LQR) | 2 (PID)
%       cfg.ftc_type   = 0 (yok) | 1 (Parite+RLS) | 2 (Coklu EKF) | 3 (SMO)
%       cfg.fault_type = 0 (yok) | 1 (basamak bias) | 2 (rampa/drift)
%       cfg.fault_mag  = basamak genligi [m]      cfg.ramp_rate = egim [m/s]
%       cfg.t_fault    = ariza ani [s]            cfg.noise_scale = gurultu carpani
%       cfg.mass_scale = gercek kutle / nominal kutle (model uyusmazligi)
%       cfg.seed       = gurultu tohumu           cfg.T_end = simulasyon suresi [s]
%       cfg.ref_type   = 0 (5 m hover) | 1 (hover + t=22 s'de 6 m'ye cikis)
%
%   Isaret kurali: z_baro = z + f + n,  z_corr = z_baro - f_hat  (f_hat ~ f).

if nargin < 1, cfg = struct(); end

%% Senaryo / konfigurasyon
P.ctrl_type   = 1;
P.ftc_type    = 0;
P.fault_type  = 1;
P.fault_mag   = -1.0;
P.ramp_rate   = -0.1;
P.t_fault     = 15;
P.noise_scale = 1.0;
P.mass_scale  = 1.0;
P.seed        = 1;
P.T_end       = 30;
P.ref_type    = 0;
P.z0          = 5;       % baslangic ve hover irtifasi [m]

fn = fieldnames(cfg);
for i = 1:numel(fn), P.(fn{i}) = cfg.(fn{i}); end

%% Fiziksel parametreler (AscTec Hummingbird)
P.m_nom = 0.480;  P.m_true = P.m_nom * P.mass_scale;
P.l   = 0.17;
P.Ixx = 5.6e-3;  P.Iyy = 5.6e-3;  P.Izz = 8.1e-3;
P.g   = 9.81;
P.Ts  = 0.01;
P.trim = [P.m_nom*P.g; 0; 0; 0];   % kontrolcunun bildigi trim (nominal kutle)

%% Aktuator (motor) modeli: arti (+) dizilim, motor kuvveti doyumu
P.c_yaw = 0.016;                     % k_m / k_f [m]
P.F_max = 2.5 * P.m_nom * P.g / 4;   % itki/agirlik = 2.5  ->  ~2.94 N / motor
% U = M * F ,  U = [U1; U2; U3; U4], dinamikte U2,U3 kuvvet farki (l ile carpilir)
P.M_mix = [ 1     1      1      1;
            0     1      0     -1;
           -1     0      1      0;
           P.c_yaw -P.c_yaw P.c_yaw -P.c_yaw];
P.M_mix_inv = inv(P.M_mix);

%% Dogrusal hover modeli (eski startup_script ile ayni)
A = zeros(12); A(1:3,4:6) = eye(3); A(7:9,10:12) = eye(3);
A(4,8) = P.g; A(5,7) = -P.g;
B = zeros(12,4);
B(6,1) = 1/P.m_nom; B(10,2) = P.l/P.Ixx; B(11,3) = P.l/P.Iyy; B(12,4) = 1/P.Izz;
P.A = A; P.B = B;

%% LQR (kaskat; eski tasarimla ayni agirliklar)
Ts = P.Ts;
A_out = [eye(3), eye(3)*Ts; zeros(3), eye(3)];
B_out = [0.5*Ts^2*eye(3); Ts*eye(3)];
P.K_outer = dlqr_local(A_out, B_out, diag([10 10 10 15 15 2]), 0.1*eye(3));
Ad = expm(A*Ts);                                    % ZOH ayriklastirma
Bd = integral_expm(A, B, Ts);
P.K_inner = dlqr_local(Ad(7:12,7:12), Bd(7:12,2:4), diag([50 50 50 1 1 1]), eye(3));
P.max_angle = 0.26;                                 % [rad] ~15 derece

%% PID (kaskat) -- kazanclar sim/py/test_pid.py ile secildi (LQR ile benzer bant genisligi)
%  Dis dongu (ideal ic dongu): s^3 + Kd s^2 + Kp s + Ki
%    z  : kutuplar ~ -4.34, -2.47, -0.19   (LQR z: -3.09 +- 0.39j)
%    x,y: kutuplar ~ -3.01, -0.97, -0.017  (LQR x,y: -11.4, -0.82)
%  Ic dongu (b = l/I veya 1/Izz): s^3 + b Kd s^2 + b Kp s + b Ki
%    phi,theta: ~ -24.6, -7.3, -0.08       (LQR: -24.2, -7.4)
%    psi      : ~ -66.9, -7.0, -0.08       (LQR: -66.2, -7.1)
P.pid.Kp_pos = [3.0; 3.0; 12.0];   P.pid.Ki_pos = [0.05; 0.05; 2.0];
P.pid.Kd_pos = [4.0; 4.0; 7.0];    P.pid.Kaw_pos = [0.1; 0.1; 0.7];
P.pid.wf_pos = 30;                                   % turev filtresi [rad/s]
P.pid.a_lim  = [2.55; 2.55; 6.0];                    % ivme komutu siniri [m/s^2] (xy = g*max_angle)
P.pid.Kp_att = [6.0; 6.0; 3.8];    P.pid.Ki_att = [0.5; 0.5; 0.3];
P.pid.Kd_att = [1.05; 1.05; 0.6];  P.pid.Kaw_att = [0.2; 0.2; 0.2];
P.pid.wf_att = 50;
P.pid.tau_lim = [1.5; 1.5; 0.05];                    % [N] (U2,U3) ve [Nm] (U4)
%  Anti-windup (back-calculation) kazanci Kaw = 1/Tt [1/s]; baslangic Tt ~ sqrt(Ti*Td)
%  (Kaw ~ sqrt(Ki/Kd)), sonra 1 m ve buyuk basamak testleriyle secildi (test_pid.py).

%% Sensorler: y_main = 12 durum olcumu (z kanali = barometre), y_aux = [z_radar; z_gps]
sig_main = [0.01 0.01 0.03 ...      % x, y [m], z_baro [m]
            0.01 0.01 0.01 ...      % vx, vy, vz [m/s]
            1e-3 1e-3 1e-3 ...      % phi, theta, psi [rad]
            1e-3 1e-3 1e-3];        % acisal hizlar [rad/s]
sig_aux  = [0.02 0.10];             % radar, GPS [m]
P.sig_main = P.noise_scale * sig_main(:);
P.sig_aux  = P.noise_scale * sig_aux(:);
P.noise_seeds = 100*P.seed + (1:14);

%% Irtifa alt sistemi (FTC modullerinin ortak modeli)
%  x_alt = [z; zdot],  a = U1*cos(phi)*cos(theta)/m_nom - g
%  Nominal gurultu kovaryansi kullanilir (noise_scale uygulanmaz) ki
%  S3c_noise2 senaryosu gercek bir dayaniklilik testi olsun.
P.alt.Ad = [1 Ts; 0 1];
P.alt.Bd = [Ts^2/2; Ts];
P.alt.C  = [1 0; 1 0; 1 0; 0 1];     % [z_baro; z_radar; z_gps; zdot]
P.alt.R  = diag([sig_main(3) sig_aux(1) sig_aux(2) sig_main(6)].^2);

%% FTC ayarlari (moduller kendi alanlarini doldurur)
P.par = ftc_parity_design(P);     % Parite + RLS
P.ekf = ftc_ekf_design(P);        % Coklu EKF
P.smo = ftc_smo_design(P);        % SMO

%% Baslangic durumu
P.X0 = zeros(12,1); P.X0(3) = P.z0;
end

% -------------------------------------------------------------------------
function K = dlqr_local(A, B, Q, R)
% Ayrik Riccati denkleminin iteratif cozumu (Control Toolbox gerektirmez)
S = Q;
for it = 1:20000
    K = (R + B'*S*B) \ (B'*S*A);
    Sn = A'*S*A - A'*S*B*K + Q;
    if norm(Sn - S, 'fro') < 1e-10*max(1, norm(S,'fro')), S = Sn; break; end
    S = Sn;
end
K = (R + B'*S*B) \ (B'*S*A);
end

function Bd = integral_expm(A, B, Ts)
n = size(A,1); m = size(B,2);
M = expm([A B; zeros(m, n+m)]*Ts);
Bd = M(1:n, n+1:n+m);
end
