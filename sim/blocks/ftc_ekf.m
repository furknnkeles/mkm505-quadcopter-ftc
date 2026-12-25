function [y_corr, f_hat, alarm, info] = ftc_ekf(y_main, y_aux, dU_prev, reset, P)
%FTC_EKF  Coklu EKF bankasi + sanal irtifa sensoru (ftc_type = 2).
%   3 paralel EKF, her biri bir irtifa sensorunu disarida birakir (bkz. ftc_ekf_design).
%   Surec:  a = U1*cos(phi)*cos(theta)*th - g,  th = 1/m (durum)
%           z+ = z + Ts*zd + Ts^2/2*a,  zd+ = zd + Ts*a,  th+ = th
%   J_j = (1/(m_j*W)) * sum_{pencere} r'*S^-1*r  (normalize yenilik)
%   Secim: J_mevcut > J_th ve J_aday < kappa*J_mevcut, N_dwell ornek boyunca ve
%   son gecisten beri >= N_min ornek -> gecis. Varsayilan filtreye donus:
%   J_def < J_ok, N_back ornek boyunca.
%   j* = 1 (baro haric filtre) -> alarm = 1, f_hat = LPF(z_b - z_hat_1)
%   Tum durumlarda y_corr(3) = z_hat_{j*} (sanal irtifa sensoru).
%   info = [J_1; J_2; J_3; j*]
%   MATLAB Function blogu uyumlu (persistent, sabit boyut). Python ikizi: sim/py/ftc_ekf.py
persistent x Pc buf k jsel cnt cnt_back since ninit fh first c_prev
e = P.ekf;
MAX_W = 100;
W = min(max(1, round(e.W)), MAX_W);
if isempty(x) || reset > 0.5
    x = zeros(3,3); Pc = zeros(3,3,3); buf = zeros(3,MAX_W);
    k = 0; jsel = e.j_def; cnt = 0; cnt_back = 0; since = 0; ninit = 0;
    fh = 0; first = true; c_prev = 1.0;
end
Ts = P.Ts; g = P.g;
y_main = y_main(:);
ym = [y_main(3); y_aux(1); y_aux(2); y_main(6)];
U1 = P.trim(1) + dU_prev(1);
c_now = cos(y_main(7)) * cos(y_main(8));
if first
    c_prev = c_now;
    % Her filtre yalnizca kendi kullandigi sensorlerden baslatilir
    x(:,1) = [y_aux(1); y_main(6); e.th0];                  % EKF1: baro haric (radar)
    x(:,2) = [y_main(3); y_main(6); e.th0];                 % EKF2: radar haric (baro)
    x(:,3) = [0.5*(y_main(3) + y_aux(1)); y_main(6); e.th0];% EKF3: GPS haric (baro+radar)
    for j = 1:3
        Pc(:,:,j) = e.P0;
    end
end
c = c_prev;
F = [1 Ts Ts^2/2*U1*c; 0 1 Ts*U1*c; 0 0 1];
wi = mod(k, W) + 1;
for j = 1:3
    xj = x(:,j);
    Pj = Pc(:,:,j);
    if ~first
        a = U1*c*xj(3) - g;
        xj = [xj(1) + Ts*xj(2) + Ts^2/2*a; xj(2) + Ts*a; xj(3)];
        Pj = F*Pj*F' + e.Q;
    end
    Sel = e.S(:,:,j);
    Hj = Sel * e.H;
    Rj = e.R(:,:,j);
    r = Sel*ym - Hj*xj;
    Sj = Hj*Pj*Hj' + Rj;
    Sinv = inv(Sj);
    K = Pj*Hj'*Sinv;
    xj = xj + K*r;
    IKH = eye(3) - K*Hj;
    Pj = IKH*Pj*IKH' + K*Rj*K';          % Joseph formu
    x(:,j) = xj;
    Pc(:,:,j) = Pj;
    buf(j,wi) = r'*Sinv*r;
end
first = false;
c_prev = c_now;
k = k + 1;
nw = min(k, W);
J = zeros(3,1);
for ii = 1:nw
    J = J + buf(:,ii);
end
J = J / (e.nm * nw);

% ---------------- karar mantigi (histerezis + bekleme)
since = since + 1;
jc = jsel;
[~, cand] = min(J);
if k > e.N_arm
    if cand ~= jc && J(jc) > e.J_th && J(cand) < e.kappa*J(jc)
        cnt = cnt + 1;
    else
        cnt = 0;
    end
    jd = e.j_def;
    if jc ~= jd && J(jd) < e.J_ok
        cnt_back = cnt_back + 1;
    else
        cnt_back = 0;
    end
    if cnt >= e.N_dwell && since >= e.N_min
        jsel = cand; cnt = 0; cnt_back = 0; since = 0; ninit = 0;
    elseif cnt_back >= e.N_back && since >= e.N_min
        jsel = e.j_def; cnt = 0; cnt_back = 0; since = 0;
    end
end

y_corr = y_main;
y_corr(3) = x(1, jsel);
if jsel == 1
    alarm = 1;
    % baro yalitildi: EKF2/3 bozuk -> EKF1'den periyodik yeniden baslat
    if ninit == 0
        for j = 2:3
            x(:,j) = x(:,1);
            Pc(:,:,j) = Pc(:,:,1);
        end
        ninit = e.N_reinit;
    end
    ninit = ninit - 1;
    raw = y_main(3) - x(1,1);
    if since == 0
        fh = raw;
    else
        fh = fh + e.alpha_f*(raw - fh);
    end
    f_hat = fh;
else
    alarm = 0;
    fh = 0;
    f_hat = 0;
end
info = [J(1); J(2); J(3); jsel];
end
