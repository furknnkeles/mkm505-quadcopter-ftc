function [y_corr, f_hat, alarm, info] = ftc_parity(y_main, y_aux, dU_prev, reset, P)
%FTC_PARITY  Parite uzayi artiklari + tablo ile yalitim + RLS bias kestirimi (ftc_type = 1).
%   MATLAB Function blogu uyumlu (sabit boyut, persistent, evalin yok). Tasarim: P.par
%   (ftc_parity_design.m). Python ikizi: sim/py/ftc_parity.py.
%   - Artiklar HAM olcumlerden hesaplanir (duzeltilmis olcum geri beslenmez).
%   - Ilk s+1 ornekte pencere dolmadigi icin artik = 0, bayrak/alarm/RLS guncellemesi yok.
%   - Kanal bazli bayrak F_i: |r_i| > gamma_i n_on ardisik ornek -> 1;
%                              |r_i| < gamma_off_i n_off ardisik ornek -> 0 (histerezis).
%   - alarm (baro yalitildi): giris F_br & F_bg & ~F_rg ; tutma alarm & F_br & ~F_rg.
%   - RLS: [r_br; r_bg] = phi*f + e, Cov(e) = Rrls, unutma lam; alarm yukselen kenarinda P sifirlanir.
%   - f_hat = RLS kestirimi YALNIZCA alarm = 1 iken, aksi halde 0.  y_corr(3) = y_main(3) - f_hat.
%   info = [r_br; r_bg; r_rg; theta_rls (ham RLS kestirimi, her zaman)]
par = P.par;
persistent Ybuf Ubuf nfill cnt_on cnt_off F theta Prls alarm_prev c_prev
c_now = cos(y_main(7)) * cos(y_main(8));
if isempty(Ybuf) || reset > 0.5
    Ybuf = zeros(par.p, par.L);     % sutun j: zaman k-s+j-1
    Ubuf = zeros(par.s, 1);         % [a_{k-s}; ...; a_{k-1}]
    nfill = 0;
    cnt_on = zeros(3,1); cnt_off = zeros(3,1); F = zeros(3,1);
    theta = 0; Prls = par.p0; alarm_prev = 0; c_prev = c_now;
end

% bilinen giris: bir onceki adimda uygulanan ivme a_{k-1}
a_prev = (P.trim(1) + dU_prev(1)) * c_prev / P.m_nom - P.g;
c_prev = c_now;
Ybuf(:, 1:end-1) = Ybuf(:, 2:end);
Ybuf(:, end) = [y_main(3); y_aux(1); y_aux(2); y_main(6)];
Ubuf(1:end-1) = Ubuf(2:end);
Ubuf(end) = a_prev;
if nfill < par.L
    nfill = nfill + 1;
end
buf_full = nfill >= par.L;

r = zeros(3,1);
if buf_full
    r = par.W * Ybuf(:) - par.WHu * Ubuf;
    for i = 1:3
        if abs(r(i)) > par.gamma(i)
            cnt_on(i) = cnt_on(i) + 1;
        else
            cnt_on(i) = 0;
        end
        if abs(r(i)) < par.gamma_off(i)
            cnt_off(i) = cnt_off(i) + 1;
        else
            cnt_off(i) = 0;
        end
        if F(i) == 0 && cnt_on(i) >= par.n_on
            F(i) = 1;
        elseif F(i) == 1 && cnt_off(i) >= par.n_off
            F(i) = 0;
        end
    end
end

a_set  = F(1) == 1 && F(2) == 1 && F(3) == 0;
a_keep = alarm_prev == 1 && F(1) == 1 && F(3) == 0;
alarm = double(a_set || a_keep);

if buf_full
    if alarm == 1 && alarm_prev == 0 && par.rls_reset > 0.5
        Prls = par.p0;
    end
    phi = par.phi;
    z = r(1:2);
    S = par.lam * par.Rrls + Prls * (phi * phi');
    K = Prls * (S \ phi);
    theta = theta + K' * (z - phi * theta);
    Prls = (Prls - (K' * phi) * Prls) / par.lam;
end
alarm_prev = alarm;

y_corr = y_main(:);
f_hat = 0;
if alarm > 0.5
    f_hat = theta;
    y_corr(3) = y_main(3) - f_hat;
end
info = [r; theta];
end
