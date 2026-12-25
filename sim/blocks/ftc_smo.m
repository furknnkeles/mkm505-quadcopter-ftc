function [y_corr, f_hat, alarm, info] = ftc_smo(y_main, y_aux, dU_prev, reset, P)
%FTC_SMO  Kayan kipli gozleyici ile barometre arizasi yeniden olusturma (ftc_type = 3).
%   Tasarim: ftc_smo_design.m.  Python ikizi: sim/py/ftc_smo.py (ayni matematik).
%   y_corr : alarm varken y_corr(3) = y_main(3) - f_hat, yoksa y_corr = y_main
%   f_hat  : alarm varken f_raw, yoksa 0  (z_corr = z_b - f_hat kurali korunur)
%   info   : [nu; e_f; z_hat; f_raw]  (f_raw her zaman ham yeniden olusturma)
persistent xh zf fr al con coff c_prev
s = P.smo;
zb = y_main(3); zr = y_aux(1); vm = y_main(6);
c_now = cos(y_main(7)) * cos(y_main(8));
if isempty(xh)            % codegen: persistent once tanimlanir
    zf = 0; xh = zeros(3,1); fr = 0; al = 0; con = 0; coff = 0; c_prev = c_now;
    reset = 1;
end
if reset > 0.5
    zf = zb;
    xh = [zr; vm; zb];
    fr = 0;
    al = 0; con = 0; coff = 0;
    c_prev = c_now;
end
a = (P.trim(1) + dU_prev(1)) * c_prev / P.m_nom - P.g;
c_prev = c_now;
lam = s.lam_f; h = s.h;
nu = 0; ef = 0;
for i = 1:s.nsub
    e = [zr; vm; zf] - xh;
    ef = e(3);
    nu = s.rho * min(1, max(-1, ef / s.eps));
    dxh = s.A_s * xh + s.B_s * a + s.L * e + s.E_s * nu;
    dzf = -lam * zf + lam * zb;
    dfr = (nu - fr) / s.tau_f;
    xh = xh + h * dxh;
    zf = zf + h * dzf;
    fr = fr + h * dfr;
end
% alarm + histerezis
if al == 0
    if abs(fr) > s.gam, con = con + 1; else, con = 0; end
    if con >= s.N, al = 1; coff = 0; end
else
    if abs(fr) < s.gam_off, coff = coff + 1; else, coff = 0; end
    if coff >= s.N_off, al = 0; con = 0; end
end
y_corr = y_main(:);
f_hat = 0;
if al == 1
    f_hat = fr;
    y_corr(3) = y_main(3) - f_hat;
end
alarm = al;
info = [nu; ef; xh(1); fr];
end
