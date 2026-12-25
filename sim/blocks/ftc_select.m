function [y_corr, f_hat, alarm, info] = ftc_select(y_main, y_aux, dU_prev, reset, P)
%FTC_SELECT  Aktif FTC yontemini secer (P.ftc_type) ve ortak ciktilari uretir.
%   y_main(12), y_aux(2) : ham olcumler
%   dU_prev(4)           : bir onceki adimin kontrol sapmasi (Unit Delay)
%   reset                : 1 -> modul ic durumlarini sifirla (t = 0)
%   y_corr(12)  : kontrolcuye giden olcum (yalnizca z kanali degisebilir)
%   f_hat       : barometre bias kestirimi (z_corr = z_baro - f_hat)
%   alarm       : 1 = barometre arizasi tespit/yalitildi
%   info(4)     : yonteme ozel tani sinyalleri
y_corr = y_main(:);
f_hat = 0; alarm = 0; info = zeros(4,1);
switch P.ftc_type
    case 1
        [y_corr, f_hat, alarm, info] = ftc_parity(y_main, y_aux, dU_prev, reset, P);
    case 2
        [y_corr, f_hat, alarm, info] = ftc_ekf(y_main, y_aux, dU_prev, reset, P);
    case 3
        [y_corr, f_hat, alarm, info] = ftc_smo(y_main, y_aux, dU_prev, reset, P);
end
end
