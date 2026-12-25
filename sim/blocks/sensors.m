function [y_main, y_aux, f_true] = sensors(X, n14, t, P)
%SENSORS  Olcum modeli + ariza enjeksiyonu.
%   n14  : 14x1 birim varyansli gurultu (Simulink'te Random Number bloklari)
%   y_main(12): durum olcumleri; y_main(3) = barometre = z + f + n_b
%   y_aux(2)  : [z_radar; z_gps]
f_true = fault_signal(t, P);
y_main = X(:) + P.sig_main .* n14(1:12);
y_main(3) = y_main(3) + f_true;
y_aux = [X(3); X(3)] + P.sig_aux .* n14(13:14);
end

function f = fault_signal(t, P)
f = 0;
if t >= P.t_fault
    if P.fault_type == 1
        f = P.fault_mag;
    elseif P.fault_type == 2
        f = P.ramp_rate * (t - P.t_fault);
    end
end
end
