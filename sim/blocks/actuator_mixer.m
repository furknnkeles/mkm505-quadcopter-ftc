function [U_app, F] = actuator_mixer(U_cmd, P)
%ACTUATOR_MIXER  Komut -> motor kuvvetleri -> [0, F_max] doyumu -> uygulanan U.
F = P.M_mix_inv * U_cmd(:);
F = min(max(F, 0), P.F_max);
U_app = P.M_mix * F;
end
