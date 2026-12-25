function M = compute_metrics(o, band, o_base)
%COMPUTE_METRICS  Performans olcutleri (sim/py/core.py metrics() ile ayni tanimlar).
%   Hata gercek irtifa uzerinden: e_z = z_ref - z.
%   o_base verilirse (ornegin S4_man icin S0_man), hata arizasiz referans
%   yorungesine gore hesaplanir: e_z = o_base.X(:,3) - o.X(:,3).
if nargin < 2 || isempty(band), band = 0.05; end
if nargin < 3, o_base = []; end
P = o.P; t = o.t(:); Ts = P.Ts;
if ~isempty(o_base)
    ez = o_base.X(:,3) - o.X(:,3);
else
    ez = o.ref(:,3) - o.X(:,3);
end
if P.fault_type ~= 0, tf = P.t_fault; else, tf = inf; end
post = t >= min(tf, t(end)); pre = t < tf;
M.rmse_all = sqrt(mean(ez.^2));
if isfinite(tf)
    M.rmse_post = sqrt(mean(ez(post).^2)); M.emax_post = max(abs(ez(post)));
else
    M.rmse_post = NaN; M.emax_post = max(abs(ez));
end
al = o.alarm(:) > 0.5;
a_pre = al & pre;
M.false_alarms = sum(diff([0; a_pre]) == 1);
M.false_alarm_dur = sum(a_pre) * Ts;
idx = find(al & t >= tf, 1);
if isfinite(tf) && ~isempty(idx), M.t_detect = t(idx) - tf; else, M.t_detect = NaN; end
if isfinite(tf)
    bad = find(abs(ez) >= band & post);
    if isempty(bad), M.t_recover = 0;
    elseif bad(end) >= numel(t) - round(1/Ts), M.t_recover = NaN;
    else, M.t_recover = t(bad(end)+1) - tf;
    end
else
    M.t_recover = NaN;
end
last = t >= t(end) - 5;
M.fhat_err = mean(abs(o.ftrue(last) - o.fhat(last)));
u0 = P.trim(:)';
% M_mix ve F_i in [0, F_max] icin gercek fiziksel maks. degerler:
%   U1_max = 4*F_max, U2_max = F_max, U3_max = F_max, U4_max = 2*c_yaw*F_max
umax = [4*P.F_max, P.F_max, P.F_max, 2*P.c_yaw*P.F_max];
M.J_u = Ts * sum(sum(((o.Uapp - u0) ./ umax).^2));
M.wall_time = o.wall_time;
end
