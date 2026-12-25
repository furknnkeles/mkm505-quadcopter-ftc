function out = sim_loop(P)
%SIM_LOOP  Simulink modeliyle ayni adim sirasini izleyen saf MATLAB simulasyonu.
%   Simulink modeli (quad_ftc.slx) ile capraz dogrulama ve hizli toplu kosu icin.
%   Adim k (t = k*Ts): olcum -> FTC (dU_{k-1}) -> kontrolcu -> mikser -> RK4.
addpath(fullfile(fileparts(mfilename('fullpath')), 'blocks'));
clear ftc_parity ftc_ekf ftc_smo pid_cascade   % persistent durumlari sifirla
Ts = P.Ts; N = round(P.T_end/Ts) + 1;
rng(P.seed, 'twister');
X = P.X0; dU_prev = zeros(4,1);
out.t = (0:N-1)'*Ts;
out.X = zeros(N,12); out.ref = zeros(N,12); out.y = zeros(N,12); out.yaux = zeros(N,2);
out.ycorr = zeros(N,12); out.fhat = zeros(N,1); out.alarm = zeros(N,1);
out.info = zeros(N,4); out.U = zeros(N,4); out.Uapp = zeros(N,4); out.ftrue = zeros(N,1);
tic;
for k = 1:N
    t = out.t(k);
    n14 = randn(14,1);
    [y, yaux, ftrue] = sensors(X, n14, t, P);
    [ycorr, fhat, alarm, info] = ftc_select(y, yaux, dU_prev, double(k == 1), P);
    ref = reference_gen(t, P);
    [U, dU] = controller(ref, ycorr, P);
    Uapp = actuator_mixer(U, P);
    out.X(k,:) = X'; out.ref(k,:) = ref'; out.y(k,:) = y'; out.yaux(k,:) = yaux';
    out.ycorr(k,:) = ycorr'; out.fhat(k) = fhat; out.alarm(k) = alarm; out.info(k,:) = info';
    out.U(k,:) = U'; out.Uapp(k,:) = Uapp'; out.ftrue(k) = ftrue;
    % RK4 (Simulink ode4, sabit adim Ts, ZOH giris)
    k1 = plant_dynamics(X, Uapp, P);
    k2 = plant_dynamics(X + Ts/2*k1, Uapp, P);
    k3 = plant_dynamics(X + Ts/2*k2, Uapp, P);
    k4 = plant_dynamics(X + Ts*k3, Uapp, P);
    X = X + Ts/6*(k1 + 2*k2 + 2*k3 + k4);
    dU_prev = Uapp - P.trim;
end
out.wall_time = toc;
out.P = P;
end
