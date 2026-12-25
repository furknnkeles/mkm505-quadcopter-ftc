function T = run_all(engine)
%RUN_ALL  Tum senaryo x konfigurasyon kosularini yapar, olcut tablosunu kaydeder.
%   T = run_all('simulink')  (varsayilan)  quad_ftc.slx ile
%   T = run_all('loop')      saf MATLAB dongusu (sim_loop.m) ile -- capraz dogrulama
%   Cikti: results/metrics_<engine>.csv, results/runs_<engine>.mat (grafikler icin)
if nargin < 1, engine = 'simulink'; end
here = fileparts(mfilename('fullpath'));
addpath(here, fullfile(here, 'blocks'));
resdir = fullfile(here, '..', 'results'); if ~exist(resdir, 'dir'), mkdir(resdir); end
if strcmp(engine, 'simulink') && ~exist(fullfile(here, 'quad_ftc.slx'), 'file')
    build_model();
end

S = scenario_list();
if strcmp(engine, 'simulink')
    % Ilk derleme/JIT suresinin wall_time olcumunu bozmamasi icin isinma kosusu
    sim_simulink(params_ftc(S(1).cfg));
end
rows = {}; runs = struct('name', {}, 'cfg', {}, 'out', {});
base_man = cell(2, 4);   % S0_man referans yorungeleri (ctrl, ftc+1)
for i = 1:numel(S)
    P = params_ftc(S(i).cfg);
    if strcmp(engine, 'simulink'), o = sim_simulink(P); else, o = sim_loop(P); end
    if strcmp(S(i).name, 'S0_man')
        base_man{P.ctrl_type, P.ftc_type + 1} = o;
    end
    o_base = [];
    if strcmp(S(i).name, 'S4_man')
        o_base = base_man{P.ctrl_type, P.ftc_type + 1};
    end
    M = compute_metrics(o, 0.05, o_base);
    fprintf('[%3d/%3d] %-10s ctrl=%d ftc=%d  rmse_post=%.4f t_d=%.3f fhat_err=%.4f FA=%d\n', ...
        i, numel(S), S(i).name, P.ctrl_type, P.ftc_type, M.rmse_post, M.t_detect, M.fhat_err, M.false_alarms);
    rows(end+1, :) = {S(i).name, P.ctrl_type, P.ftc_type, P.fault_type, P.fault_mag, P.ramp_rate, ...
        P.noise_scale, P.mass_scale, P.seed, P.ref_type, M.rmse_all, M.rmse_post, M.emax_post, ...
        M.t_detect, M.false_alarms, M.t_recover, M.fhat_err, M.J_u, M.wall_time, M.false_alarm_dur}; %#ok<AGROW>
    if S(i).keep, runs(end+1) = struct('name', S(i).name, 'cfg', S(i).cfg, 'out', o); end %#ok<AGROW>
end
T = cell2table(rows, 'VariableNames', {'scenario', 'ctrl', 'ftc', 'fault_type', 'fault_mag', ...
    'ramp_rate', 'noise_scale', 'mass_scale', 'seed', 'ref_type', 'rmse_all', 'rmse_post', ...
    'emax_post', 't_detect', 'false_alarms', 't_recover', 'fhat_err', 'J_u', 'wall_time', 'false_alarm_dur'});
writetable(T, fullfile(resdir, ['metrics_' engine '.csv']));
save(fullfile(resdir, ['runs_' engine '.mat']), 'runs', '-v7.3');
fprintf('Kaydedildi: %s\n', fullfile(resdir, ['metrics_' engine '.csv']));
end

% =========================================================================
function S = scenario_list()
%SCENARIO_LIST  PLAN.md Bolum 4 ile ayni senaryolar (sim/py/run_all.py ile ortak).
S = struct('name', {}, 'cfg', {}, 'keep', {});
ctrls = [1 2]; ftcs = [1 2 3];
for c = ctrls
    for f = [0 ftcs]
        S(end+1) = mk('S0', struct('ctrl_type', c, 'ftc_type', f, 'fault_type', 0), true); %#ok<AGROW>
        S(end+1) = mk('S0_man', struct('ctrl_type', c, 'ftc_type', f, 'fault_type', 0, 'ref_type', 1), false); %#ok<AGROW>
    end
    S(end+1) = mk('S1', struct('ctrl_type', c, 'ftc_type', 0, 'fault_type', 1), true); %#ok<AGROW>
    S(end+1) = mk('S1_ramp', struct('ctrl_type', c, 'ftc_type', 0, 'fault_type', 2), true); %#ok<AGROW>
    for f = ftcs
        S(end+1) = mk('S2', struct('ctrl_type', c, 'ftc_type', f, 'fault_type', 1), true); %#ok<AGROW>
        for a = [-0.3 -0.5 -2]
            S(end+1) = mk('S3a_mag', struct('ctrl_type', c, 'ftc_type', f, 'fault_type', 1, 'fault_mag', a), false); %#ok<AGROW>
        end
        S(end+1) = mk('S3b_ramp', struct('ctrl_type', c, 'ftc_type', f, 'fault_type', 2), true); %#ok<AGROW>
        S(end+1) = mk('S3c_noise2', struct('ctrl_type', c, 'ftc_type', f, 'fault_type', 1, 'noise_scale', 2), false); %#ok<AGROW>
        S(end+1) = mk('S3d_mass', struct('ctrl_type', c, 'ftc_type', f, 'fault_type', 1, 'mass_scale', 1.1), false); %#ok<AGROW>
        S(end+1) = mk('S3d_mass0', struct('ctrl_type', c, 'ftc_type', f, 'fault_type', 0, 'mass_scale', 1.1), false); %#ok<AGROW>
        S(end+1) = mk('S4_man', struct('ctrl_type', c, 'ftc_type', f, 'fault_type', 1, 'ref_type', 1), false); %#ok<AGROW>
        for sd = 2:5
            S(end+1) = mk('S3e_seed', struct('ctrl_type', c, 'ftc_type', f, 'fault_type', 1, 'seed', sd), false); %#ok<AGROW>
        end
    end
    S(end+1) = mk('S3d_mass', struct('ctrl_type', c, 'ftc_type', 0, 'fault_type', 1, 'mass_scale', 1.1), false); %#ok<AGROW>
    S(end+1) = mk('S3d_mass0', struct('ctrl_type', c, 'ftc_type', 0, 'fault_type', 0, 'mass_scale', 1.1), false); %#ok<AGROW>
end
end

function s = mk(name, cfg, keep)
s = struct('name', name, 'cfg', cfg, 'keep', keep);
end
