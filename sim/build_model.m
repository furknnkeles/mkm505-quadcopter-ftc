function build_model(mdl)
%BUILD_MODEL  quad_ftc.slx Simulink modelini koddan kurar (alt sistemler + Goto/From).
%   Blok kodlari sim/blocks/*.m dosyalarindan MATLAB Function bloklarina gomulur;
%   tek kaynak bu .m dosyalaridir (Simulink ve sim_loop.m ayni kodu calistirir).
%
%   Ust seviye (adim k, t = k*Ts), sinyaller Goto/From etiketleriyle tasinir:
%     [Reference]   t                      -> ref
%     [Sensors]     X, t                   -> y_main, y_aux, f_true   (gurultu + ariza)
%     [FTC]         y_main, y_aux, U_app   -> y_corr, f_hat, alarm, info
%     [Controller]  ref, y_corr            -> U, dU
%     [Quadrotor]   U                      -> X, U_app                (mikser + dinamik)
%     [Logging & Scopes]  tum etiketler    -> To Workspace + Scope
%   Secilmeyen FTC ve Controller dallari Switch Case Action Subsystem ile
%   calistirilmaz (gercek hesaplama yuku olcumu).
%   Kosu: P yapisi base workspace'te olmali (run_all.m / Simulink.SimulationInput).
%   Kullanim:  P = params_ftc(); build_model();  out = sim('quad_ftc');

if nargin < 1, mdl = 'quad_ftc'; end
here = fileparts(mfilename('fullpath'));
addpath(fullfile(here, 'blocks'));

if bdIsLoaded(mdl), close_system(mdl, 0); end
if exist(fullfile(here, [mdl '.slx']), 'file'), delete(fullfile(here, [mdl '.slx'])); end
new_system(mdl); load_system(mdl);
set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'ode4', 'FixedStep', 'P.Ts', ...
    'StopTime', 'P.T_end', 'SaveOutput', 'off', 'SaveTime', 'off', ...
    'SignalLogging', 'off', 'ReturnWorkspaceOutputs', 'on');

C.ref  = '[0.85 0.92 1.00]';  C.sens = '[1.00 0.93 0.80]';  C.ftc = '[1.00 0.82 0.82]';
C.ctrl = '[0.83 0.95 0.83]';  C.quad = '[0.90 0.88 1.00]';  C.log = '[0.93 0.93 0.93]';

% ================================================================ ust seviye
add_block('simulink/Sources/Clock', [mdl '/Clock'], 'Position', [40 52 70 78]);
goto_at(mdl, [mdl '/Clock'], 1, 't');

% ---- Reference
s = mk_sub(mdl, 'Reference', [360 30 500 100], {'t'}, {'ref'}, C.ref);
add_mfb(s, 'reference_gen', [180 30 320 90], 'function ref = fcn(t, P)', ...
    'ref = reference_gen(t, P);', {'reference_gen'}, 'P.Ts');
wire(s, 't/1', 'reference_gen/1'); wire(s, 'reference_gen/1', 'ref/1');
froms_gotos(mdl, s, {'t'}, {'ref'});

% ---- Sensors
s = mk_sub(mdl, 'Sensors', [360 170 500 270], {'X', 't'}, {'y_main', 'y_aux', 'f_true'}, C.sens);
add_block('simulink/Sources/Random Number', [s '/Noise (14)'], 'Mean', 'zeros(14,1)', ...
    'Variance', 'ones(14,1)', 'Seed', 'P.noise_seeds(:)', 'SampleTime', 'P.Ts', ...
    'Position', [80 95 120 125]);
add_mfb(s, 'sensors', [220 30 380 150], 'function [y_main, y_aux, f_true] = fcn(X, n14, t, P)', ...
    '[y_main, y_aux, f_true] = sensors(X, n14, t, P);', {'sensors'}, 'P.Ts');
wire(s, 'X/1', 'sensors/1'); wire(s, 'Noise (14)/1', 'sensors/2'); wire(s, 't/1', 'sensors/3');
wire(s, 'sensors/1', 'y_main/1'); wire(s, 'sensors/2', 'y_aux/1'); wire(s, 'sensors/3', 'f_true/1');
froms_gotos(mdl, s, {'X', 't'}, {'y_main', 'y_aux', 'f_true'});

% ---- Secim sabitleri (gorunur switch kontrolu; int32 -> Switch Case uyumlu)
add_block('simulink/Sources/Constant', [mdl '/ctrl_type'], 'Value', 'P.ctrl_type', ...
    'OutDataTypeStr', 'int32', 'SampleTime', 'P.Ts', ...
    'Position', [40 120 110 150], 'BackgroundColor', 'yellow');
goto_at(mdl, [mdl '/ctrl_type'], 1, 'ctrl_sel');
add_block('simulink/Sources/Constant', [mdl '/ftc_type'], 'Value', 'P.ftc_type', ...
    'OutDataTypeStr', 'int32', 'SampleTime', 'P.Ts', ...
    'Position', [40 200 110 230], 'BackgroundColor', 'yellow');
goto_at(mdl, [mdl '/ftc_type'], 1, 'ftc_sel');

% ---- FTC: Switch Case + 4 Action Subsystem + Merge (yalnizca secili dal calisir)
%      Giris: y_main, y_aux, U_app (gercek uygulanan itki/moment), ftc_sel
%      Her dalin ciktisi tek vektorde paketlenir: [y_corr(12); f_hat; alarm; info(4)] = 18x1
s = mk_sub(mdl, 'FTC', [820 170 980 330], {'y_main', 'y_aux', 'U_app', 'ftc_sel'}, ...
    {'y_corr', 'f_hat', 'alarm', 'info'}, C.ftc);
in_names = {'y_main', 'y_aux', 'U_app', 'ftc_sel'};
for i = 1:4, set_param([s '/' in_names{i}], 'Position', [30 40+70*(i-1) 60 54+70*(i-1)]); end
outs = {'y_corr', 'f_hat', 'alarm', 'info'};
for i = 1:4, set_param([s '/' outs{i}], 'Position', [1060 220+60*(i-1) 1090 234+60*(i-1)]); end

% uygulanan dU_app(k-1) = UnitDelay(U_app - P.trim) ve reset (t = 0)
add_block('simulink/Sources/Constant', [s '/trim'], 'Value', 'P.trim', ...
    'SampleTime', 'P.Ts', 'Position', [90 215 145 235]);
add_block('simulink/Math Operations/Sum', [s '/U_app - trim'], 'Inputs', '+-', ...
    'Position', [175 170 205 205]);
add_block('simulink/Discrete/Unit Delay', [s '/dU_app(k-1)'], 'InitialCondition', 'zeros(4,1)', ...
    'SampleTime', 'P.Ts', 'Position', [235 172 275 202]);
add_block('simulink/Sources/Step', [s '/reset (t=0)'], 'Time', 'P.Ts/2', 'Before', '1', ...
    'After', '0', 'SampleTime', 'P.Ts', 'Position', [90 360 130 390]);
wire(s, 'U_app/1', 'U_app - trim/1');
wire(s, 'trim/1', 'U_app - trim/2');
wire(s, 'U_app - trim/1', 'dU_app(k-1)/1');

lg = @(src, tag, y) local_goto(s, src, tag, [305 y 365 y+20]);
lg('y_main', 'L_ym', 37);
lg('y_aux', 'L_ya', 107);
lg('dU_app(k-1)', 'L_du', 177);
lg('reset (t=0)', 'L_rs', 365);

% Switch Case (0: yok, 1: Parite+RLS, 2: Coklu EKF, default/3: SMO)
add_block('simulink/Ports & Subsystems/Switch Case', [s '/ftc_switch'], ...
    'CaseConditions', '{0, 1, 2}', 'ShowDefaultCase', 'on', 'SampleTime', 'P.Ts', ...
    'Position', [140 440 240 600]);
wire(s, 'ftc_sel/1', 'ftc_switch/1');
ph_sw = get_param([s '/ftc_switch'], 'PortHandles');

% Case 0: FTC yok (Action Subsystem)
act0 = mk_action_sub(s, 'FTC_None', [520 40 680 120], {'y_main'}, {'out'}, C.ftc);
add_block('simulink/Sources/Constant', [act0 '/f_hat_alarm_0'], 'Value', '[0; 0]', ...
    'SampleTime', '-1', 'Position', [120 75 180 95]);
add_block('simulink/Sources/Constant', [act0 '/info_0'], 'Value', 'zeros(4,1)', ...
    'SampleTime', '-1', 'Position', [120 115 180 135]);
add_block('simulink/Signal Routing/Mux', [act0 '/pack none'], 'Inputs', '3', ...
    'Position', [240 30 245 140]);
wire(act0, 'y_main/1', 'pack none/1');
wire(act0, 'f_hat_alarm_0/1', 'pack none/2');
wire(act0, 'info_0/1', 'pack none/3');
wire(act0, 'pack none/1', 'out/1');
local_from(s, 'L_ym', 'none in1', [410 72 470 88]);
wire(s, 'none in1/1', 'FTC_None/1');
ph_a0 = get_param(act0, 'PortHandles');
add_line(s, ph_sw.Outport(1), ph_a0.Ifaction, 'autorouting', 'smart');

% Case 1..3: Parite+RLS, Coklu EKF, SMO (her biri Action Subsystem icinde, ts = '-1')
hdr = 'function [y_corr, f_hat, alarm, info] = fcn(y_main, y_aux, dU_prev, reset, P)';
meth = {'FTC_Parity_RLS', 'ftc_parity'; 'FTC_Multi_EKF', 'ftc_ekf'; 'FTC_SMO', 'ftc_smo'};
tags = {'L_ym', 'L_ya', 'L_du', 'L_rs'};
act_names = cell(1, 4); act_names{1} = 'FTC_None';
for m = 1:3
    y0 = 40 + 165 * m;
    am = mk_action_sub(s, meth{m,1}, [520 y0 680 y0+125], ...
        {'y_main', 'y_aux', 'dU_prev', 'reset'}, {'out'}, C.ftc);
    act_names{m+1} = meth{m,1};
    add_mfb(am, meth{m,2}, [160 25 320 145], hdr, ...
        sprintf('[y_corr, f_hat, alarm, info] = %s(y_main, y_aux, dU_prev, reset, P);', meth{m,2}), ...
        meth(m,2), '-1');
    add_block('simulink/Signal Routing/Mux', [am '/pack'], 'Inputs', '4', ...
        'Position', [370 25 375 145]);
    in_ports = {'y_main', 'y_aux', 'dU_prev', 'reset'};
    for j = 1:4
        wire(am, [in_ports{j} '/1'], sprintf('%s/%d', meth{m,2}, j));
        wire(am, sprintf('%s/%d', meth{m,2}, j), sprintf('pack/%d', j));
        local_from(s, tags{j}, sprintf('%s in%d', meth{m,2}, j), ...
            [410 y0+12+27*(j-1) 470 y0+28+27*(j-1)]);
        wire(s, sprintf('%s in%d/1', meth{m,2}, j), sprintf('%s/%d', meth{m,1}, j));
    end
    wire(am, 'pack/1', 'out/1');
    ph_am = get_param(am, 'PortHandles');
    add_line(s, ph_sw.Outport(m+1), ph_am.Ifaction, 'autorouting', 'smart');
end

% Merge + Demux
add_block('simulink/Signal Routing/Merge', [s '/ftc_merge'], 'Inputs', '4', ...
    'InitialOutput', 'zeros(18,1)', 'Position', [820 180 860 440]);
for i = 1:4
    wire(s, [act_names{i} '/1'], sprintf('ftc_merge/%d', i));
end
add_block('simulink/Signal Routing/Demux', [s '/unpack'], 'Outputs', '[12 1 1 4]', ...
    'Position', [940 200 945 420]);
wire(s, 'ftc_merge/1', 'unpack/1');
for i = 1:4, wire(s, sprintf('unpack/%d', i), [outs{i} '/1']); end
froms_gotos(mdl, s, {'y_main', 'y_aux', 'U_app', 'ftc_sel'}, outs);

% ---- Controller: Switch Case + 2 Action Subsystem + Merge (1 LQR, default/2 PID)
s = mk_sub(mdl, 'Controller', [820 20 980 120], {'ref', 'y_corr', 'ctrl_sel'}, {'U', 'dU'}, C.ctrl);
set_param([s '/ref'], 'Position', [30 40 60 54]);
set_param([s '/y_corr'], 'Position', [30 110 60 124]);
set_param([s '/ctrl_sel'], 'Position', [30 220 60 234]);
set_param([s '/U'], 'Position', [820 100 850 114]);
set_param([s '/dU'], 'Position', [820 180 850 194]);

add_block('simulink/Sources/Step', [s '/ctrl_reset (t=0)'], 'Time', 'P.Ts/2', 'Before', '1', ...
    'After', '0', 'SampleTime', 'P.Ts', 'Position', [30 300 70 330]);
add_block('simulink/Ports & Subsystems/Switch Case', [s '/ctrl_switch'], ...
    'CaseConditions', '{1}', 'ShowDefaultCase', 'on', 'SampleTime', 'P.Ts', ...
    'Position', [130 195 220 265]);
wire(s, 'ctrl_sel/1', 'ctrl_switch/1');
ph_csw = get_param([s '/ctrl_switch'], 'PortHandles');

% Case 1: LQR
c1 = mk_action_sub(s, 'Case_LQR', [310 30 460 130], {'ref', 'y'}, {'dU'}, C.ctrl);
add_mfb(c1, 'lqr_cascade', [160 25 300 105], 'function dU = fcn(ref, y, P)', ...
    'dU = lqr_cascade(ref, y, P);', {'lqr_cascade'}, '-1');
wire(c1, 'ref/1', 'lqr_cascade/1'); wire(c1, 'y/1', 'lqr_cascade/2');
wire(c1, 'lqr_cascade/1', 'dU/1');
wire(s, 'ref/1', 'Case_LQR/1'); wire(s, 'y_corr/1', 'Case_LQR/2');
ph_c1 = get_param(c1, 'PortHandles');
add_line(s, ph_csw.Outport(1), ph_c1.Ifaction, 'autorouting', 'smart');

% Default / Case 2: PID (reset portlu)
c2 = mk_action_sub(s, 'Case_PID', [310 180 460 300], {'ref', 'y', 'reset'}, {'dU'}, C.ctrl);
add_mfb(c2, 'pid_cascade', [160 25 300 135], 'function dU = fcn(ref, y, reset, P)', ...
    'dU = pid_cascade(ref, y, P, reset);', {'pid_cascade'}, '-1');
wire(c2, 'ref/1', 'pid_cascade/1'); wire(c2, 'y/1', 'pid_cascade/2'); wire(c2, 'reset/1', 'pid_cascade/3');
wire(c2, 'pid_cascade/1', 'dU/1');
wire(s, 'ref/1', 'Case_PID/1'); wire(s, 'y_corr/1', 'Case_PID/2'); wire(s, 'ctrl_reset (t=0)/1', 'Case_PID/3');
ph_c2 = get_param(c2, 'PortHandles');
add_line(s, ph_csw.Outport(2), ph_c2.Ifaction, 'autorouting', 'smart');

% Merge + Trim
add_block('simulink/Signal Routing/Merge', [s '/ctrl_merge'], 'Inputs', '2', ...
    'InitialOutput', 'zeros(4,1)', 'Position', [540 90 580 210]);
wire(s, 'Case_LQR/1', 'ctrl_merge/1');
wire(s, 'Case_PID/1', 'ctrl_merge/2');
add_block('simulink/Sources/Constant', [s '/trim'], 'Value', 'P.trim', ...
    'SampleTime', 'P.Ts', 'Position', [590 45 640 65]);
add_block('simulink/Math Operations/Sum', [s '/U = trim + dU'], 'Inputs', '++', ...
    'Position', [690 90 720 120]);
wire(s, 'trim/1', 'U = trim + dU/1');
wire(s, 'ctrl_merge/1', 'U = trim + dU/2');
wire(s, 'U = trim + dU/1', 'U/1');
wire(s, 'ctrl_merge/1', 'dU/1');
froms_gotos(mdl, s, {'ref', 'y_corr', 'ctrl_sel'}, {'U', 'dU'});

% ---- Quadrotor (mikser + 6 SD dinamik + integrator)
s = mk_sub(mdl, 'Quadrotor', [1280 30 1440 110], {'U'}, {'X', 'U_app'}, C.quad);
add_mfb(s, 'actuator_mixer', [120 30 240 80], 'function U_app = fcn(U, P)', ...
    'U_app = actuator_mixer(U, P);', {'actuator_mixer'}, '-1');
add_mfb(s, 'plant_dynamics', [310 30 440 90], 'function Xdot = fcn(X, U, P)', ...
    'Xdot = plant_dynamics(X, U, P);', {'plant_dynamics'}, '-1');
add_block('simulink/Continuous/Integrator', [s '/Integrator'], 'InitialCondition', 'P.X0', ...
    'Position', [500 45 540 85]);
wire(s, 'U/1', 'actuator_mixer/1'); wire(s, 'actuator_mixer/1', 'plant_dynamics/2');
wire(s, 'plant_dynamics/1', 'Integrator/1'); wire(s, 'Integrator/1', 'X/1');
wire(s, 'Integrator/1', 'plant_dynamics/1'); wire(s, 'actuator_mixer/1', 'U_app/1');
froms_gotos(mdl, s, {'U'}, {'X', 'U_app'});

% ---- Logging & Scopes (yalnizca From bloklari; ust seviyede port yok)
s = [mdl '/Logging & Scopes'];
add_block('built-in/Subsystem', s, 'Position', [1280 180 1440 260], 'BackgroundColor', C.log);
logs = {'t', 'X', 'ref', 'y_main', 'y_aux', 'y_corr', 'f_hat', 'alarm', 'info', 'U', 'U_app', 'f_true'};
for i = 1:numel(logs)
    y = 30 + 50*(i-1);
    add_block('simulink/Signal Routing/From', [s '/From ' logs{i}], 'GotoTag', logs{i}, ...
        'Position', [40 y 110 y+20]);
    add_block('simulink/Sinks/To Workspace', [s '/log_' logs{i}], 'VariableName', ['log_' logs{i}], ...
        'SaveFormat', 'Array', 'SampleTime', 'P.Ts', 'Position', [200 y 290 y+20]);
    wire(s, ['From ' logs{i} '/1'], ['log_' logs{i} '/1']);
end
% Scope: irtifa (gercek z, referans, barometre, duzeltilmis)
sel = @(nm, src, idx, y) add_sel(s, nm, src, idx, y);
sel('z',      'From X',      3, 30);   sel('z_ref',  'From ref',    3, 80);
sel('z_baro', 'From y_main', 3, 180);  sel('z_corr', 'From y_corr', 3, 280);
add_block('simulink/Signal Routing/Mux', [s '/Mux z'], 'Inputs', '4', 'Position', [480 40 485 320]);
wire(s, 'sel z/1', 'Mux z/1'); wire(s, 'sel z_ref/1', 'Mux z/2');
wire(s, 'sel z_baro/1', 'Mux z/3'); wire(s, 'sel z_corr/1', 'Mux z/4');
add_block('simulink/Sinks/Scope', [s '/Altitude [z z_ref z_baro z_corr]'], 'Position', [540 160 580 200]);
wire(s, 'Mux z/1', 'Altitude [z z_ref z_baro z_corr]/1');
add_block('simulink/Signal Routing/Mux', [s '/Mux f'], 'Inputs', '3', 'Position', [480 360 485 520]);
wire(s, 'From f_true/1', 'Mux f/1'); wire(s, 'From f_hat/1', 'Mux f/2'); wire(s, 'From alarm/1', 'Mux f/3');
add_block('simulink/Sinks/Scope', [s '/Fault [f f_hat alarm]'], 'Position', [540 420 580 460]);
wire(s, 'Mux f/1', 'Fault [f f_hat alarm]/1');
add_block('simulink/Sinks/Scope', [s '/Thrust U_app'], 'Position', [540 520 580 560]);
wire(s, 'From U_app/1', 'Thrust U_app/1');

% ---- aciklama
note = sprintf(['Quadcopter icin Ariza Toleransli Irtifa Kontrolu  (MKM505E)\n' ...
    'Konfigurasyon P yapisindan: P.ctrl_type (1 LQR, 2 PID), P.ftc_type (0 yok, 1 Parite+RLS, ' ...
    '2 Coklu EKF, 3 SMO), P.fault_type (0/1 basamak/2 rampa)\n' ...
    'Kurulum: P = params_ftc(); build_model;   Kosu: sim(''quad_ftc'')  veya  run_all']);
a = Simulink.Annotation([mdl '/Quadcopter FTC']);
a.Text = note;
a.Position = [40 340 1440 400]; a.FontSize = 11;

save_system(mdl, fullfile(here, [mdl '.slx']));
fprintf('Model kuruldu: %s\n', fullfile(here, [mdl '.slx']));
end

% =========================================================================
function s = mk_sub(mdl, name, pos, ins, outs, color)
%MK_SUB  Adlandirilmis giris/cikis portlariyla bos alt sistem.
s = [mdl '/' name];
add_block('built-in/Subsystem', s, 'Position', pos, 'BackgroundColor', color);
for i = 1:numel(ins)
    add_block('simulink/Sources/In1', [s '/' ins{i}], 'Position', [30 30+60*(i-1) 60 44+60*(i-1)]);
end
for i = 1:numel(outs)
    add_block('simulink/Sinks/Out1', [s '/' outs{i}], 'Position', [560 30+60*(i-1) 590 44+60*(i-1)]);
end
end

function s = mk_action_sub(parent, name, pos, ins, outs, color)
%MK_ACTION_SUB  Switch Case Action Subsystem (Action Port + adlandirilmis portlar).
s = [parent '/' name];
add_block('built-in/Subsystem', s, 'Position', pos, 'BackgroundColor', color);
add_block('built-in/ActionPort', [s '/Action Port'], ...
    'Position', [210 5 245 25]);
for i = 1:numel(ins)
    add_block('simulink/Sources/In1', [s '/' ins{i}], 'Position', [30 35+30*(i-1) 60 49+30*(i-1)]);
end
for i = 1:numel(outs)
    add_block('simulink/Sinks/Out1', [s '/' outs{i}], 'Position', [430 75+30*(i-1) 460 89+30*(i-1)]);
end
end

function froms_gotos(mdl, s, ins, outs)
%FROMS_GOTOS  Alt sistemin giris portlarina From, cikis portlarina Goto baglar.
ph = get_param(s, 'PortHandles');
for i = 1:numel(ins)
    p = get_param(ph.Inport(i), 'Position');
    b = [s ' from ' ins{i}];
    add_block('simulink/Signal Routing/From', b, 'GotoTag', ins{i}, ...
        'Position', [p(1)-110 p(2)-9 p(1)-40 p(2)+9], 'ShowName', 'off');
    h = add_line(mdl, [get_param(b, 'Name') '/1'], [get_param(s, 'Name') '/' num2str(i)]);
    set_param(h, 'Name', ins{i});
end
for i = 1:numel(outs)
    goto_at(mdl, s, i, outs{i});
end
end

function goto_at(mdl, blk, port, tag)
ph = get_param(blk, 'PortHandles');
p = get_param(ph.Outport(port), 'Position');
b = [blk ' goto ' tag];
add_block('simulink/Signal Routing/Goto', b, 'GotoTag', tag, 'TagVisibility', 'global', ...
    'Position', [p(1)+40 p(2)-9 p(1)+110 p(2)+9], 'ShowName', 'off');
h = add_line(mdl, [get_param(blk, 'Name') '/' num2str(port)], [get_param(b, 'Name') '/1']);
set_param(h, 'Name', tag);
end

function add_sel(s, nm, src, idx, y)
add_block('simulink/Signal Routing/Selector', [s '/sel ' nm], 'InputPortWidth', '-1', ...
    'Indices', num2str(idx), 'Position', [380 y 420 y+30]);
wire(s, [src '/1'], ['sel ' nm '/1']);
end

function wire(sys, a, b)
add_line(sys, a, b, 'autorouting', 'smart');
end

function local_goto(s, src, tag, pos)
add_block('simulink/Signal Routing/Goto', [s '/goto ' tag], 'GotoTag', tag, 'TagVisibility', 'local', ...
    'Position', pos, 'ShowName', 'off');
wire(s, [src '/1'], ['goto ' tag '/1']);
end

function local_from(s, tag, name, pos)
add_block('simulink/Signal Routing/From', [s '/' name], 'GotoTag', tag, 'Position', pos, 'ShowName', 'off');
end

function text_note(s, txt, pos)
a = Simulink.Annotation([s '/' txt]);
a.Position = pos;
end

function v = pick(c, i)
v = c{i};
end

function add_mfb(parent, name, pos, header, body, deps, ts)
%ADD_MFB  MATLAB Function blogu ekler; deps listesindeki .m dosyalari alt fonksiyon olur.
blk = [parent '/' name];
add_block('simulink/User-Defined Functions/MATLAB Function', blk, 'Position', pos);
code = sprintf('%s\n%s\nend\n', header, body);
for i = 1:numel(deps)
    f = which([deps{i} '.m']);
    if isempty(f), error('build_model:missing', 'Blok kaynagi bulunamadi: %s.m', deps{i}); end
    code = sprintf('%s\n%% ===== %s.m =====\n%s\n', code, deps{i}, fileread(f));
end
rt = sfroot;
ch = rt.find('-isa', 'Stateflow.EMChart', 'Path', blk);
ch.Script = code;
d = ch.find('-isa', 'Stateflow.Data', 'Name', 'P');
d.Scope = 'Parameter';
d.Tunable = true;                       % P yapisi ayarlanabilir: senaryo degisince yeniden derleme yok
if ~strcmp(ts, '-1'), set_param(blk, 'SystemSampleTime', ts); end
end
