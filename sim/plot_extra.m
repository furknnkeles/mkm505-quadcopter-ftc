function plot_extra()
%PLOT_EXTRA  Rapor ve sunum icin iki ek karsilastirma grafigi uretir:
%   1) results/figures/compare/compare_robustness_time.png (3x2 zaman serisi)
%   2) results/figures/compare/compare_cost_tradeoff.png   (1x2 sure ve odunlesim)
here = fileparts(mfilename('fullpath'));
addpath(here, fullfile(here, 'blocks'));
resdir = fullfile(here, '..', 'results');
dcmp = fullfile(resdir, 'figures', 'compare');
if ~exist(dcmp, 'dir'), mkdir(dcmp); end

FTC  = {'Parite+RLS', 'Coklu EKF', 'SMO'};
CTRL = {'LQR', 'PID'};
LS   = {'-', '--'};
col  = [0.00 0.45 0.74; 0.85 0.33 0.10; 0.47 0.67 0.19];
gray = [0.45 0.45 0.45];
cfgs = [1 1; 1 2; 1 3; 2 1; 2 2; 2 3];
lab  = @(c, f) sprintf('%s + %s', CTRL{c}, FTC{f});

%% 1) Dayaniklilik zaman serileri: S3d_mass, S3c_noise2, S4_man
if ~bdIsLoaded('quad_ftc'), load_system(fullfile(here, 'quad_ftc.slx')); end

% Simule edilecek kosular
mass_runs = cell(2, 4);   % (ctrl, ftc+1)
for c = 1:2
    for f = 0:3
        P = params_ftc(struct('ctrl_type', c, 'ftc_type', f, 'fault_type', 1, 'mass_scale', 1.1));
        mass_runs{c, f+1} = sim_simulink(P);
    end
end

noise_runs = cell(1, 3);  % LQR, 3 FTC
for f = 1:3
    P = params_ftc(struct('ctrl_type', 1, 'ftc_type', f, 'fault_type', 1, 'noise_scale', 2.0));
    noise_runs{f} = sim_simulink(P);
end
P = params_ftc(struct('ctrl_type', 1, 'ftc_type', 0, 'fault_type', 1, 'noise_scale', 2.0));
noise_noftc = sim_simulink(P);

man_runs = cell(2, 3);
man_base = cell(2, 3);
for i = 1:6
    c = cfgs(i,1); f = cfgs(i,2);
    Pb = params_ftc(struct('ctrl_type', c, 'ftc_type', f, 'fault_type', 0, 'ref_type', 1));
    Pm = params_ftc(struct('ctrl_type', c, 'ftc_type', f, 'fault_type', 1, 'ref_type', 1));
    man_base{c, f} = sim_simulink(Pb);
    man_runs{c, f} = sim_simulink(Pm);
end

fig = figure('Visible', 'off', 'Position', [50 50 1040 700]);
tl = tiledlayout(fig, 3, 2, 'TileSpacing', 'normal', 'Padding', 'compact');
title(tl, 'Dayaniklilik zaman serileri: kutle +%10, 2x gurultu ve manevra', 'FontWeight', 'bold', 'FontSize', 14);

% Row 1: S3d_mass (LQR | PID)
for c = 1:2
    ax = nexttile(tl, c); hold(ax, 'on'); grid(ax, 'on');
    o0 = mass_runs{c, 1};
    plot(ax, o0.t, o0.X(:,3), ':', 'Color', gray, 'LineWidth', 1.4, 'DisplayName', 'FTC yok');
    for f = 1:3
        o = mass_runs{c, f+1};
        plot(ax, o.t, o.X(:,3), 'Color', col(f,:), 'LineWidth', 1.7, 'DisplayName', FTC{f});
    end
    yline(ax, 5, 'k--', 'HandleVisibility', 'off');
    xline(ax, 15, ':', 'HandleVisibility', 'off');
    xlim(ax, [10 30]); ylim(ax, [4.82 6.08]);
    ylabel(ax, 'z [m]');
    if c == 1
        title(ax, 'S3d: Kutle +%10 + -1 m bias (LQR)');
        legend(ax, 'Location', 'northwest', 'FontSize', 8);
    else
        title(ax, 'S3d: Kutle +%10 + -1 m bias (PID)');
    end
end

% Row 2: S3c_noise2 (LQR z zoom | f_hat)
ax = nexttile(tl, 3); hold(ax, 'on'); grid(ax, 'on');
plot(ax, noise_noftc.t, noise_noftc.X(:,3), ':', 'Color', gray, 'LineWidth', 1.4, 'DisplayName', 'FTC yok');
for f = 1:3
    o = noise_runs{f};
    plot(ax, o.t, o.X(:,3), 'Color', col(f,:), 'LineWidth', 1.7, 'DisplayName', FTC{f});
end
yline(ax, 5, 'k--', 'HandleVisibility', 'off');
xline(ax, 15, ':', 'HandleVisibility', 'off');
xlim(ax, [14 20]); ylim(ax, [4.93 5.25]);
ylabel(ax, 'z [m]'); title(ax, 'S3c: 2x gurultu (nominal R, LQR yakin)');
legend(ax, 'Location', 'northwest', 'FontSize', 8);

ax = nexttile(tl, 4); hold(ax, 'on'); grid(ax, 'on');
plot(ax, noise_runs{1}.t, noise_runs{1}.ftrue, 'k--', 'LineWidth', 1.3, 'DisplayName', 'f gercek');
for f = 1:3
    o = noise_runs{f};
    plot(ax, o.t, o.fhat, 'Color', col(f,:), 'LineWidth', 1.6, 'DisplayName', FTC{f});
end
xlim(ax, [10 30]); ylim(ax, [-1.15 0.12]);
ylabel(ax, 'f, f_{hat} [m]'); title(ax, 'S3c: 2x gurultu altinda ariza kestirimi (FA = 0)');
legend(ax, 'Location', 'southwest', 'FontSize', 8);

% Row 3: S4_man (z vs z_ref | z_S0_man - z_S4_man)
ax = nexttile(tl, 5); hold(ax, 'on'); grid(ax, 'on');
plot(ax, man_runs{1,1}.t, man_runs{1,1}.ref(:,3), 'k--', 'LineWidth', 1.2, 'DisplayName', 'z_{ref}');
for i = 1:6
    c = cfgs(i,1); f = cfgs(i,2);
    o = man_runs{c, f};
    plot(ax, o.t, o.X(:,3), LS{c}, 'Color', col(f,:), 'LineWidth', 1.5, 'DisplayName', lab(c, f));
end
xline(ax, 15, ':', 'HandleVisibility', 'off');
xline(ax, 22, ':', 'HandleVisibility', 'off');
xlim(ax, [12 30]); ylim(ax, [4.85 6.20]);
xlabel(ax, 't [s]'); ylabel(ax, 'z [m]');
title(ax, 'S4: Manevra (5 \rightarrow 6 m) + -1 m bias');
lg5 = legend(ax, 'Location', 'northwest', 'FontSize', 7);
lg5.NumColumns = 2;

ax = nexttile(tl, 6); hold(ax, 'on'); grid(ax, 'on');
for i = 1:6
    c = cfgs(i,1); f = cfgs(i,2);
    ob = man_base{c, f}; om = man_runs{c, f};
    plot(ax, om.t, ob.X(:,3) - om.X(:,3), LS{c}, 'Color', col(f,:), 'LineWidth', 1.5, 'DisplayName', lab(c, f));
end
yline(ax, 0.05, 'k:', 'HandleVisibility', 'off');
yline(ax, -0.05, 'k:', 'HandleVisibility', 'off');
xline(ax, 15, ':', 'HandleVisibility', 'off');
xline(ax, 22, ':', 'HandleVisibility', 'off');
xlim(ax, [12 30]); ylim(ax, [-0.16 0.06]);
xlabel(ax, 't [s]'); ylabel(ax, 'z_{S0,man} - z_{S4} [m]');
title(ax, 'S4: Sadece arizanin yarattigi sapma');

beautify_fig(fig);
lg5.FontSize = 7.5; lg5.NumColumns = 2; lg5.ItemTokenSize = [16 8];
exportgraphics(fig, fullfile(dcmp, 'compare_robustness_time.png'), 'Resolution', 280);
close(fig);

%% 2) Hesaplama yuku ve dogruluk-efor-maliyet odunlesimi
Tl = readtable(fullfile(resdir, 'metrics_loop.csv'));
Ts = readtable(fullfile(resdir, 'metrics_simulink.csv'));
Tr = readtable(fullfile(resdir, 'ranking_simulink.csv'));

ftc_all = {'FTC yok', 'Parite+RLS', 'Coklu EKF', 'SMO'};
t_loop = zeros(1,4); t_sim = zeros(1,4);
for f = 0:3
    sc = 'S1'; if f > 0, sc = 'S2'; end
    rl = Tl(strcmp(Tl.scenario, sc) & Tl.ctrl == 1 & Tl.ftc == f, :);
    rs = Ts(strcmp(Ts.scenario, sc) & Ts.ctrl == 1 & Ts.ftc == f, :);
    t_loop(f+1) = rl.wall_time(1);
    t_sim(f+1)  = rs.wall_time(1);
end
ratios = t_loop / t_loop(1);

fig = figure('Visible', 'off', 'Position', [50 50 980 410]);
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'normal', 'Padding', 'compact');
title(tl, 'Hesaplama yuku ve dogruluk--efor--maliyet dengesi', 'FontWeight', 'bold', 'FontSize', 14);

% Left: pure MATLAB loop compute time (LQR, 30 s = 3001 adim)
ax = nexttile(tl, 1); hold(ax, 'on'); grid(ax, 'on');
bar_cols = [0.45 0.45 0.45; col];
b = bar(ax, t_loop * 1000, 'FaceColor', 'flat');
for j = 1:4
    b.CData(j,:) = bar_cols(j,:);
    text(ax, j, t_loop(j)*1000, sprintf('%.0f ms\n(%.2fx)', t_loop(j)*1000, ratios(j)), ...
        'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', 'FontSize', 9);
end
ylim(ax, [0, max(t_loop)*1000*1.28]);
set(ax, 'XTick', 1:4, 'XTickLabel', ftc_all);
xtickangle(ax, 15);
ylabel(ax, 'Kosu suresi [ms]  (30 s, 3001 adim)');
title(ax, 'Saf MATLAB dongu suresi (LQR)');
text(ax, 0.55, max(t_loop)*1000*1.18, sprintf('Simulink sabit yuk: ~%.2f s / kosu', median(t_sim)), ...
    'FontSize', 8.5, 'BackgroundColor', 'w', 'EdgeColor', [0.7 0.7 0.7]);

% Right: Accuracy (RMSE_post, log) vs Control effort (J_u), marker size ~ compute ratio
ax = nexttile(tl, 2); hold(ax, 'on'); grid(ax, 'on');
markers = {'o', 's'};
offsets = {
    'PID + Coklu EKF',  { 0.008, 1.00, 'left'};
    'LQR + Coklu EKF',  { 0.000, 0.56, 'center'};
    'PID + SMO',        { 0.008, 0.68, 'left'};
    'PID + Parite+RLS', { 0.000, 1.50, 'center'};
    'LQR + Parite+RLS', {-0.014, 0.85, 'right'};
    'LQR + SMO',        { 0.000, 1.50, 'center'};
};
for r = 1:height(Tr)
    nm = Tr.config{r};
    if contains(nm, 'PID'), c = 2; else, c = 1; end
    if contains(nm, 'Parite'), f = 1; elseif contains(nm, 'EKF'), f = 2; else, f = 3; end
    sz = 70 + 85 * (ratios(f+1) - 1);
    scatter(ax, Tr.J_u(r), Tr.rmse_post(r), sz, col(f,:), markers{c}, 'filled', ...
        'MarkerEdgeColor', 'k', 'LineWidth', 1.0);
    dx = 0; dy = 1; ha = 'left';
    for oi = 1:size(offsets,1)
        if strcmp(offsets{oi,1}, nm)
            ov = offsets{oi,2}; dx = ov{1}; dy = ov{2}; ha = ov{3}; break;
        end
    end
    text(ax, Tr.J_u(r) + dx, Tr.rmse_post(r) * dy, nm, 'FontSize', 8.2, ...
        'FontWeight', 'bold', 'HorizontalAlignment', ha);
end
set(ax, 'YScale', 'log');
xlim(ax, [0.10 0.275]); ylim(ax, [8e-4 9e-2]);
xlabel(ax, 'Ortalama kontrol eforu J_u (8 senaryo)');
ylabel(ax, 'Ortalama RMSE_{post} [m]');
title(ax, 'Dogruluk--Efor--Maliyet (balon = hesap orani)');
% Legend proxies for LQR/PID shapes
hL = plot(ax, nan, nan, 'ko', 'MarkerFaceColor', [0.7 0.7 0.7], 'MarkerSize', 7, 'DisplayName', 'LQR');
hP = plot(ax, nan, nan, 'ks', 'MarkerFaceColor', [0.7 0.7 0.7], 'MarkerSize', 7, 'DisplayName', 'PID');
legend(ax, [hL hP], 'Location', 'southeast', 'FontSize', 8.5);

beautify_fig(fig);
exportgraphics(fig, fullfile(dcmp, 'compare_cost_tradeoff.png'), 'Resolution', 280);
close(fig);

fprintf('Ek figurler kaydedildi: %s\n', dcmp);
end
