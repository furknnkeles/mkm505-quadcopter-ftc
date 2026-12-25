function plot_configs(engine)
%PLOT_CONFIGS  6 konfigurasyonun ayri ayri ve ortak karsilastirma figurleri (PNG).
%   Ayri:  results/figures/config/<CTRL>_<FTC>.png  (basamak | rampa; irtifa, ariza, itki)
%   Ortak: results/figures/compare/*.png
%   Renk = FTC yontemi, cizgi tipi = kontrolcu (duz LQR, kesikli PID).
if nargin < 1, engine = 'simulink'; end
here = fileparts(mfilename('fullpath'));
resdir = fullfile(here, '..', 'results');
dcfg = fullfile(resdir, 'figures', 'config');  if ~exist(dcfg, 'dir'), mkdir(dcfg); end
dcmp = fullfile(resdir, 'figures', 'compare'); if ~exist(dcmp, 'dir'), mkdir(dcmp); end
R = load(fullfile(resdir, ['runs_' engine '.mat'])); runs = R.runs;
T = readtable(fullfile(resdir, ['metrics_' engine '.csv']));

FTC  = {'Parite+RLS', 'Coklu EKF', 'SMO'};  FTCf = {'Parity', 'EKF', 'SMO'};
CTRL = {'LQR', 'PID'};  LS = {'-', '--'};
col  = [0.00 0.45 0.74; 0.85 0.33 0.10; 0.47 0.67 0.19];  gray = [0.45 0.45 0.45];
cfgs = [1 1; 1 2; 1 3; 2 1; 2 2; 2 3];
lab  = @(c, f) sprintf('%s + %s', CTRL{c}, FTC{f});

%% =============================================================== 1) AYRI FIGURLER
for i = 1:6
    c = cfgs(i,1); f = cfgs(i,2);
    fig = figure('Visible', 'off', 'Position', [50 50 868 558]);
    tl = tiledlayout(fig, 3, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
    title(tl, sprintf('%s  --  barometre arizasi (t_f = 15 s)', lab(c, f)), 'FontWeight', 'bold', 'FontSize', 14);
    sc = {'S2', 'S3b_ramp'}; sc0 = {'S1', 'S1_ramp'}; tt = {'Basamak bias  f = -1 m', 'Rampa (drift)  f = -0.1 m/s \cdot (t - t_f)'};
    for k = 1:2
        o = pick(runs, sc{k}, c, f); o0 = pick(runs, sc0{k}, c, 0);
        if isempty(o), continue; end
        M = row(T, sc{k}, c, f);
        % --- irtifa
        ax = nexttile(tl, k); hold(ax, 'on'); grid(ax, 'on');
        plot(ax, o.t, o.y(:,3), 'Color', [0.80 0.80 0.80], 'DisplayName', 'z_{baro} (ham)');
        plot(ax, o.t, o.ycorr(:,3), 'Color', [0.55 0.75 0.95], 'DisplayName', 'z_{corr} (FTC)');
        if ~isempty(o0), plot(ax, o0.t, o0.X(:,3), ':', 'Color', gray, 'LineWidth', 1.5, 'DisplayName', 'z gercek, FTC yok'); end
        plot(ax, o.t, o.X(:,3), 'Color', col(f,:), 'LineWidth', 2, 'DisplayName', 'z gercek, FTC acik');
        plot(ax, o.t, o.ref(:,3), 'k--', 'DisplayName', 'z_{ref}');
        xline(ax, 15, ':', 'HandleVisibility', 'off'); ylim(ax, [3.5 6.6]); xlim(ax, [10 30]);
        ylabel(ax, 'z [m]'); title(ax, tt{k});
        legend(ax, 'Location', 'southwest', 'FontSize', 8);
        % --- ariza kestirimi + alarm
        ax = nexttile(tl, 2 + k); hold(ax, 'on'); grid(ax, 'on');
        a = o.alarm(:) > 0.5;
        if any(a)
            yl = [min(o.ftrue)-0.3, 0.3];
            area(ax, o.t, a*yl(1), 'FaceColor', [1 0.85 0.85], 'EdgeColor', 'none', 'DisplayName', 'alarm');
            area(ax, o.t, a*yl(2), 'FaceColor', [1 0.85 0.85], 'EdgeColor', 'none', 'HandleVisibility', 'off');
        end
        plot(ax, o.t, o.ftrue, 'k--', 'LineWidth', 1.2, 'DisplayName', 'f gercek');
        plot(ax, o.t, o.fhat, 'Color', col(f,:), 'LineWidth', 2, 'DisplayName', 'f_{hat}');
        xlim(ax, [10 30]); ylabel(ax, 'f [m]'); legend(ax, 'Location', 'southwest', 'FontSize', 8);
        title(ax, 'Ariza kestirimi ve alarm');
        % --- itki
        ax = nexttile(tl, 4 + k); hold(ax, 'on'); grid(ax, 'on');
        if ~isempty(o0), plot(ax, o0.t, o0.Uapp(:,1), ':', 'Color', gray, 'LineWidth', 1.2, 'DisplayName', 'FTC yok'); end
        plot(ax, o.t, o.Uapp(:,1), 'Color', col(f,:), 'LineWidth', 1.4, 'DisplayName', 'FTC acik');
        yline(ax, 4*o.P.F_max, 'r:', 'U_{1,max}', 'HandleVisibility', 'off');
        xlim(ax, [10 30]); ylim(ax, [2 13]); ylabel(ax, 'U_1 [N]'); xlabel(ax, 't [s]'); legend(ax, 'Location', 'northwest', 'FontSize', 8);
        if ~isempty(M)
            txt = sprintf(['RMSE_{post} = %.4f m   e_{max} = %.3f m   t_d = %.2f s\n' ...
                't_{rec} = %s   |f - f_{hat}| = %.1f cm   J_u = %.4f'], M.rmse_post, M.emax_post, M.t_detect, ...
                num2s(M.t_recover, ' s'), 100*M.fhat_err, M.J_u);
            text(ax, 29.7, 11.2, txt, 'HorizontalAlignment', 'right', 'VerticalAlignment', 'top', ...
                'FontSize', 10, 'BackgroundColor', 'w', 'EdgeColor', [0.7 0.7 0.7], 'Clipping', 'on');
        end
        title(ax, 'Uygulanan toplam itki');
    end
    save_png(fig, dcfg, sprintf('%s_%s', CTRL{c}, FTCf{f}));
end

%% =============================================================== 2) ORTAK: irtifa (basamak)
fig = figure('Visible', 'off', 'Position', [50 50 868 496]);
tl = tiledlayout(fig, 2, 1, 'TileSpacing', 'compact');
title(tl, 'Gercek irtifa: 6 konfigurasyon + FTC''siz referans  (-1 m bias, t = 15 s)', 'FontWeight', 'bold');
for z = 1:2
    ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
    for c = 1:2
        o0 = pick(runs, 'S1', c, 0);
        if ~isempty(o0), plot(ax, o0.t, o0.X(:,3), LS{c}, 'Color', gray, 'LineWidth', 1.3, 'DisplayName', [CTRL{c} ' FTC yok']); end
    end
    for i = 1:6
        c = cfgs(i,1); f = cfgs(i,2); o = pick(runs, 'S2', c, f);
        if ~isempty(o), plot(ax, o.t, o.X(:,3), LS{c}, 'Color', col(f,:), 'LineWidth', 1.8, 'DisplayName', lab(c, f)); end
    end
    yline(ax, 5, 'k:', 'HandleVisibility', 'off'); xline(ax, 15, ':', 'HandleVisibility', 'off');
    ylabel(ax, 'z [m]');
    if z == 1, xlim(ax, [0 30]); ylim(ax, [4.8 6.15]); legend(ax, 'Location', 'eastoutside');
    else, xlim(ax, [14.5 19]); ylim(ax, [4.95 5.25]); xlabel(ax, 't [s]'); title(ax, 'Yakinlastirma'); end
end
save_png(fig, dcmp, 'compare_z_step');

%% =============================================================== 3) ORTAK: rampa irtifa + f_hat
fig = figure('Visible', 'off', 'Position', [50 50 868 558]);
tl = tiledlayout(fig, 3, 1, 'TileSpacing', 'compact');
title(tl, 'Karsilastirma: ariza kestirimi ve rampa arizasi', 'FontWeight', 'bold');
ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
o = pick(runs, 'S2', 1, 1); plot(ax, o.t, o.ftrue, 'k--', 'LineWidth', 1.2, 'DisplayName', 'f gercek');
for i = 1:6
    c = cfgs(i,1); f = cfgs(i,2); o = pick(runs, 'S2', c, f);
    if ~isempty(o), plot(ax, o.t, o.fhat, LS{c}, 'Color', col(f,:), 'LineWidth', 1.6, 'DisplayName', lab(c, f)); end
end
xlim(ax, [14.8 16.5]); ylim(ax, [-1.25 0.1]); ylabel(ax, 'f_{hat} [m]'); title(ax, 'Basamak bias kestirimi (yakin)');
legend(ax, 'Location', 'eastoutside');
ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
o = pick(runs, 'S3b_ramp', 1, 1); plot(ax, o.t, o.ftrue, 'k--', 'LineWidth', 1.2, 'DisplayName', 'f gercek');
for i = 1:6
    c = cfgs(i,1); f = cfgs(i,2); o = pick(runs, 'S3b_ramp', c, f);
    if ~isempty(o), plot(ax, o.t, o.fhat, LS{c}, 'Color', col(f,:), 'LineWidth', 1.6, 'DisplayName', lab(c, f)); end
end
xlim(ax, [14 30]); ylabel(ax, 'f_{hat} [m]'); title(ax, 'Rampa kestirimi'); legend(ax, 'Location', 'eastoutside');
ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
for c = 1:2
    o0 = pick(runs, 'S1_ramp', c, 0);
    if ~isempty(o0), plot(ax, o0.t, o0.X(:,3), LS{c}, 'Color', gray, 'LineWidth', 1.3, 'DisplayName', [CTRL{c} ' FTC yok']); end
end
for i = 1:6
    c = cfgs(i,1); f = cfgs(i,2); o = pick(runs, 'S3b_ramp', c, f);
    if ~isempty(o), plot(ax, o.t, o.X(:,3), LS{c}, 'Color', col(f,:), 'LineWidth', 1.6, 'DisplayName', lab(c, f)); end
end
xlim(ax, [12 30]); ylabel(ax, 'z [m]'); xlabel(ax, 't [s]'); title(ax, 'Rampa arizasinda gercek irtifa');
legend(ax, 'Location', 'eastoutside');
save_png(fig, dcmp, 'compare_fhat_ramp');

%% =============================================================== 4) ORTAK: S2 olcut cubuklari
mets = {'rmse_post', 'RMSE_z ariza sonrasi [m]', 1; 'emax_post', 'e_{max} [m]', 1; ...
        't_detect', 'Tespit suresi t_d [s]', 1; 'fhat_err', '|f - f_{hat}| [cm]', 100; ...
        't_recover', 'Toparlanma t_{rec} [s]', 1; 'J_u', 'Kontrol eforu J_u', 1};
fig = figure('Visible', 'off', 'Position', [50 50 930 527]);
tl = tiledlayout(fig, 2, 3, 'TileSpacing', 'compact');
title(tl, 'S2 (-1 m basamak bias): 6 konfigurasyonun olcutleri', 'FontWeight', 'bold');
for k = 1:size(mets,1)
    ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
    V = nan(1,6);
    for i = 1:6
        r = row(T, 'S2', cfgs(i,1), cfgs(i,2)); if ~isempty(r), V(i) = mets{k,3} * r.(mets{k,1}); end
    end
    b = bar(ax, V, 'FaceColor', 'flat');
    for i = 1:6
        b.CData(i,:) = col(cfgs(i,2),:);
        if cfgs(i,1) == 2, b.CData(i,:) = 0.55*b.CData(i,:) + 0.45; end
        text(ax, i, V(i), sprintf('%.3g', V(i)), 'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', 'FontSize', 8);
    end
    if any(V > 0), ylim(ax, [0, max(V) * 1.18]); end
    set(ax, 'XTick', 1:6, 'XTickLabel', arrayfun(@(i) lab(cfgs(i,1), cfgs(i,2)), 1:6, 'UniformOutput', false));
    xtickangle(ax, 30); title(ax, mets{k,2});
end
save_png(fig, dcmp, 'compare_bars_S2');

%% =============================================================== 5) ORTAK: dayaniklilik
scen = {'S3a_mag', -0.3, '-0.3 m'; 'S3a_mag', -0.5, '-0.5 m'; 'S2', -1, '-1 m'; 'S3a_mag', -2, '-2 m'; ...
        'S3b_ramp', NaN, 'rampa'; 'S3c_noise2', NaN, 'gurultu x2'; 'S3d_mass', NaN, 'kutle +%10'; 'S4_man', NaN, 'manevra'};
fig = figure('Visible', 'off', 'Position', [50 50 930 558]);
tl = tiledlayout(fig, 3, 1, 'TileSpacing', 'compact');
title(tl, 'Dayaniklilik: senaryolara gore 6 konfigurasyon', 'FontWeight', 'bold');
mm = {'rmse_post', 'RMSE_z ariza sonrasi [m]', 1, 'log'; 't_detect', 't_d [s]', 1, 'linear'; ...
      'fhat_err', '|f - f_{hat}| [cm]', 100, 'linear'};
for k = 1:3
    ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
    V = nan(size(scen,1), 6);
    for s = 1:size(scen,1)
        for i = 1:6
            r = row(T, scen{s,1}, cfgs(i,1), cfgs(i,2), scen{s,2});
            if ~isempty(r), V(s,i) = mm{k,3} * r.(mm{k,1}); end
        end
    end
    b = bar(ax, V);
    for i = 1:6
        b(i).FaceColor = col(cfgs(i,2),:);
        if cfgs(i,1) == 2, b(i).FaceColor = 0.55*b(i).FaceColor + 0.45; end
        b(i).DisplayName = lab(cfgs(i,1), cfgs(i,2));
    end
    set(ax, 'XTick', 1:size(scen,1), 'XTickLabel', scen(:,3), 'YScale', mm{k,4});
    ylabel(ax, mm{k,2});
    if k == 1, legend(ax, 'Location', 'eastoutside'); end
end
save_png(fig, dcmp, 'compare_robustness');

%% =============================================================== 6) ORTAK: tohum tekrari (ortalama +- std)
fig = figure('Visible', 'off', 'Position', [50 50 806 310]);
tl = tiledlayout(fig, 1, 3, 'TileSpacing', 'compact');
title(tl, 'S2: 5 gurultu tohumu (ortalama \pm std)', 'FontWeight', 'bold');
mm = {'rmse_post', 'RMSE_z [m]', 1; 't_detect', 't_d [s]', 1; 'fhat_err', '|f - f_{hat}| [cm]', 100};
for k = 1:3
    ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
    for i = 1:6
        c = cfgs(i,1); f = cfgs(i,2);
        sel = T.ctrl == c & T.ftc == f & (strcmp(T.scenario, 'S2') | strcmp(T.scenario, 'S3e_seed'));
        v = mm{k,3} * T.(mm{k,1})(sel);
        cc = col(f,:); if c == 2, cc = 0.55*cc + 0.45; end
        bar(ax, i, mean(v), 'FaceColor', cc);
        errorbar(ax, i, mean(v), std(v), 'k', 'LineWidth', 1.2);
    end
    set(ax, 'XTick', 1:6, 'XTickLabel', arrayfun(@(i) lab(cfgs(i,1), cfgs(i,2)), 1:6, 'UniformOutput', false));
    xtickangle(ax, 30); title(ax, mm{k,2});
end
save_png(fig, dcmp, 'compare_seeds');

%% =============================================================== 7) ORTAK: siralama
[score, rk, names] = rank_configs(T, cfgs, lab);
fig = figure('Visible', 'off', 'Position', [50 50 682 310]);
ax = axes(fig); hold(ax, 'on'); grid(ax, 'on');
[~, ord] = sort(score);
for j = 1:6
    i = ord(j); cc = col(cfgs(i,2),:); if cfgs(i,1) == 2, cc = 0.55*cc + 0.45; end
    barh(ax, 7 - j, score(i), 'FaceColor', cc);
    text(ax, score(i) + 0.05, 7 - j, sprintf('%.2f', score(i)), 'VerticalAlignment', 'middle');
end
set(ax, 'YTick', 1:6, 'YTickLabel', flip(names(ord)));
xlabel(ax, 'Ortalama sira (1 = en iyi)  --  RMSE, e_{max}, t_d, |f - f_{hat}|, t_{rec}, J_u');
title(ax, 'Altı konfigürasyonun genel sıralaması (tüm arıza senaryoları)');
xlim(ax, [0 6.5]);
save_png(fig, dcmp, 'compare_ranking');
writetable(rk, fullfile(resdir, ['ranking_' engine '.csv']));
fprintf('Figurler: %s ve %s\n', dcfg, dcmp);
end

% =========================================================================
function [score, rk, names] = rank_configs(T, cfgs, lab)
%RANK_CONFIGS  8 farkli ariza senaryosunda esit agirlikli ortalama ve
%   esitlikte kesirli ortalama sira (make_tables.py ile birebir ayni).
%   -1 m basamak (S2 + 4x S3e_seed) tek bir senaryo olarak 5 tohum ortalamasiyla alinir.
mets = {'rmse_post', 'emax_post', 't_detect', 'fhat_err', 't_recover', 'J_u'};
A = nan(6, numel(mets));
for i = 1:6
    c = cfgs(i,1); f = cfgs(i,2);
    Tc = T(T.ctrl == c & T.ftc == f, :);
    groups = {
        Tc(strcmp(Tc.scenario, 'S3a_mag') & abs(Tc.fault_mag + 0.3) < 1e-9, :);
        Tc(strcmp(Tc.scenario, 'S3a_mag') & abs(Tc.fault_mag + 0.5) < 1e-9, :);
        Tc(strcmp(Tc.scenario, 'S2') | strcmp(Tc.scenario, 'S3e_seed'), :);
        Tc(strcmp(Tc.scenario, 'S3a_mag') & abs(Tc.fault_mag + 2.0) < 1e-9, :);
        Tc(strcmp(Tc.scenario, 'S3b_ramp'), :);
        Tc(strcmp(Tc.scenario, 'S3c_noise2'), :);
        Tc(strcmp(Tc.scenario, 'S3d_mass'), :);
        Tc(strcmp(Tc.scenario, 'S4_man'), :)
    };
    for k = 1:numel(mets)
        gv = nan(numel(groups), 1);
        for g = 1:numel(groups)
            if isempty(groups{g}), continue; end
            v = groups{g}.(mets{k});
            if strcmp(mets{k}, 't_recover'), v(isnan(v)) = 15; end
            gv(g) = mean(v, 'omitnan');
        end
        A(i,k) = mean(gv, 'omitnan');
    end
end
Rk = zeros(size(A));
for k = 1:numel(mets)
    colv = A(:,k);
    [sv, ord] = sort(colv);
    pos = 1;
    while pos <= numel(sv)
        e = pos;
        tol = 1e-6 * max(1, abs(sv(pos)));
        while e < numel(sv) && abs(sv(e+1) - sv(pos)) <= tol
            e = e + 1;
        end
        avg_r = (pos + e) / 2;
        Rk(ord(pos:e), k) = avg_r;
        pos = e + 1;
    end
end
score = mean(Rk, 2);
names = arrayfun(@(i) lab(cfgs(i,1), cfgs(i,2)), (1:6)', 'UniformOutput', false);
rk = array2table([A Rk score], 'VariableNames', [mets, strcat('rank_', mets), {'mean_rank'}]);
rk = addvars(rk, names, 'Before', 1, 'NewVariableNames', 'config');
rk = sortrows(rk, {'mean_rank', 'rmse_post'});
end

function o = pick(runs, name, c, f)
o = [];
for i = 1:numel(runs)
    cfg = runs(i).cfg;
    if strcmp(runs(i).name, name) && cfg.ctrl_type == c && cfg.ftc_type == f, o = runs(i).out; return; end
end
end

function r = row(T, name, c, f, mag)
sel = strcmp(T.scenario, name) & T.ctrl == c & T.ftc == f;
if nargin > 4 && ~isnan(mag), sel = sel & abs(T.fault_mag - mag) < 1e-9; end
r = T(find(sel, 1), :);
end

function s = num2s(v, u)
if isnan(v), s = '> 30 s / bant disi'; else, s = sprintf('%.2f%s', v, u); end
end

function save_png(fig, d, name)
beautify_fig(fig);
exportgraphics(fig, fullfile(d, [name '.png']), 'Resolution', 280);
close(fig);
end
