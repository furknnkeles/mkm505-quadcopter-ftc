function plot_results(engine)
%PLOT_RESULTS  run_all ciktilarindan rapor grafiklerini uretir (results/figures/*.png).
if nargin < 1, engine = 'simulink'; end
here = fileparts(mfilename('fullpath'));
resdir = fullfile(here, '..', 'results'); figdir = fullfile(resdir, 'figures');
if ~exist(figdir, 'dir'), mkdir(figdir); end
R = load(fullfile(resdir, ['runs_' engine '.mat'])); runs = R.runs;
T = readtable(fullfile(resdir, ['metrics_' engine '.csv']));

ftc_names = {'FTC yok', 'Parite+RLS', 'Coklu EKF', 'SMO'};
ctrl_names = {'LQR', 'PID'};
col = [0.35 0.35 0.35; 0.00 0.45 0.74; 0.85 0.33 0.10; 0.47 0.67 0.19];

for c = 1:2
    % ---- 1) Gercek irtifa: FTC yok vs 3 yontem (basamak bias)
    fig = figure('Visible', 'off', 'Position', [100 100 558 372]);
    for zoom = 1:2
        subplot(2,1,zoom); hold on; grid on;
        for f = 0:3
            if f == 0, o = pick(runs, 'S1', c, 0); else, o = pick(runs, 'S2', c, f); end
            if isempty(o), continue; end
            plot(o.t, o.X(:,3), 'Color', col(f+1,:), 'LineWidth', 1.3, 'DisplayName', ftc_names{f+1});
        end
        plot(o.t, o.ref(:,3), 'k--', 'DisplayName', 'z_{ref}');
        xline(15, ':', 'ariza');
        ylabel('z [m]');
        if zoom == 1, title(sprintf('%s: -1 m barometre bias (t = 15 s)', ctrl_names{c}));
            legend('Location', 'northwest'); ylim([4.8 6.2]);
        else, xlim([14 18]); ylim([4.85 5.25]); xlabel('t [s]'); title('Yakinlastirma'); end
    end
    savefig_png(fig, figdir, sprintf('z_step_%s', ctrl_names{c}));

    % ---- 2) Ariza kestirimi: basamak ve rampa
    fig = figure('Visible', 'off', 'Position', [100 100 558 372]);
    sc = {'S2', 'S3b_ramp'}; tt = {'Basamak bias', 'Rampa (drift) -0.1 m/s'};
    for k = 1:2
        subplot(2,1,k); hold on; grid on;
        o0 = [];
        for f = 1:3
            o = pick(runs, sc{k}, c, f); if isempty(o), continue; end
            plot(o.t, o.fhat, 'Color', col(f+1,:), 'LineWidth', 1.3, 'DisplayName', ftc_names{f+1});
            o0 = o;
        end
        if ~isempty(o0), plot(o0.t, o0.ftrue, 'k--', 'LineWidth', 1, 'DisplayName', 'gercek f'); end
        xlim([13 30]); ylabel('f, f_{hat} [m]'); title(sprintf('%s - %s', ctrl_names{c}, tt{k}));
        legend('Location', 'southwest');
    end
    xlabel('t [s]');
    savefig_png(fig, figdir, sprintf('fhat_%s', ctrl_names{c}));

    % ---- 3) Itki ve alarm
    fig = figure('Visible', 'off', 'Position', [100 100 558 372]);
    subplot(2,1,1); hold on; grid on;
    for f = 0:3
        if f == 0, o = pick(runs, 'S1', c, 0); else, o = pick(runs, 'S2', c, f); end
        if isempty(o), continue; end
        plot(o.t, o.Uapp(:,1), 'Color', col(f+1,:), 'LineWidth', 1.1, 'DisplayName', ftc_names{f+1});
    end
    xlim([14 18]); ylabel('U_1 [N]'); legend; title(sprintf('%s: uygulanan itki', ctrl_names{c}));
    subplot(2,1,2); hold on; grid on;
    for f = 1:3
        o = pick(runs, 'S2', c, f); if isempty(o), continue; end
        stairs(o.t, o.alarm + 0.05*f, 'Color', col(f+1,:), 'LineWidth', 1.3, 'DisplayName', ftc_names{f+1});
    end
    xlim([14 18]); ylim([-0.1 1.3]); ylabel('alarm'); xlabel('t [s]'); legend('Location', 'east');
    savefig_png(fig, figdir, sprintf('thrust_alarm_%s', ctrl_names{c}));
end

% ---- 4) Ozet cubuk grafikleri (S2)
fig = figure('Visible', 'off', 'Position', [100 100 620 403]);
mets = {'rmse_post', 'RMSE_z ariza sonrasi [m]'; 'emax_post', 'e_{max} ariza sonrasi [m]'; ...
        't_detect', 'Tespit suresi [s]'; 'fhat_err', '|f - f_{hat}| [m]'};
for k = 1:4
    subplot(2,2,k);
    V = nan(2,4);
    for c = 1:2
        r = T(strcmp(T.scenario, 'S1') & T.ctrl == c, :);
        if ~isempty(r), V(c,1) = r.(mets{k,1})(1); end
        for f = 1:3
            r = T(strcmp(T.scenario, 'S2') & T.ctrl == c & T.ftc == f, :);
            if ~isempty(r), V(c,f+1) = r.(mets{k,1})(1); end
        end
    end
    b = bar(V); for j = 1:4, b(j).FaceColor = col(j,:); end
    set(gca, 'XTickLabel', ctrl_names); title(mets{k,2}); grid on;
    if k == 1, legend(ftc_names, 'Location', 'northeast'); end
    if k == 1 || k == 2, set(gca, 'YScale', 'log'); end
end
savefig_png(fig, figdir, 'summary_S2');

% ---- 5) Yontem tani sinyalleri (LQR, S2)
fig = figure('Visible', 'off', 'Position', [100 100 620 560]);
% Parite+RLS: r_br, r_bg, r_rg, theta_rls
subplot(3,1,1); o = pick(runs, 'S2', 1, 1);
if ~isempty(o)
    plot(o.t, o.info(:, 1:4));
    grid on; xlim([13 20]); ylabel('[m]');
    title('Tani sinyalleri: Parite+RLS');
    legend({'r_{br}', 'r_{bg}', 'r_{rg}', 'RLS'}, 'Location', 'eastoutside');
end
% Coklu EKF: yyaxis left once aktif edilir ki log olcek ve cizgiler gorunsun
subplot(3,1,2); o = pick(runs, 'S2', 1, 2);
if ~isempty(o)
    yyaxis left;
    h1 = semilogy(o.t, max(o.info(:,1:3), 1e-3));
    ylabel('J_j'); ylim([1e-2 1e4]); grid on;
    yyaxis right;
    h2 = stairs(o.t, o.info(:,4), 'k');
    ylabel('j^*'); ylim([0.5 3.5]); yticks([1 2 3]);
    xlim([13 20]); title('Tani sinyalleri: Coklu EKF');
    legend([h1; h2], {'J_1', 'J_2', 'J_3', 'j^*'}, 'Location', 'eastoutside');
end
% SMO: nu, e_f, f_hat,raw (sutun 1, 2, 4)
subplot(3,1,3); o = pick(runs, 'S2', 1, 3);
if ~isempty(o)
    plot(o.t, o.info(:, [1 2 4]));
    grid on; xlim([13 20]); ylabel('[m]');
    title('Tani sinyalleri: SMO');
    legend({'\nu', 'e_f', 'f_{hat,raw}'}, 'Location', 'eastoutside');
end
xlabel('t [s]');
savefig_png(fig, figdir, 'diagnostics_LQR');
fprintf('Grafikler: %s\n', figdir);
end

% =========================================================================
function o = pick(runs, name, c, f)
o = [];
for i = 1:numel(runs)
    cfg = runs(i).cfg;
    if strcmp(runs(i).name, name) && cfg.ctrl_type == c && cfg.ftc_type == f
        o = runs(i).out; return;
    end
end
end

function savefig_png(fig, figdir, name)
beautify_fig(fig);
exportgraphics(fig, fullfile(figdir, [name '.png']), 'Resolution', 280);
close(fig);
end
