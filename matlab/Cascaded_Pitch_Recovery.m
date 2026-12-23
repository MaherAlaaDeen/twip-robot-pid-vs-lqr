%% Cascaded PID: Initial Pitch Recovery (5, 10, 15 deg at 2 kg) — Nonlinear Plant
clearvars -except A B C_all D_all; clc;

modelName  = 'Cascade_Control_PID';
theta0_deg = [5, 10, 15];
m_load     = 2;
stopTime   = '5';     % Bump to '10' if 15 deg has not fully settled by 5 s

if ~exist('A', 'var') || ~exist('B', 'var')
    p_tune = getRobotParams(2);
    [A, B] = linearizeCentralDiff(@robotDynamics, zeros(4,1), 0, p_tune);
    C_all  = eye(4);
    D_all  = zeros(4,1);
end
assignin('base', 'm_load', m_load);
if ~exist('Figures', 'dir'), mkdir('Figures'); end

load_system(modelName);
intBlocks = find_system(modelName, 'SearchDepth', 1, 'BlockType', 'Integrator');
if numel(intBlocks) ~= 1
    error('Expected 1 top-level Integrator block, found %d.', numel(intBlocks));
end
intBlk = intBlocks{1};

colors     = [0.00 0.35 0.85; 0.85 0.25 0.10; 0.55 0.15 0.75; 0.05 0.05 0.05];
lineStyles = {'-', '-', '--', ':'};

fig_x    = figure('Color', 'w', 'Position', [60  80 880 440]);
fig_th   = figure('Color', 'w', 'Position', [90 110 880 440]);
fig_u    = figure('Color', 'w', 'Position', [120 140 880 440]);
fig_comb = figure('Color', 'w', 'Position', [150 60 920 740]);
results  = struct();

for i = 1:numel(theta0_deg)
    th0 = theta0_deg(i);
    set_param(intBlk, 'InitialCondition', sprintf('[0; 0; deg2rad(%g); 0]', th0));
    simOut = sim(modelName, 'StopTime', stopTime, ...
        'SignalLogging', 'on', 'SignalLoggingName', 'logsout');

    sx  = simOut.logsout.getElement('x').Values;
    sth = simOut.logsout.getElement('Theta').Values;
    su  = simOut.logsout.getElement('u').Values;

    t    = sx.Time;   x      = squeeze(sx.Data);
    t_th = sth.Time;  th_deg = rad2deg(squeeze(sth.Data));
    t_u  = su.Time;   u      = squeeze(su.Data);

    th_sync = th_deg;
    if numel(t_th) ~= numel(t) || any(t_th ~= t)
        th_sync = interp1(t_th, th_deg, t, 'linear', 'extrap');
    end

    if max(abs(th_deg)) > 90
        warning('Robot tipped over at theta0 = %g deg (max |theta| = %.1f deg).', ...
            th0, max(abs(th_deg)));
    end

    unsettled = find(abs(x) > 0.002 | abs(th_sync) > 0.2, 1, 'last');
    if isempty(unsettled), t_rec = 0; else, t_rec = t(unsettled); end

    results(i).InitAngle_deg   = th0;
    results(i).MaxPosDev_mm    = max(abs(x)) * 1000;
    results(i).MaxPitchDev_deg = max(abs(th_deg));
    results(i).RecoveryTime_s  = t_rec;
    results(i).PeakTorque_Nm   = max(abs(u));
    results(i).ControlEffort   = trapz(t_u, u.^2);

    lbl = sprintf('\\theta_0 = %g^\\circ', th0);
    ls  = lineStyles{mod(i-1, numel(lineStyles)) + 1};
    c   = colors(mod(i-1, size(colors,1)) + 1, :);

    figure(fig_x); hold on; grid on;
    plot(t, x * 1000, 'LineWidth', 1.7, 'Color', c, 'LineStyle', ls, 'DisplayName', lbl);

    figure(fig_th); hold on; grid on;
    plot(t_th, th_deg, 'LineWidth', 1.7, 'Color', c, 'LineStyle', ls, 'DisplayName', lbl);

    figure(fig_u); hold on; grid on;
    plot(t_u, u, 'LineWidth', 1.7, 'Color', c, 'LineStyle', ls, 'DisplayName', lbl);

    figure(fig_comb);
    subplot(3,1,1); hold on; grid on;
    plot(t, x * 1000, 'LineWidth', 1.6, 'Color', c, 'LineStyle', ls, 'DisplayName', lbl);
    ylabel('Position x [mm]'); title('Cascaded PID: Initial Pitch Recovery (x_{ref} = 0, 2 kg)');
    subplot(3,1,2); hold on; grid on;
    plot(t_th, th_deg, 'LineWidth', 1.6, 'Color', c, 'LineStyle', ls);
    ylabel('Pitch \theta [deg]');
    subplot(3,1,3); hold on; grid on;
    plot(t_u, u, 'LineWidth', 1.6, 'Color', c, 'LineStyle', ls);
    ylabel('Torque u [N\cdot m]'); xlabel('Time [s]');
end

set_param(intBlk, 'InitialCondition', '[0; 0; 0; 0]'); % Reset state

specs = {
    fig_x,  'Position x [mm]',    'Cascaded PID Pitch Recovery (2 kg): Cart Position x(t)',   'northeast', 'PID_PitchRecovery_x.png';
    fig_th, 'Pitch \theta [deg]', 'Cascaded PID Pitch Recovery (2 kg): Pitch Angle \theta(t)', 'northeast', 'PID_PitchRecovery_Theta.png';
    fig_u,  'Torque u [N\cdot m]','Cascaded PID Pitch Recovery (2 kg): Control Torque u(t)',  'southeast', 'PID_PitchRecovery_u.png';
};
for k = 1:3
    fig = specs{k,1}; ax = fig.CurrentAxes;
    xlabel(ax, 'Time [s]'); ylabel(ax, specs{k,2}); title(ax, specs{k,3});
    set(ax, 'Color', 'w', 'XColor', 'k', 'YColor', 'k', 'GridColor', [0.75 0.75 0.75], 'GridAlpha', 0.6);
    ax.Title.Color = 'k';
    lgd = legend(ax, 'Location', specs{k,4});
    set(lgd, 'Color', 'w', 'TextColor', 'k', 'EdgeColor', [0.6 0.6 0.6]);
    exportgraphics(fig, fullfile('Figures', specs{k,5}), 'Resolution', 300, 'BackgroundColor', 'white');
end

subplot(3,1,1); lgd = legend('Location', 'northeast');
set(lgd, 'Color', 'w', 'TextColor', 'k', 'EdgeColor', [0.6 0.6 0.6]);
axList = findall(fig_comb, 'Type', 'axes');
set(axList, 'Color', 'w', 'XColor', 'k', 'YColor', 'k', 'GridColor', [0.75 0.75 0.75], 'GridAlpha', 0.6);
for k = 1:numel(axList), axList(k).Title.Color = 'k'; end
exportgraphics(fig_comb, 'Figures/PID_PitchRecovery_Combined.png', 'Resolution', 300, 'BackgroundColor', 'white');

PID_PitchRecovery = struct2table(results);
disp(PID_PitchRecovery);
writetable(PID_PitchRecovery, 'Figures/PID_PitchRecovery_Metrics.csv');