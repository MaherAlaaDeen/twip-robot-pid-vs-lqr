%% Cascaded PID: Fixed-Gain Payload Sweep (0, 1, 2, 3 kg) — Nonlinear Plant
clearvars -except A B C_all D_all; clc;

modelName = 'Cascade_Control_PID';   % <-- Change to your actual .slx filename (no .slx)
payloads  = [0, 1, 2, 3];
t_step    = 1.0;
x_target  = 0.5;
stopTime  = '10';

% Fallback so the top linearized branch compiles even in a fresh workspace
if ~exist('A', 'var') || ~exist('B', 'var')
    p_tune = getRobotParams(2);
    [A, B] = linearizeCentralDiff(@robotDynamics, zeros(4,1), 0, p_tune);
    C_all  = eye(4);
    D_all  = zeros(4,1);
end

if ~exist('Figures', 'dir'), mkdir('Figures'); end

% High-contrast colors on white background (0, 1, 2 Nominal, 3 kg)
colors = [
    0.00, 0.35, 0.85;   % 0 kg (Blue)
    0.85, 0.25, 0.10;   % 1 kg (Red-Orange)
    0.05, 0.05, 0.05;   % 2 kg Nominal (Black)
    0.55, 0.15, 0.75    % 3 kg (Purple)
];
lineStyles = {'-', '-', '-', '--'};

fig_x    = figure('Color', 'w', 'Position', [80,  100, 880, 460]);
fig_th   = figure('Color', 'w', 'Position', [110, 130, 880, 460]);
fig_u    = figure('Color', 'w', 'Position', [140, 160, 880, 460]);
fig_comb = figure('Color', 'w', 'Position', [170,  60, 920, 740]);

results = struct();

for i = 1:numel(payloads)
    m_load = payloads(i);
    assignin('base', 'm_load', m_load);

    simOut = sim(modelName, 'StopTime', stopTime, ...
        'SignalLogging', 'on', 'SignalLoggingName', 'logsout');

    sx  = simOut.logsout.getElement('x').Values;
    sth = simOut.logsout.getElement('Theta').Values;
    su  = simOut.logsout.getElement('u').Values;

    t    = sx.Time;
    x    = squeeze(sx.Data);
    t_th = sth.Time;
    th   = rad2deg(squeeze(sth.Data));
    t_u  = su.Time;
    u    = squeeze(su.Data);

    idx    = t >= t_step;
    idx_th = t_th >= t_step;
    idx_u  = t_u >= t_step;

    info = stepinfo(x(idx), t(idx) - t_step, x_target);

    results(i).Payload_kg     = m_load;
    results(i).RiseTime_s     = info.RiseTime;
    results(i).SettlingTime_s = info.SettlingTime;
    results(i).Overshoot_pct  = info.Overshoot;
    results(i).Undershoot_mm  = max(0, -min(x(idx))) * 1000;
    results(i).MaxPitch_deg   = max(abs(th(idx_th)));
    results(i).PeakTorque_Nm  = max(abs(u(idx_u)));
    results(i).ControlEffort  = trapz(t_u, u.^2);

    if m_load == 2
        lbl = '2 kg (Nominal)';
    else
        lbl = sprintf('%d kg', m_load);
    end

    figure(fig_x); hold on; grid on;
    plot(t, x, 'LineWidth', 1.7, 'Color', colors(i,:), 'LineStyle', lineStyles{i}, 'DisplayName', lbl);

    figure(fig_th); hold on; grid on;
    plot(t_th, th, 'LineWidth', 1.7, 'Color', colors(i,:), 'LineStyle', lineStyles{i}, 'DisplayName', lbl);

    figure(fig_u); hold on; grid on;
    plot(t_u, u, 'LineWidth', 1.7, 'Color', colors(i,:), 'LineStyle', lineStyles{i}, 'DisplayName', lbl);

    figure(fig_comb);
    subplot(3,1,1); hold on; grid on;
    plot(t, x, 'LineWidth', 1.7, 'Color', colors(i,:), 'LineStyle', lineStyles{i}, 'DisplayName', lbl);
    ylabel('Position x [m]'); title('Cascaded PID Payload Sweep (0–3 kg)');
    subplot(3,1,2); hold on; grid on;
    plot(t_th, th, 'LineWidth', 1.7, 'Color', colors(i,:), 'LineStyle', lineStyles{i});
    ylabel('Pitch \theta [deg]');
    subplot(3,1,3); hold on; grid on;
    plot(t_u, u, 'LineWidth', 1.7, 'Color', colors(i,:), 'LineStyle', lineStyles{i});
    ylabel('Torque u [N\cdot m]'); xlabel('Time [s]');
end

yline(fig_x.CurrentAxes, x_target, 'k:', 'LineWidth', 1.1, 'HandleVisibility', 'off');

figure(fig_comb);
subplot(3,1,1);
yline(x_target, 'k:', 'LineWidth', 1.1, 'HandleVisibility', 'off');

specs = {
    fig_x,  'Position x [m]',     'Cascaded PID Payload Sweep (0–3 kg): Cart Position x(t)',   'southeast', 'Fig12_PID_PayloadSweep_x.png';
    fig_th, 'Pitch \theta [deg]',  'Cascaded PID Payload Sweep (0–3 kg): Pitch Angle \theta(t)', 'northeast', 'Fig13_PID_PayloadSweep_Theta.png';
    fig_u,  'Torque u [N\cdot m]', 'Cascaded PID Payload Sweep (0–3 kg): Control Torque u(t)',  'southeast', 'Fig14_PID_PayloadSweep_u.png';
};

for k = 1:3
    fig = specs{k,1};
    ax  = fig.CurrentAxes;
    xlabel(ax, 'Time [s]');
    ylabel(ax, specs{k,2});
    title(ax, specs{k,3});
    set(ax, 'Color', 'w', 'XColor', 'k', 'YColor', 'k', 'GridColor', [0.75 0.75 0.75], 'GridAlpha', 0.6);
    ax.Title.Color = 'k';
    lgd = legend(ax, 'Location', specs{k,4});
    set(lgd, 'Color', 'w', 'TextColor', 'k', 'EdgeColor', [0.6 0.6 0.6]);
    exportgraphics(fig, fullfile('Figures', specs{k,5}), 'Resolution', 300, 'BackgroundColor', 'white');
end

figure(fig_comb);
subplot(3,1,1);
lgd = legend('Location', 'southeast');
set(lgd, 'Color', 'w', 'TextColor', 'k', 'EdgeColor', [0.6 0.6 0.6]);
axList = findall(fig_comb, 'Type', 'axes');
set(axList, 'Color', 'w', 'XColor', 'k', 'YColor', 'k', 'GridColor', [0.75 0.75 0.75], 'GridAlpha', 0.6);
for k = 1:numel(axList), axList(k).Title.Color = 'k'; end
exportgraphics(fig_comb, fullfile('Figures', 'PID_PayloadSweep_Combined.png'), 'Resolution', 300, 'BackgroundColor', 'white');

PID_PayloadSweep = struct2table(results);
disp(PID_PayloadSweep);
writetable(PID_PayloadSweep, 'Figures/PID_PayloadSweep_Metrics.csv');

% Restore nominal payload
m_load = 2;
assignin('base', 'm_load', m_load);