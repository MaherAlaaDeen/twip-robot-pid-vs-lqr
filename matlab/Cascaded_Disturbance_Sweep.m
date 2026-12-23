%% Cascaded PID: 0.8 N*m Impulse Disturbance Sweep (0-3 kg) — Nonlinear Plant
clearvars -except A B C_all D_all; clc;

modelName = 'Cascade_Control_PID';
payloads  = [0, 1, 2, 3];
t_dist    = 1.0;
stopTime  = '5';     % Bump to '8' or '10' if tail remains above +/-2 mm at 5 s

if ~exist('A', 'var') || ~exist('B', 'var')
    p_tune = getRobotParams(2);
    [A, B] = linearizeCentralDiff(@robotDynamics, zeros(4,1), 0, p_tune);
    C_all  = eye(4);
    D_all  = zeros(4,1);
end
if ~exist('Figures', 'dir'), mkdir('Figures'); end

load_system(modelName);
intBlocks = find_system(modelName, 'SearchDepth', 1, 'BlockType', 'Integrator');
if numel(intBlocks) ~= 1
    error('Expected 1 top-level Integrator block, found %d.', numel(intBlocks));
end
set_param(intBlocks{1}, 'InitialCondition', '[0; 0; 0; 0]');

colors = [
    0.00, 0.35, 0.85;   % 0 kg
    0.85, 0.25, 0.10;   % 1 kg
    0.05, 0.05, 0.05;   % 2 kg (Nominal)
    0.55, 0.15, 0.75    % 3 kg
];
lineStyles = {'-', '-', '-', '--'};

fig_comb = figure('Color', 'w', 'Position', [120, 60, 920, 740]);
results  = struct();

for i = 1:numel(payloads)
    m_load = payloads(i);
    assignin('base', 'm_load', m_load);
    simOut = sim(modelName, 'StopTime', stopTime, ...
        'SignalLogging', 'on', 'SignalLoggingName', 'logsout');

    sx  = simOut.logsout.getElement('x').Values;
    sth = simOut.logsout.getElement('Theta').Values;
    su  = simOut.logsout.getElement('u').Values;

    t    = sx.Time;   x      = squeeze(sx.Data);
    t_th = sth.Time;  th_deg = rad2deg(squeeze(sth.Data));
    t_u  = su.Time;   u      = squeeze(su.Data);

    idx    = t >= t_dist;
    idx_th = t_th >= t_dist;
    idx_u  = t_u >= t_dist;

    t_post  = t(idx);
    x_post  = x(idx);
    th_sync = th_deg;
    if numel(t_th) ~= numel(t) || any(t_th ~= t)
        th_sync = interp1(t_th, th_deg, t, 'linear', 'extrap');
    end
    th_post = th_sync(idx);

    if max(abs(th_deg(idx_th))) > 90
        warning('Robot tipped over at m_load = %d kg (max |theta| = %.1f deg).', ...
            m_load, max(abs(th_deg(idx_th))));
    end

    unsettled = find(abs(x_post) > 0.002 | abs(th_post) > 0.2, 1, 'last');
    if isempty(unsettled), t_rec = 0; else, t_rec = t_post(unsettled) - t_dist; end

    results(i).Payload_kg      = m_load;
    results(i).MaxPosDev_mm    = max(abs(x_post)) * 1000;
    results(i).MaxPitchDev_deg = max(abs(th_deg(idx_th)));
    results(i).RecoveryTime_s  = t_rec;
    results(i).PeakTorque_Nm   = max(abs(u(idx_u)));
    results(i).ControlEffort   = trapz(t_u, u.^2);

    if m_load == 2, lbl = '2 kg (Nominal)'; else, lbl = sprintf('%d kg', m_load); end

    figure(fig_comb);

    subplot(3,1,1); hold on; grid on;
    plot(t, x * 1000, 'LineWidth', 1.7, 'Color', colors(i,:), 'LineStyle', lineStyles{i}, 'DisplayName', lbl);

    subplot(3,1,2); hold on; grid on;
    plot(t_th, th_deg, 'LineWidth', 1.7, 'Color', colors(i,:), 'LineStyle', lineStyles{i});

    subplot(3,1,3); hold on; grid on;
    plot(t_u, u, 'LineWidth', 1.7, 'Color', colors(i,:), 'LineStyle', lineStyles{i});
end

figure(fig_comb);

subplot(3,1,1);
ylabel('Position x [mm]');
title('Cascaded PID: 0.8 N\cdot m Impulse Rejection (0–3 kg)');
lgd = legend('Location', 'southeast');
set(lgd, 'Color', 'w', 'TextColor', 'k', 'EdgeColor', [0.6 0.6 0.6]);

subplot(3,1,2);
ylabel('Pitch \theta [deg]');

subplot(3,1,3);
ylabel('Controller u [N\cdot m]');
xlabel('Time [s]');

axList = findall(fig_comb, 'Type', 'axes');
set(axList, 'Color', 'w', 'XColor', 'k', 'YColor', 'k', ...
    'GridColor', [0.75 0.75 0.75], 'GridAlpha', 0.6);
for k = 1:numel(axList)
    axList(k).Title.Color = 'k';
end

exportgraphics(fig_comb, fullfile('Figures', 'PID_DisturbanceSweep_Combined.png'), ...
    'Resolution', 300, 'BackgroundColor', 'white');

PID_DisturbanceSweep = struct2table(results);
disp(PID_DisturbanceSweep);
writetable(PID_DisturbanceSweep, 'Figures/PID_DisturbanceSweep_Metrics.csv');
m_load = 2; assignin('base', 'm_load', m_load);