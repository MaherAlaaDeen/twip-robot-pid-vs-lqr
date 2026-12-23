%% LQR + Luenberger Observer: Payload Mass Sweep (0, 1, 2, 3 kg)
modelName = 'LQR_Observer';
payloads  = [0, 1, 2, 3];
t_step    = 1.0;   % Step onset time (s)
x_target  = 0.5;   % Target cart displacement (m)

results = struct();
colors  = lines(length(payloads));

figure('Name', 'LQR + Observer Payload Sweep', 'Color', 'w', 'Position', [100 100 900 720]);

for i = 1:length(payloads)
    m_load = payloads(i);
    assignin('base', 'm_load', m_load);

    simOut = sim(modelName, 'StopTime', '10');

    sig_x     = simOut.logsout.getElement('x').Values;
    sig_theta = simOut.logsout.getElement('Theta').Values;
    sig_u     = simOut.logsout.getElement('u').Values;

    t  = sig_x.Time;
    x  = squeeze(sig_x.Data);
    th = squeeze(sig_theta.Data);
    u  = interp1(sig_u.Time, squeeze(sig_u.Data), t, 'previous', 'extrap');

    % Post-step window (t >= 1.0 s) for step metrics
    idx    = t >= t_step;
    t_post = t(idx) - t_step;
    x_post = x(idx);
    info   = stepinfo(x_post, t_post, x_target);

    results(i).Payload_kg     = m_load;
    results(i).RiseTime_s     = info.RiseTime;
    results(i).SettlingTime_s = info.SettlingTime;
    results(i).Overshoot_pct  = info.Overshoot;
    results(i).Undershoot_mm  = abs(min(x_post)) * 1000;
    results(i).MaxPitch_deg   = max(abs(rad2deg(th(idx))));
    results(i).PeakTorque_Nm  = max(abs(u(idx)));
    results(i).ControlEffort  = trapz(t, u.^2);

    lbl = sprintf('%d kg%s', m_load, tern(m_load == 2, ' (Nominal)', ''));

    subplot(3,1,1); hold on; grid on;
    plot(t, x, 'LineWidth', 1.6, 'Color', colors(i,:), 'DisplayName', lbl);
    ylabel('Position x [m]'); title('LQR + Observer Payload Sweep (0.5 m Step)');

    subplot(3,1,2); hold on; grid on;
    plot(t, rad2deg(th), 'LineWidth', 1.6, 'Color', colors(i,:), 'DisplayName', lbl);
    ylabel('Pitch \theta [deg]');

    subplot(3,1,3); hold on; grid on;
    plot(t, u, 'LineWidth', 1.6, 'Color', colors(i,:), 'DisplayName', lbl);
    ylabel('Torque u [N\cdotm]'); xlabel('Time [s]');
end

subplot(3,1,1); legend('Location', 'southeast');
subplot(3,1,2); ylim([-5 10]);
subplot(3,1,3); ylim([-1.7 0.5]);

% Print formatted metrics table
T_metrics = struct2table(results);
disp(T_metrics);

function out = tern(cond, a, b)
if cond, out = a; else, out = b; end
end