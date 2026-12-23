%% LQR + Observer: Impulse Disturbance Rejection Across Payloads (0, 1, 2, 3 kg)
modelName = 'LQR_Observer';
payloads  = [0, 1, 2, 3];
t_dist    = 1.0;   % Impulse onset time (s)

% Ensure clean initial state & zero position step
set_param([modelName '/Integrator'], 'InitialCondition', '[0; 0; 0; 0]');

results = struct();
colors  = lines(length(payloads));

figure('Name', 'LQR + Observer Disturbance Rejection', 'Color', 'w', 'Position', [100 100 900 720]);

for i = 1:length(payloads)
    m_load = payloads(i);
    assignin('base', 'm_load', m_load);

    simOut = sim(modelName, 'StopTime', '5');

    sig_x     = simOut.logsout.getElement('x').Values;
    sig_theta = simOut.logsout.getElement('Theta').Values;
    sig_u     = simOut.logsout.getElement('u').Values;

    t  = sig_x.Time;
    x  = squeeze(sig_x.Data);
    th = rad2deg(squeeze(sig_theta.Data));
    u  = interp1(sig_u.Time, squeeze(sig_u.Data), t, 'previous', 'extrap');

    idx = t >= t_dist;
    t_post = t(idx);
    x_post = x(idx);
    th_post = th(idx);

    % Recovery settling time (within 2 mm of x = 0 and 0.2 deg of theta = 0)
    unsettled = find(abs(x_post) > 0.002 | abs(th_post) > 0.2, 1, 'last');
    t_rec = t_post(unsettled) - t_dist;

    results(i).Payload_kg      = m_load;
    results(i).MaxPosDev_mm    = max(abs(x_post)) * 1000;
    results(i).MaxPitchDev_deg = max(abs(th_post));
    results(i).RecoveryTime_s  = t_rec;
    results(i).PeakTorque_Nm   = max(abs(u(idx)));
    results(i).ControlEffort   = trapz(t, u.^2);

    lbl = sprintf('%d kg%s', m_load, tern(m_load == 2, ' (Nominal)', ''));

    subplot(3,1,1); hold on; grid on;
    plot(t, x * 1000, 'LineWidth', 1.6, 'Color', colors(i,:), 'DisplayName', lbl);
    ylabel('Position x [mm]'); title('LQR + Observer: 0.8 N\cdotm Impulse Disturbance Rejection');

    subplot(3,1,2); hold on; grid on;
    plot(t, th, 'LineWidth', 1.6, 'Color', colors(i,:), 'DisplayName', lbl);
    ylabel('Pitch \theta [deg]');

    subplot(3,1,3); hold on; grid on;
    plot(t, u, 'LineWidth', 1.6, 'Color', colors(i,:), 'DisplayName', lbl);
    ylabel('Controller u [N\cdotm]'); xlabel('Time [s]');
end

subplot(3,1,1); legend('Location', 'best');
disp(struct2table(results));

function out = tern(cond, a, b)
if cond, out = a; else, out = b; end
end