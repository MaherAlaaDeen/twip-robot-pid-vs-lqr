modelName = 'LQR_Observer';
theta0_deg = [5, 10, 15];
m_load = 2; % Back to nominal payload
assignin('base', 'm_load', m_load);

figure('Name', 'Initial Pitch Angle Recovery', 'Color', 'w', 'Position', [100 100 900 720]);
colors = ['b', 'r', 'm'];

for i = 1:length(theta0_deg)
    th0 = theta0_deg(i);
    % Set plant integrator initial condition
    set_param([modelName '/Integrator'], 'InitialCondition', sprintf('[0; 0; deg2rad(%d); 0]', th0));

    simOut = sim(modelName, 'StopTime', '5');

    t  = simOut.logsout.getElement('x').Values.Time;
    x  = squeeze(simOut.logsout.getElement('x').Values.Data);
    th = rad2deg(squeeze(simOut.logsout.getElement('Theta').Values.Data));
    u  = squeeze(simOut.logsout.getElement('u').Values.Data);
    u_t = simOut.logsout.getElement('u').Values.Time;

    subplot(3,1,1); hold on; grid on;
    plot(t, x, 'LineWidth', 1.6, 'Color', colors(i), 'DisplayName', sprintf('\\theta_0 = %d^\\circ', th0));
    ylabel('Position x [m]'); title('LQR + Observer: Initial Pitch Recovery (x_{ref} = 0)');

    subplot(3,1,2); hold on; grid on;
    plot(t, th, 'LineWidth', 1.6, 'Color', colors(i), 'DisplayName', sprintf('\\theta_0 = %d^\\circ', th0));
    ylabel('Pitch \\theta [deg]');

    subplot(3,1,3); hold on; grid on;
    plot(u_t, u, 'LineWidth', 1.6, 'Color', colors(i), 'DisplayName', sprintf('\\theta_0 = %d^\\circ', th0));
    ylabel('Torque u [N\\cdotm]'); xlabel('Time [s]');
end
subplot(3,1,1); legend('Location', 'best');