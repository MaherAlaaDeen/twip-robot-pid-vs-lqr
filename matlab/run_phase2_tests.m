clear; clc; close all;

% Load the robot with 0 kg payload
p0 = getRobotParams(0);

% 1. Linearized state-space model
[A, B] = linearizeCentralDiff(@robotDynamics, zeros(4,1), 0, p0);
C = [1 0 0 0; 0 0 1 0];
sys = ss(A, B, C, zeros(2,1));

% 2. Open-loop poles and transmission zeros
poles    = eig(A)
zeros_x  = tzero(sys(1))
zeros_th = tzero(sys(2))

figure('Name', 'Pole-Zero Map');
pzmap(sys(1), 'b', sys(2), 'r'); grid on;
title('Open-Loop Pole-Zero Map (0 kg Payload)');
legend('X(s)/U(s) [Position]', '\Theta(s)/U(s) [Tilt]', 'Location', 'northwest');

% 3. Linear vs. nonlinear error (1 deg initial tilt)
t  = linspace(0, 0.65, 400);
x0 = [0; 0; deg2rad(1); 0];

[~, X_nl]  = ode45(@(t,x) robotDynamics(t, x, 0, p0), t, x0);
[Y_lin, ~] = initial(ss(A, B, eye(4), zeros(4,1)), x0, t);

err_theta_deg = rad2deg(X_nl(:,3) - Y_lin(:,3));
fprintf('Max tilt error at t = %.2f s: %.3f deg\n', t(end), max(abs(err_theta_deg)));

figure('Name', 'Linear vs. Nonlinear Response');
plot(t, rad2deg(X_nl(:,3)), 'r-', t, rad2deg(Y_lin(:,3)), 'k--', 'LineWidth', 1.6); grid on;
title('Linear vs. Nonlinear Open-Loop Fall (1^\circ Initial Tilt)');
xlabel('Time [s]'); ylabel('\theta [deg]');
legend('Nonlinear', 'Linear', 'Location', 'northwest');

% 4. Controllability and observability
C_gyro = [1 0 0 0; 0 0 1 0; 0 0 0 1]; % [x; theta; theta_dot]

Co      = ctrb(A, B);
Ob_noG  = obsv(A, C);      % Without gyro: [x; theta]
Ob_gyro = obsv(A, C_gyro); % With gyro:    [x; theta; theta_dot]

fprintf('Controllability rank           : %d / 4 (min svd: %.3e)\n', rank(Co),      min(svd(Co)));
fprintf('Observability [x, th] rank     : %d / 4 (min svd: %.3e)\n', rank(Ob_noG),  min(svd(Ob_noG)));
fprintf('Observability [x, th, thd] rank: %d / 4 (min svd: %.3e)\n', rank(Ob_gyro), min(svd(Ob_gyro)));

% 5. Payload sensitivity sweep (0 kg, 1 kg, 2 kg) & Pole-Zero Migration Map
payloads = [0, 1, 2];
colors   = {'b', 'm', 'r'};

fprintf('\n--- Payload Sensitivity (Poles & RHP Zeros of X(s)/U(s)) ---\n');
figure('Name', 'Payload Pole-Zero Migration'); hold on; grid on;

for k = 1:numel(payloads)
    pk = getRobotParams(payloads(k));
    [Ak, Bk] = linearizeCentralDiff(@robotDynamics, zeros(4,1), 0, pk);
    sys_x_k  = ss(Ak, Bk, [1 0 0 0], 0);

    p_k = eig(Ak);
    z_k = tzero(sys_x_k);

    fprintf('%d kg -> Unstable Pole (+p): +%.3f rad/s | RHP Zero (+z): +%.3f rad/s\n', ...
        payloads(k), max(real(p_k)), max(real(z_k)));

    plot(real(p_k), imag(p_k), [colors{k} 'x'], 'MarkerSize', 10, 'LineWidth', 2);
    plot(real(z_k), imag(z_k), [colors{k} 'o'], 'MarkerSize', 8,  'LineWidth', 1.8);
end

xline(0, 'k:'); yline(0, 'k:');
xlim([-15, 15]); ylim([-4, 4]);
title('Open-Loop Poles (x) & Position Zeros (o) Across Payload (0–2 kg)');
xlabel('Real Axis [rad/s]'); ylabel('Imaginary Axis [rad/s]');
legend('Poles (0 kg)', 'Zeros (0 kg)', 'Poles (1 kg)', 'Zeros (1 kg)', ...
    'Poles (2 kg)', 'Zeros (2 kg)', 'Location', 'northwest');

% 6. SISO Transfer Functions for Channel 1 (Position) and Channel 2 (Tilt)
G       = minreal(tf(sys));
G_x     = G(1)   % Channel 1: X(s) / U(s)
G_theta = G(2)   % Channel 2: Theta(s) / U(s)