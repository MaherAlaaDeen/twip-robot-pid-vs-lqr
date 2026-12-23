%% Initialize LQR + Luenberger Observer for Simulink (2 kg Payload)
p = getRobotParams(2);
[A, B] = linearizeCentralDiff(@robotDynamics, zeros(4,1), 0, p);
C = [1 0 0 0; 
    0 0 1 0];   % Measured outputs: x and theta

%% 1. LQR State-Feedback Gain K
Q = diag([15, 1, 40, 2]);
R = 1.0;
K = lqr(A, B, Q, R);

%% 2. Feedforward Reference Gain N_bar (zero steady-state error on x)
sys_cl = ss(A - B*K, B, [1 0 0 0], 0);
N_bar  = 1 / dcgain(sys_cl);

%% 3. Luenberger Observer Gain L (4-5x faster than dominant physical modes)
obs_poles = [-35; -40; -45; -50];
L         = place(A', C', obs_poles)';

A_obs = A - L*C;
B_obs = [B, L];        % Inputs: [u; x; theta]
C_obs = eye(4);        % Outputs: x_hat (4x1)
D_obs = zeros(4, 3);

%% 4. Console Verification
fprintf('LQR Gain K:        [%.3f, %.3f, %.3f, %.3f]\n', K);
fprintf('Feedforward N_bar: %.3f\n', N_bar);
fprintf('\n--- Closed-Loop LQR Poles ---\n');
disp(eig(A - B*K));
fprintf('--- Observer Gain Matrix L (4x2) ---\n');
disp(L);