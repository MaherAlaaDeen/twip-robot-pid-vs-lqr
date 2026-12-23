function p = getRobotParams(m_L, sat)
if nargin < 1, m_L = 0; end
if nargin < 2, sat = false; end

M0 = 1.50; l0 = 0.15; l_L = 0.30;
Ip0 = (1/3) * M0 * l0^2;

% Total chassis + payload mass:
p.M   = M0 + m_L;
% Weighted-average CoM height:
p.l   = (M0 * l0 + m_L * l_L) / p.M;
% Parallel Axis Theorem for combined inertia:
p.I_p = Ip0 + M0 * (p.l - l0)^2 + m_L * (l_L - p.l)^2;

p.m_w = 0.15;
p.r   = 0.05;
p.I_w = 0.5 * p.m_w * p.r^2;
p.g   = 9.81;

p.tau_max = 1.50;
p.sat     = sat;
end