function dx = robotDynamics(~, x, u, p)
xd = x(2); th = x(3); thd = x(4);

% x is the 4x1 state vector, u is motor torque tau_m, and p is the parameter struct.
% x = [x xd theta thetad]'
% If p.sat is true, clamp u between -p.tau_max and +p.tau_max using nested min/max

if p.sat
    u = max(min(u, p.tau_max), -p.tau_max);
end

M_mat = [p.M + 2*p.m_w + 2*p.I_w/p.r^2,  p.M*p.l*cos(th);
    p.M*p.l*cos(th),                p.I_p + p.M*p.l^2];

rhs = [2*u/p.r + p.M*p.l*thd^2*sin(th);
    -2*u     + p.M*p.g*p.l*sin(th)];

qdd = M_mat \ rhs;
dx  = [xd; qdd(1); thd; qdd(2)];
end