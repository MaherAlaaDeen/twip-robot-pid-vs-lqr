function [A, B] = linearizeCentralDiff(f, x0, u0, p, eps)
if nargin < 5, eps = 1e-6; end
n = numel(x0);
A = zeros(n);
B = zeros(n, 1);

for j = 1:n
    d = zeros(n, 1); d(j) = eps;
    A(:, j) = (f(0, x0 + d, u0, p) - f(0, x0 - d, u0, p)) / (2*eps);
end
B = (f(0, x0, u0 + eps, p) - f(0, x0, u0 - eps, p)) / (2*eps);
end