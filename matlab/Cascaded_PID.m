p_tune = getRobotParams(2); % Tune on worst-case 2 kg payload
[A, B] = linearizeCentralDiff(@robotDynamics, zeros(4,1), 0, p_tune);
C_all  = eye(4);
D_all  = zeros(4,1);