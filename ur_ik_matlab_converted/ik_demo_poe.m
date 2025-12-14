%% ik_demo_poe.m
% Small sanity check for the PoE FK/IK pair.
% Requires: urFwdKin.m, urInverseKin_POE.m, selectBestIk_POE.m

robotType = 'ur5';

% A random joint configuration (keep within a reasonable range)
q0 = deg2rad([10; -70; 80; -40; 60; 20]);

% Forward kinematics
g = urFwdKin(q0, robotType);

% Inverse kinematics
qs = urInverseKin_POE(g, robotType);

fprintf('Found %d IK solutions\n', size(qs,2));

% Pick the one closest to q0
qBest = selectBestIk_POE(qs, q0);

% Verify
gBest = urFwdKin(qBest, robotType);
posErr = norm(g(1:3,4) - gBest(1:3,4));
rotErr = norm(g(1:3,1:3) - gBest(1:3,1:3), 'fro');

fprintf('posErr = %.3e (m), rotErr(Fro) = %.3e\n', posErr, rotErr);
