% Reference data for tests/test_arm_kinematics.py: runs the teammate's real CRS_FK.m.
% Run from this repo's root (MATLAB R2026b, headless):
%   matlab -batch "run('tools/gen_fk_reference.m')"
% Needs the ME470 repo next to this one (../ME470, "ME470 Control Math").
root = fileparts(fileparts(mfilename('fullpath')));      % this repo (run() cd's into tools/)
addpath(fullfile(root, '..', 'ME470', 'ME470 Control Math'));
rng(470);
a = [0.074048, 0.616];
d = [0.141675 + 0.0127, 0.184, 0.141];
n = 100;
Q = (rand(n, 6) - 0.5) * 2 * pi;     % +-180 deg, all joints
Q(1, :) = 0;                          % zero pose first
out = zeros(n, 6 + 16);
for k = 1:n
    FK = CRS_FK(Q(k, :)', a, d);
    H = FK.H0_6;
    H(1:3, 4) = H(1:3, 4) * 1000;    % metres -> mm
    out(k, :) = [Q(k, :), reshape(H', 1, [])];
end
writematrix(out, fullfile(root, 'tests', 'data', 'crs_fk_reference.csv'));
fprintf('wrote %d poses\n', n);
