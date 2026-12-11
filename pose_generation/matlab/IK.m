function [q, fval, exitflag] = IK(p_pref, c, R, q_init, a, d, cam_axis, verbose)
% IK  (6-DOF, sphere scanning)
%
% Solves all six joints so that the camera
%   1. sits at p_pref (projected onto the sphere of radius R about c), and
%   2. looks at the sphere center c along cam_axis (axis expressed in frame 6).
%
% Camera roll about its own viewing axis is left free (position 3 + pointing 2
% = 5 constraints for 6 joints), so a weak pull toward q_init picks a
% sensible roll / wrist configuration.
%
% INPUT:
%   p_pref   - desired camera position (3x1); projected onto the sphere
%   c        - sphere center (3x1)
%   R        - sphere radius (m)
%   q_init   - initial joint configuration (6x1)
%   a, d     - DH link parameters
%   cam_axis - camera viewing axis in frame 6 (default [1;0;0])
%   verbose  - print a report (default true)
%
% OUTPUT:
%   q        - 6x1 joint angles
%   fval     - final residual vector
%   exitflag - 1 if a valid solution was found, -1 otherwise

if nargin < 9, cam_offset = [0.03925; 0; 0]; end   % not used: FK's default offset applies
if nargin < 8, verbose = true; end
if nargin < 7 || isempty(cam_axis), cam_axis = [1;0;0]; end

c        = c(:);
p_pref   = p_pref(:);
cam_axis = cam_axis(:)/norm(cam_axis);

% Force the target onto the sphere surface
p_target = c + R*(p_pref - c)/norm(p_pref - c);

%% ================================================================
% Solver options and joint limits
% ================================================================

options = optimoptions('lsqnonlin','Display','off', ...
    'FunctionTolerance',1e-12,'StepTolerance',1e-12, ...
    'OptimalityTolerance',1e-12,'MaxIterations',2000, ...
    'MaxFunctionEvaluations',20000);

% JOINT LIMITS 
% NOTE: should be defined the same as the physical robot arm 
q_min = [-90*pi/180; -65*pi/180; -95*pi/180; -180*pi/180; -95*pi/180; -180*pi/180];
q_max = [90*pi/180; 85*pi/180; 95*pi/180; 180*pi/180; 95*pi/180; 180*pi/180];

q_init = q_init(:);
if numel(q_init) ~= 6
    error('q_init must contain six joint angles.');
end
q_init = max(q_min, min(q_max, q_init));

%% ================================================================
% Initial guesses (arm branches x wrist branches)
% ================================================================

q1_seed = atan2(p_target(2), p_target(1));

arm_cfgs = [
    q_init(2:4)';
    -pi/3, -pi/2,  pi/2;
    -pi/3,  pi/2, -pi/2;
     pi/3, -pi/2,  pi/2;
     pi/3,  pi/2, -pi/2;
     0,     0,     0;
    -pi/4,  pi/4, -pi/2;
     pi/4, -pi/4,  pi/2
];

wrist_cfgs = [
    q_init(5), q_init(6);
    pi/3,  0;
   -pi/3,  0
];

initial_guesses = q_init';   % try the raw initial configuration first
for i = 1:size(arm_cfgs,1)
    for j = 1:size(wrist_cfgs,1)
        initial_guesses = [initial_guesses; ...
            q1_seed, arm_cfgs(i,:), wrist_cfgs(j,:)]; %#ok<AGROW>
    end
end

%% ================================================================
% Try initial guesses
% ================================================================

best_resnorm = Inf;
best_q = [];

solutions = zeros(0,6);
errors = [];
elbow_heights = [];

for k = 1:size(initial_guesses,1)

    q_guess = max(q_min, min(q_max, initial_guesses(k,:)'));

    [q_test,resnorm,~,flag] = lsqnonlin( ...
        @(x) IK_error(x,p_target,c,a,d,cam_axis,q_init), ...
        q_guess, q_min, q_max, options);

    fk = FK(q_test,a,d,cam_axis);

    v = c - fk.cam_pos;
    pos_err = norm(fk.cam_pos - p_target);
    ang_err = acos(max(-1,min(1,dot(fk.cam_dir/norm(fk.cam_dir), v/norm(v)))));

    if resnorm < best_resnorm
        best_resnorm = resnorm;
        best_q = q_test;
    end

    valid = flag > 0 && pos_err < 1e-3 && ang_err < deg2rad(1);

    if valid
        elbow_height = fk.O0_2(3) - fk.O0_1(3);

        solutions     = [solutions; q_test'];      %#ok<AGROW>
        errors        = [errors; resnorm];         %#ok<AGROW>
        elbow_heights = [elbow_heights; elbow_height]; %#ok<AGROW>

        % Stop at the first valid upper-arm solution (keeps sweeps fast)
        if elbow_height >= 0
            break
        end
    end
end

%% ================================================================
% Select solution
% ================================================================

if ~isempty(solutions)

    up = find(elbow_heights >= 0);

    if ~isempty(up)
        [~,i] = min(errors(up));
        idx = up(i);
    else
        [~,idx] = min(errors);
        warning('IK:NoUpperArm','No upper-arm solution found.');
    end

    q = solutions(idx,:)';
    exitflag = 1;

else

    if isempty(best_q)
        q = q_init;
    else
        q = best_q;
    end
    exitflag = -1;

    warning('IK:ApproximateSolution', ...
        'No solution passed validation. Returning best approximation.');
end

%% ================================================================
% Diagnostics
% ================================================================

FKf = FK(q,a,d,cam_axis);
v = c - FKf.cam_pos;
fval = IK_error(q,p_target,c,a,d,cam_axis,q_init);

if verbose
    ang = acos(max(-1,min(1,dot(FKf.cam_dir/norm(FKf.cam_dir), v/norm(v)))));

    fprintf('\n========== CRS IK RESULTS ==========\n');
    fprintf('Joint angles (deg): '); disp(rad2deg(q'));
    fprintf('Position error:   %.4f mm\n', norm(FKf.cam_pos - p_target)*1000);
    fprintf('Distance-to-sphere error: %.4f mm\n', (norm(v)-R)*1000);
    fprintf('Pointing error:   %.4f deg\n', rad2deg(ang));
    if FKf.O0_2(3) >= FKf.O0_1(3)
        fprintf('Configuration: UPPER ARM\n');
    else
        fprintf('Configuration: LOWER ARM\n');
    end
    fprintf('Exit flag: %d\n====================================\n\n', exitflag);
end

end


%% ================================================================
% IK ERROR FUNCTION
% ================================================================

function r = IK_error(q,p_target,c,a,d,cam_axis,q_ref)

fk = FK(q,a,d,cam_axis);

p = fk.cam_pos;

% Direction from camera to sphere center
v = c - p;
u = v/norm(v);

% Camera position at the target point on the sphere
e_position = p - p_target;

% Camera viewing axis points at the sphere center
e_direction = fk.cam_dir/norm(fk.cam_dir) - u;

% Weak pull toward the initial configuration (resolves free roll)
e_reg = q - q_ref;

r = [1.0   * e_position;
     1.0   * e_direction;
     1e-3  * e_reg];

end