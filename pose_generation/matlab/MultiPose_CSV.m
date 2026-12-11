% CSV Multipose Write

% Copied from github.com/alannaping/ME470 (ME470 Control Math/), see ../README.md.
% Change from the original: `clear;` wiped obj_dist / filename set before running, so the
% defaults below were always used. Now only other variables are cleared.
clearvars -except obj_dist filename

% there are 6 poses for each size

if ~exist('obj_dist', 'var'), obj_dist = 0.7; end   % object centre distance (m); set before running
if ~exist('filename', 'var'), filename = sprintf('Poses_%gm.csv', obj_dist); end
size_min  = 1;
size_max  = 11;
size_step = 0.5;

if isfile(filename), delete(filename); end      % start fresh every run

writecell({'size_in','pose','q1_deg','q2_deg','q3_deg','q4_deg','q5_deg','q6_deg'}, filename);

for box_in = size_min:size_step:size_max
    poses = Sphere_MultiPose(box_in, obj_dist);        % 6 x N
    n     = size(poses,1);
    block = [box_in*ones(n,1), (1:n)', poses];
    writematrix(block, filename, 'WriteMode', 'append');
    fprintf('%.1f inch poses complete (%d poses)\n', box_in, n);
end

fprintf('Pose calculations complete (min: %.1f in, max: %.1f in, step: %.1f in), see %s\n', ...
    size_min, size_max, size_step, filename);