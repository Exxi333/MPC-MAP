function [public_vars] = init_particle_filter(read_only_vars, public_vars)

N      = 500;
limits = read_only_vars.map.limits;

% Initialize particles around known start pose (from MoCap) with small spread.
% This ensures the particle cloud centroid starts at the robot's true position,
% so any simulator visualization based on particle mean is correct from the start.
mocap = read_only_vars.mocap_pose;
if ~isempty(mocap) && ~any(isnan(mocap))
    cx = mocap(1);  cy = mocap(2);  ct = mocap(3);
    sigma_pos = 0.3;   % positional spread (m)
    sigma_ang = 0.2;   % angular spread (rad)
else
    cx = (limits(1) + limits(3)) / 2;
    cy = (limits(2) + limits(4)) / 2;
    ct = 0;
    sigma_pos = (limits(3) - limits(1)) / 4;
    sigma_ang = pi;
end

x     = cx + sigma_pos * randn(N, 1);
y     = cy + sigma_pos * randn(N, 1);
theta = ct + sigma_ang * randn(N, 1);

% Clamp to arena bounds
x = max(limits(1), min(limits(3), x));
y = max(limits(2), min(limits(4), y));

public_vars.particles = [x, y, theta];

end