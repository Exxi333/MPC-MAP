function [public_vars] = init_particle_filter(read_only_vars, public_vars)

N      = 500;
limits = read_only_vars.map.limits;  % [x1, y1, x2, y2]

x     = limits(1) + rand(N, 1) * (limits(3) - limits(1));
y     = limits(2) + rand(N, 1) * (limits(4) - limits(2));
theta = rand(N, 1) * 2*pi - pi;

public_vars.particles = [x, y, theta];

end
