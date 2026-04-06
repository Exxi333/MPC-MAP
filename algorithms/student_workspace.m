function [public_vars] = student_workspace(read_only_vars, public_vars)

if read_only_vars.counter == 1
    public_vars = init_particle_filter(read_only_vars, public_vars);
    public_vars = init_kalman_filter(read_only_vars, public_vars);

    public_vars.paths = generate_test_paths();
    public_vars.active_path = 3; %Change paths 1-3
    public_vars.path = public_vars.paths{public_vars.active_path};
    public_vars.pp_target_idx = 1;
    public_vars.motion_vector = [0, 0];
end

mocap = read_only_vars.mocap_pose;
if isempty(mocap) || any(isnan(mocap))
    public_vars.estimated_pose = [1.5, 1.5, 0];
else
    public_vars.estimated_pose = mocap;
end

public_vars.particles = update_particle_filter(read_only_vars, public_vars);
[public_vars.mu, public_vars.sigma] = update_kalman_filter(read_only_vars, public_vars);

public_vars = plan_motion(read_only_vars, public_vars);

end


function paths = generate_test_paths()

t1 = linspace(0, 1, 50)';
p1 = [2 + 15*t1, 2 + 15*t1];

centre = [10, 7];
radius = 5;
angles = linspace(-pi/2, pi, 60);
p2 = [centre(1) + radius*cos(angles)', centre(2) + radius*sin(angles)'];

x3 = linspace(2, 18, 80)';
y3 = 10 + 3*sin(2*pi*(x3 - 2) / 8);
p3 = [x3, y3];

paths = {p1, p2, p3};

end
