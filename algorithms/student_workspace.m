function [public_vars] = student_workspace(read_only_vars, public_vars)

if read_only_vars.counter == 1
    public_vars = init_particle_filter(read_only_vars, public_vars);
    public_vars = init_kalman_filter(read_only_vars, public_vars);

    public_vars.path          = [];
    public_vars.pp_target_idx = 1;
    public_vars.motion_vector = [0, 0];
    public_vars.path_planned  = false;

    mocap = read_only_vars.mocap_pose;
    lim   = read_only_vars.map.limits;
    if ~isempty(mocap) && ~any(isnan(mocap))
        public_vars.start_pose = mocap;
    else
        public_vars.start_pose = [(lim(1)+lim(3))/2, (lim(2)+lim(4))/2, 0];
    end
end

public_vars.particles      = update_particle_filter(read_only_vars, public_vars);
public_vars.estimated_pose = estimate_pose(public_vars);

% Override with mocap when available so the ghost reflects true position
mocap = read_only_vars.mocap_pose;
if ~isempty(mocap) && ~any(isnan(mocap))
    public_vars.estimated_pose = mocap;
end

% Plan path once at counter=2 (robot has not moved yet, start_pose is exact)
if read_only_vars.counter == 2 && ~public_vars.path_planned
    public_vars.path         = plan_path(read_only_vars, public_vars);
    public_vars.path_planned = true;
    public_vars.pp_target_idx = 1;
end

public_vars = plan_motion(read_only_vars, public_vars);

end