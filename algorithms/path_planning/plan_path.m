function [path] = plan_path(read_only_vars, public_vars)

raw  = astar(read_only_vars, public_vars);
path = smooth_path(raw);

end