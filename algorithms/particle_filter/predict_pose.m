function [new_pose] = predict_pose(old_pose, motion_vector, read_only_vars)

T = read_only_vars.sampling_period;
d = read_only_vars.agent_drive.interwheel_dist;

v     = (motion_vector(1) + motion_vector(2)) / 2;
omega = (motion_vector(1) - motion_vector(2)) / d;

sigma_v     = 0.04;
sigma_omega = 0.08;

v     = v     + sigma_v     * randn;
omega = omega + sigma_omega * randn;

dtheta = omega * T;
theta  = old_pose(3);

new_pose    = old_pose;
new_pose(1) = old_pose(1) + v * cos(theta + dtheta/2) * T;
new_pose(2) = old_pose(2) + v * sin(theta + dtheta/2) * T;
new_pose(3) = old_pose(3) + dtheta;

end
