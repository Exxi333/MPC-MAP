function [public_vars] = plan_motion(read_only_vars, public_vars)

L_d          = 2.8;
V_nominal    = 0.68;
V_min        = 0.25;
d_interwheel = read_only_vars.agent_drive.interwheel_dist;
V_max        = read_only_vars.agent_drive.max_vel;

if read_only_vars.counter <= 25 || isempty(public_vars.pp_target_idx) || ...
   public_vars.pp_target_idx > size(public_vars.path, 1)
    public_vars.pp_target_idx = 1;
end

path = public_vars.path;
if isempty(path) || size(path, 1) < 2
    public_vars.motion_vector = [0, 0];
    return
end

pose = public_vars.estimated_pose;
if isempty(pose) || any(isnan(pose))
    public_vars.motion_vector = [0.4, 0.4];
    return
end

x = pose(1); y = pose(2); theta = pose(3);
n_wp = size(path, 1);

idx = public_vars.pp_target_idx;
while idx < n_wp && norm(path(idx,:) - [x y]) < L_d / 2.5
    idx = idx + 1;
end

target_idx = idx;
for k = idx : n_wp
    if norm(path(k,:) - [x y]) >= L_d
        target_idx = k;
        break
    end
    target_idx = n_wp;
end
public_vars.pp_target_idx = target_idx;

if norm(path(n_wp,:) - [x y]) < 0.8
    public_vars.motion_vector = [0, 0];
    return
end

tx = path(target_idx, 1); ty = path(target_idx, 2);
dx = tx - x; dy = ty - y;
alpha = angle_wrap(atan2(dy, dx) - theta);

L_actual = norm([dx dy]);
kappa = 2 * sin(alpha) / max(L_actual, 0.15);

if read_only_vars.counter < 60
    kappa = max(min(kappa, 1.0), -1.0);
else
    kappa = max(min(kappa, 1.6), -1.6);
end

V = V_nominal * (0.65 + 0.35 * cos(alpha)^2);

omega = V * kappa;
vR = V + omega * d_interwheel / 2;
vL = V - omega * d_interwheel / 2;

max_wheel = max(abs(vR), abs(vL));
if max_wheel > V_max
    scale = V_max / max_wheel;
    vR = vR * scale;
    vL = vL * scale;
end

public_vars.motion_vector = [vR, vL];

end


function a = angle_wrap(a)
    a = mod(a + pi, 2*pi) - pi;
end
