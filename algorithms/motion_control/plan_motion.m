function [public_vars] = plan_motion(read_only_vars, public_vars)

% L_d: outdoor 1.5 m (> GNSS noise, prevents micro-corrections);
%      indoor  0.5 m (narrow corridors need tighter tracking).
if isfield(public_vars, 'L_d') && ~isnan(public_vars.L_d) && public_vars.L_d > 0
    L_d = public_vars.L_d;
else
    L_d = 1.5;
end
V_nominal    = 0.85;
V_min        = 0.2;
d_interwheel = read_only_vars.agent_drive.interwheel_dist;
V_max        = read_only_vars.agent_drive.max_vel;

path = public_vars.path;
if isempty(path) || size(path, 1) < 2
    public_vars.motion_vector = [0, 0];
    return
end

pose = public_vars.estimated_pose;
if isempty(pose) || any(isnan(pose))
    public_vars.motion_vector = [0, 0];
    return
end

x = pose(1); y = pose(2); theta = pose(3);
n_wp = size(path, 1);

idx = max(public_vars.pp_target_idx, 1);
while idx < n_wp && norm(path(idx,:) - [x y]) < L_d / 2
    idx = idx + 1;
end

target_idx = n_wp;
for k = idx:n_wp
    if norm(path(k,:) - [x y]) >= L_d
        target_idx = k;
        break
    end
end
public_vars.pp_target_idx = target_idx;

if norm(path(n_wp,:) - [x y]) < 0.15
    public_vars.motion_vector = [0, 0];
    return
end

dx = path(target_idx,1) - x;
dy = path(target_idx,2) - y;
alpha = angle_wrap(atan2(dy, dx) - theta);

kappa = 2 * sin(alpha) / max(norm([dx dy]), 0.1);
kappa = max(min(kappa, 2.0), -2.0);

% Slow down more aggressively in sharp turns to prevent overshooting
V = max(V_min, V_nominal * max(0, cos(alpha))^1.5);

omega = V * kappa;
vR    = V + omega * d_interwheel / 2;
vL    = V - omega * d_interwheel / 2;

s = max(abs(vR), abs(vL));
if s > V_max
    vR = vR * V_max / s;
    vL = vL * V_max / s;
end

public_vars.motion_vector = [vR, vL];

end


function a = angle_wrap(a)
    a = mod(a + pi, 2*pi) - pi;
end
