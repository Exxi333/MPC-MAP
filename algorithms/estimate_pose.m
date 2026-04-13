function [estimated_pose] = estimate_pose(public_vars)

if isempty(public_vars.particles)
    estimated_pose = nan(1, 3);
    return
end

p             = public_vars.particles;
estimated_pose = [ mean(p(:,1)), ...
                   mean(p(:,2)), ...
                   atan2(mean(sin(p(:,3))), mean(cos(p(:,3)))) ];

end
