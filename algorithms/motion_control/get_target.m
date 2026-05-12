function [target] = get_target(estimated_pose, path)

if isempty(path) || isempty(estimated_pose) || any(isnan(estimated_pose))
    target = [0, 0];
    return;
end

L_d = 0.6;
pos = estimated_pose(1:2);
n   = size(path, 1);

for k = 1:n
    if norm(path(k,:) - pos) >= L_d
        target = path(k,:);
        return;
    end
end

target = path(n,:);

end
