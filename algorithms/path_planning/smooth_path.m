function [new_path] = smooth_path(old_path)

if isempty(old_path) || size(old_path, 1) < 3
    new_path = old_path;
    return;
end

alpha  = 0.5;    % data term  — keep smoothed path near original
beta   = 0.5;    % smoothness — round corners without drifting into walls
n_iter = 150;

new_path = old_path;
N        = size(old_path, 1);

for iter = 1:n_iter
    for i = 2:N-1
        new_path(i,:) = new_path(i,:) ...
            + alpha * (old_path(i,:) - new_path(i,:)) ...
            + beta  * (new_path(i-1,:) + new_path(i+1,:) - 2*new_path(i,:));
    end
end

end