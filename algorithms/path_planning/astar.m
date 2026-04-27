function [path] = astar(read_only_vars, public_vars)

grid    = read_only_vars.discrete_map.map;
step    = read_only_vars.map.discretization_step;
limits  = read_only_vars.map.limits;   % [x1 y1 x2 y2]
goal_xy = read_only_vars.map.goal;

[nrows, ncols] = size(grid);

% Soft cost: penalise proximity to walls
influence_cells  = 4;
[Y, X]           = meshgrid(-influence_cells:influence_cells, ...
                             -influence_cells:influence_cells);
cost_kernel      = max(0, influence_cells - sqrt(X.^2 + Y.^2));
wall_cost        = conv2(double(grid), cost_kernel, 'same');
wall_cost_weight = 0.9;

% Start pose: use the stored position from t=0
pose = public_vars.start_pose;
if isempty(pose) || any(isnan(pose))
    pose = public_vars.estimated_pose;
end
if isempty(pose) || any(isnan(pose))
    pose = [limits(1) + step, limits(2) + step, 0];
end

sc = min(ncols, max(1, floor((pose(1)    - limits(1)) / step) + 1));
sr = min(nrows, max(1, floor((pose(2)    - limits(2)) / step) + 1));
gc = min(ncols, max(1, floor((goal_xy(1) - limits(1)) / step) + 1));
gr = min(nrows, max(1, floor((goal_xy(2) - limits(2)) / step) + 1));

% Try decreasing clearance until a path is found
for clearance_cells = [2, 1, 0]
    grid_dilated         = dilate_obstacles(grid, clearance_cells);
    grid_dilated(sr, sc) = 0;
    grid_dilated(gr, gc) = 0;

    path = run_astar(grid_dilated, wall_cost, wall_cost_weight, ...
                     nrows, ncols, sr, sc, gr, gc, limits, step);
    if ~isempty(path)
        return;
    end
    fprintf('[astar] clearance=%d cells: no path, retrying.\n', clearance_cells);
end

fprintf('[astar] No path found on any clearance level.\n');

end


function path = run_astar(grid_dilated, wall_cost, wcw, ...
                           nrows, ncols, sr, sc, gr, gc, limits, step)

N  = nrows * ncols;
si = (sr - 1) * ncols + sc;
gi = (gr - 1) * ncols + gc;

if si == gi, path = []; return; end

g_cost   = inf(N, 1);
parent   = zeros(N, 1);
in_close = false(N, 1);
in_open  = false(N, 1);

g_cost(si)  = 0;
in_open(si) = true;

open_f   = sqrt((sr-gr)^2 + (sc-gc)^2);
open_idx = si;
found    = false;

while ~isempty(open_idx)
    [~, best] = min(open_f);
    cur       = open_idx(best);
    open_f(best)   = [];
    open_idx(best) = [];

    if cur == gi, found = true; break; end

    in_close(cur) = true;
    in_open(cur)  = false;

    cr = floor((cur - 1) / ncols) + 1;
    cc = mod(cur - 1, ncols) + 1;

    for dr = -1:1
        for dc = -1:1
            if dr == 0 && dc == 0, continue; end
            nr = cr + dr;  nc = cc + dc;
            if nr < 1 || nr > nrows || nc < 1 || nc > ncols, continue; end
            if grid_dilated(nr, nc), continue; end

            nb    = (nr - 1) * ncols + nc;
            if in_close(nb), continue; end

            edge  = sqrt(dr^2 + dc^2) + wcw * wall_cost(nr, nc);
            new_g = g_cost(cur) + edge;

            if new_g < g_cost(nb)
                g_cost(nb) = new_g;
                parent(nb) = cur;
                h = sqrt((nr-gr)^2 + (nc-gc)^2);
                f = new_g + h;
                if ~in_open(nb)
                    in_open(nb)     = true;
                    open_idx(end+1) = nb; %#ok<AGROW>
                    open_f(end+1)   = f;  %#ok<AGROW>
                else
                    open_f(open_idx == nb) = f;
                end
            end
        end
    end
end

if ~found, path = []; return; end

% Reconstruct path
chain = zeros(N, 1);
n = 0;  cur = gi;
while cur ~= 0
    n = n + 1;  chain(n) = cur;
    if cur == si, break; end
    cur = parent(cur);
    if n > N, break; end
end

path = zeros(n, 2);
for k = 1:n
    idx       = chain(n - k + 1);
    r         = floor((idx - 1) / ncols) + 1;
    c         = mod(idx - 1, ncols) + 1;
    path(k,1) = limits(1) + (c - 0.5) * step;
    path(k,2) = limits(2) + (r - 0.5) * step;
end

end


function dilated = dilate_obstacles(grid, radius)
if radius == 0, dilated = logical(grid); return; end
[Y, X]  = meshgrid(-radius:radius, -radius:radius);
kernel  = double((X.^2 + Y.^2) <= radius^2);
dilated = conv2(double(grid), kernel, 'same') > 0;
end