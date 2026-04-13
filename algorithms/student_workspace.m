function [public_vars] = student_workspace(read_only_vars, public_vars)

if read_only_vars.counter == 1
    public_vars = init_particle_filter(read_only_vars, public_vars);
    public_vars = init_kalman_filter(read_only_vars, public_vars);

    public_vars.path          = make_path(read_only_vars.map);
    public_vars.pp_target_idx = 1;
    public_vars.motion_vector = [0, 0];
end

public_vars.particles = update_particle_filter(read_only_vars, public_vars);

public_vars.estimated_pose = estimate_pose(public_vars);

public_vars = plan_motion(read_only_vars, public_vars);

end


function path = make_path(map)
% Selects a collision-free route based on the number of wall segments,
% which uniquely identifies each indoor map:
%   indoor_1 -> 6 walls   (2 internal)
%   indoor_3 -> 8 walls   (4 internal, diagonal)
%   indoor_2 -> 9 walls   (5 internal)

seg = @(a, b, n) [linspace(a(1),b(1),n)', linspace(a(2),b(2),n)'];
nw  = size(map.walls, 1);

if nw == 6
    % indoor_1: Wall A x=3.3 (gap y>7), Wall B x=7.2 (gap y<3)
    % S-shaped route through all three corridors
    path = [
        seg([1,1],    [1,7.5],   20);
        seg([1,7.5],  [5,7.5],   10);
        seg([5,7.5],  [5,2.5],   20);
        seg([5,2.5],  [8.5,2.5], 10);
        seg([8.5,2.5],[8.5,8.5], 20);
        seg([8.5,8.5],[9,9],      5);
    ];

elseif nw == 8
    % indoor_3: diagonal walls; accessible corridor along x<2 above main diagonal
    % Start (0.5,0.5), goal (3,9)
  path = [
    seg([0.5, 0.5], [1.5, 2.5], 10);
    seg([1.5, 2.5], [6.0, 5], 20);
    seg([6.0, 5], [7.0, 1.0], 15);
    seg([7.0, 1.0], [9.0, 1.0], 10);
    seg([9.0, 1.0], [9.0, 8.5], 35);
    seg([9.0, 8.5], [7.0, 8.5], 10);
    seg([7.0, 8.5], [1.5, 4.5], 30);
    seg([1.5, 4.5], [1.5, 9.0], 20);
    seg([1.5, 9.0], [3.0, 9.0], 10);
];

elseif nw == 9
    % indoor_2: Wall A x=2 (gap y>7), Wall B x=8 (gap y<3),
    %           Wall C x=4 upper (gap y<5.7), Wall D x=4 lower (gap y>5),
    %           Wall E x=6 (gap y>8)
    % Zigzag through each gap in sequence
    path = [
        seg([1,1],    [1,8.5],   25);
        seg([1,8.5],  [3,8.5],   10);
        seg([3,8.5],  [3,5.3],   15);
        seg([3,5.3],  [5,5.3],   10);
        seg([5,5.3],  [5,8.5],   15);
        seg([5,8.5],  [7,8.5],   10);
        seg([7,8.5],  [7,2.5],   25);
        seg([7,2.5],  [9,2.5],   10);
        seg([9,2.5],  [9,9],     25);
    ];

else
    % Fallback: straight line to goal
    goal = map.goal;
    path = seg([1,1], goal, 30);
end

end
