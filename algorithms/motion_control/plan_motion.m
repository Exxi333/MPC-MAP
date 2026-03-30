function [public_vars] = plan_motion(read_only_vars, public_vars)
%PLAN_MOTION  Week 2 – Task 5: Blind (sensor-free) navigation in indoor_1.
%
%  The robot starts at (1, 1, pi/2) and must reach the goal at (9, 9)
%  without using any sensor feedback — only a pre-computed sequence of
%  motion commands (dead-reckoning / open-loop control).
%
%  Differential-drive kinematics recap:
%    motion_vector = [vR, vL]   (right wheel speed, left wheel speed)
%    v  = (vR + vL) / 2          linear velocity (m/s)
%    omega = (vR - vL) / d       angular velocity (rad/s),  d = 0.2 m
%    Per step (T = 0.1 s):
%      Delta_theta = omega * T = (vR - vL) * 0.5
%      Delta_pos   = v * T * [cos(theta), sin(theta)]
%
%  Primitive commands used:
%    [1,  1]       straight ahead  — 0.10 m / step
%    [-0.5, 0.5]  pure spin CW    — -0.50 rad / step  (turn right)
%    [ 0.5,-0.5]  pure spin CCW   — +0.50 rad / step  (turn left)
%
% ---------------------------------------------------------------------------
%  Indoor_1 map layout (10 × 10 m arena):
%    Wall A: x = 3.3,  y = [0,   7]   — gap at top  (y > 7)
%    Wall B: x = 7.2,  y = [3,  10]   — gap at bottom (y < 3)
%    Goal: (9, 9)
%
%  Required S-shaped path:
%    (1,1) --[north]--> (1,8) --[right turn]--> [east] --> (5.6,8.3)
%          --[right turn]--> [south] --> (6.6,2.2)
%          --[left turn]--> [east] --> (9.0,2.4)
%          --[left turn]--> [north] --> (9.0,9.2)  ← inside goal tolerance
%
%  Navigation starts at counter = N_OFFSET + 1  (after data-collection phase).
% ---------------------------------------------------------------------------

N_OFFSET = 150;                              % data-collection steps
t = read_only_vars.counter - N_OFFSET;       % elapsed navigation step

% --- Phase A [t=1..70] : go north, y: 1 → 8 ---------------------------
% --- Phase B [t=71..73]: spin right (→ east), 3 × −0.5 rad = −1.5 rad
% --- Phase C [t=74..119]: go east, x: 1 → 5.6 (46 steps)
% --- Phase D [t=120..122]: spin right (→ south), another −1.5 rad
% --- Phase E [t=123..184]: go south (−), y: 8.3 → 2.2 (62 steps)
% --- Phase F [t=185..187]: spin left (→ east), +1.5 rad
% --- Phase G [t=188..211]: go east, x: 6.6 → 9.0 (24 steps)
% --- Phase H [t=212..214]: spin left (→ north), +1.5 rad
% --- Phase I [t=215..282]: go north, y: 2.4 → 9.2 (68 steps)
% --- Stop after t=282 (robot is inside goal tolerance)

if     t <= 0                % not yet started
    public_vars.motion_vector = [0, 0];

elseif t <= 70               % Phase A – north
    public_vars.motion_vector = [1, 1];

elseif t <= 73               % Phase B – spin right (east)
    public_vars.motion_vector = [-0.5, 0.5];

elseif t <= 119              % Phase C – east
    public_vars.motion_vector = [1, 1];

elseif t <= 122              % Phase D – spin right (south)
    public_vars.motion_vector = [-0.5, 0.5];

elseif t <= 184              % Phase E – south
    public_vars.motion_vector = [1, 1];

elseif t <= 187              % Phase F – spin left (east)
    public_vars.motion_vector = [0.5, -0.5];

elseif t <= 211              % Phase G – east (cross x = 7.2 gap at y ≈ 2.2)
    public_vars.motion_vector = [1, 1];

elseif t <= 214              % Phase H – spin left (north)
    public_vars.motion_vector = [0.5, -0.5];

elseif t <= 282              % Phase I – north toward goal (9, 9)
    public_vars.motion_vector = [1, 1];

else                         % arrived – stop
    public_vars.motion_vector = [0, 0];
end

end  % plan_motion
