function [public_vars] = plan_motion(read_only_vars, public_vars)

N_OFFSET = 150;                              % data-collection steps
t = read_only_vars.counter - N_OFFSET;       % elapsed navigation step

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
