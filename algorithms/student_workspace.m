function [public_vars] = student_workspace(read_only_vars, public_vars)

N_SPIN      = 35;   % spin steps for PF convergence (GNSS-denied only)
N_PF_STABLE = 20;   % consecutive stable PF steps required before trusting estimate
N_PLAN_GNSS = 5;    % plan after N steps when GNSS available
STUCK_STEPS = 30;

% ── Initialisation ────────────────────────────────────────────────────────
if read_only_vars.counter == 1
    public_vars = init_particle_filter(read_only_vars, public_vars);
    public_vars = init_kalman_filter(read_only_vars, public_vars);

    public_vars.path           = [];
    public_vars.pp_target_idx  = 1;
    public_vars.motion_vector  = [0, 0];
    public_vars.path_planned   = false;
    public_vars.estimated_pose = nan(1, 3);
    public_vars.pose_history   = [];
    public_vars.gnss_samples   = [];
    public_vars.gnss_init_done = false;
    public_vars.gnss_prev_ok   = false;
    public_vars.stuck_counter      = 0;
    public_vars.last_dist_goal     = inf;
    public_vars.spin_done          = false;
    public_vars.spin_step          = 0;
    public_vars.kf_pos_history     = [];
    public_vars.kf_vel_heading     = nan;
    public_vars.vel_heading_locked = false;
    public_vars.L_d                = 1.5;
    public_vars.backup_counter     = 0;
    public_vars.rotate_counter     = 0;
    public_vars.rotate_dir         = 1;
    public_vars.pending_align      = false;
    public_vars.backup_cycle_count = 0;
    public_vars.last_escape_pos    = nan(1,2);
    public_vars.odom_pose           = nan(1,3);
    public_vars.phantom_goal_count  = 0;
    public_vars.odom_tracking_steps = 0;
    public_vars.pf_stable_count    = 0;
    public_vars.pf_last_estimate   = nan(1,2);
end

% ── Odometry dead-reckoning ───────────────────────────────────────────────
% Integrate the PREVIOUS motion command to propagate odom_pose.
if ~any(isnan(public_vars.odom_pose))
    public_vars.odom_tracking_steps = public_vars.odom_tracking_steps + 1;
else
    public_vars.odom_tracking_steps = 0;
end

if read_only_vars.counter > 1 && ~any(isnan(public_vars.odom_pose))
    DT_   = read_only_vars.sampling_period;
    d_iw_ = read_only_vars.agent_drive.interwheel_dist;
    mv_   = public_vars.motion_vector;
    v_    = (mv_(1) + mv_(2)) / 2;
    w_    = (mv_(1) - mv_(2)) / d_iw_;
    th_   = public_vars.odom_pose(3);
    public_vars.odom_pose(1) = public_vars.odom_pose(1) + v_ * cos(th_) * DT_;
    public_vars.odom_pose(2) = public_vars.odom_pose(2) + v_ * sin(th_) * DT_;
    public_vars.odom_pose(3) = mod(public_vars.odom_pose(3) + w_ * DT_ + pi, 2*pi) - pi;
end

% ── GNSS state ────────────────────────────────────────────────────────────
gnss    = read_only_vars.gnss_position;
gnss_ok = ~isempty(gnss) && ~any(isnan(gnss));

% ── Passive odom-in-wall check ────────────────────────────────────────────
% If odom has silently drifted into a wall cell the pose is obviously wrong.
if ~gnss_ok && ~any(isnan(public_vars.odom_pose)) && ...
        public_vars.odom_tracking_steps > 50 && ...
        isfield(read_only_vars, 'discrete_map') && ...
        ~isempty(read_only_vars.discrete_map)
    lim_p_  = read_only_vars.map.limits;
    step_p_ = read_only_vars.map.discretization_step;
    dmap_p_ = read_only_vars.discrete_map;
    if ~map_cell_free(public_vars.odom_pose(1), public_vars.odom_pose(2), dmap_p_, lim_p_, step_p_)
        public_vars.odom_pose           = nan(1,3);
        public_vars.estimated_pose      = nan(1,3);
        public_vars.odom_tracking_steps = 0;
        public_vars.spin_done           = false;
        public_vars.spin_step           = 0;
        public_vars.path_planned        = false;
        public_vars.pf_stable_count     = 0;
        public_vars.pf_last_estimate    = nan(1,2);
    end
end

if gnss_ok
    public_vars.gnss_samples = [public_vars.gnss_samples; gnss(:)'];
end

if ~public_vars.gnss_init_done && size(public_vars.gnss_samples, 1) >= 3
    S = public_vars.gnss_samples;
    Q = cov(S);
    if size(S,1) < 2, Q = eye(2) * 0.5; end
    if any(diag(Q) == 0), Q = Q + 1e-4*eye(2); end
    mu0 = [mean(S(:,1)); mean(S(:,2)); 0];
    sig = diag([Q(1,1), Q(2,2), pi^2]);
    public_vars.kf.Q       = Q;
    public_vars.mu         = mu0;
    public_vars.sigma      = sig;
    public_vars.gnss_init_done = true;
end

% ── KF velocity heading ───────────────────────────────────────────────────
VEL_WIN   = 20;
VEL_MIN_M = 1.0;
VEL_ALPHA = 0.15;
if gnss_ok && public_vars.gnss_init_done && ...
        ~isempty(public_vars.mu) && ~any(isnan(public_vars.mu))
    public_vars.kf_pos_history = [public_vars.kf_pos_history; public_vars.mu(1:2)'];
    if size(public_vars.kf_pos_history, 1) > VEL_WIN * 3
        public_vars.kf_pos_history = public_vars.kf_pos_history(end-VEL_WIN*3+1:end, :);
    end
    if size(public_vars.kf_pos_history, 1) >= VEL_WIN
        d_kf = public_vars.kf_pos_history(end,:) - ...
               public_vars.kf_pos_history(end-VEL_WIN+1,:);
        if norm(d_kf) >= VEL_MIN_M
            new_hdg = atan2(d_kf(2), d_kf(1));
            if isnan(public_vars.kf_vel_heading)
                public_vars.kf_vel_heading = new_hdg;
            else
                dh = mod(new_hdg - public_vars.kf_vel_heading + pi, 2*pi) - pi;
                public_vars.kf_vel_heading = mod( ...
                    public_vars.kf_vel_heading + VEL_ALPHA * dh + pi, 2*pi) - pi;
            end
        end
    end
end

% When velocity heading locks for the first time, correct KF theta and replan.
if ~public_vars.vel_heading_locked && ~isnan(public_vars.kf_vel_heading)
    % Sanity check: vel_hdg must not point ~180° away from goal.
    if ~isempty(public_vars.estimated_pose) && ~any(isnan(public_vars.estimated_pose))
        goal     = read_only_vars.map.goal;
        ep       = public_vars.estimated_pose;
        goal_dir = atan2(goal(2) - ep(2), goal(1) - ep(1));
        hdg_err  = abs(mod(public_vars.kf_vel_heading - goal_dir + pi, 2*pi) - pi);
        if hdg_err > deg2rad(150)
            corrected = mod(public_vars.kf_vel_heading + pi + pi, 2*pi) - pi;
            public_vars.kf_vel_heading = corrected;
        end
    end

    public_vars.vel_heading_locked = true;
    public_vars.path_planned  = false;
    public_vars.pose_history  = [];
    if ~isempty(public_vars.mu) && ~any(isnan(public_vars.mu))
        public_vars.mu(3)      = public_vars.kf_vel_heading;
        public_vars.sigma(3,3) = (0.35)^2;
    end
    if ~any(isnan(public_vars.odom_pose))
        public_vars.odom_pose(3) = public_vars.kf_vel_heading;
    end
end

% ── GNSS loss: reinit PF around last KF pose ─────────────────────────────
if public_vars.gnss_prev_ok && ~gnss_ok
    if ~isempty(public_vars.mu) && ~any(isnan(public_vars.mu))
        kf = public_vars.mu(:)';
        N  = size(public_vars.particles, 1);
        public_vars.particles(:,1) = kf(1) + 0.5 * randn(N,1);
        public_vars.particles(:,2) = kf(2) + 0.5 * randn(N,1);
        if ~isnan(public_vars.kf_vel_heading)
            public_vars.particles(:,3) = public_vars.kf_vel_heading + 0.3*randn(N,1);
            public_vars.mu(3)          = public_vars.kf_vel_heading;
            public_vars.sigma(3,3)     = (0.35)^2;
        else
            public_vars.particles(:,3) = kf(3) + 0.3*randn(N,1);
        end
        public_vars.spin_done = true;
    end
    public_vars.path_planned     = false;
    public_vars.pose_history     = [];
    public_vars.L_d              = 0.5;
    public_vars.pf_stable_count  = N_PF_STABLE;
    public_vars.pf_last_estimate = nan(1,2);
end

% ── GNSS recovery ─────────────────────────────────────────────────────────
if ~public_vars.gnss_prev_ok && gnss_ok
    public_vars.path_planned       = false;
    public_vars.pose_history       = [];
    public_vars.L_d                = 1.5;
    public_vars.backup_cycle_count = 0;
end

public_vars.gnss_prev_ok = gnss_ok;

% ── Spin phase ────────────────────────────────────────────────────────────
% Only count spin steps when not backing up or rotating — backup steps must
% not silently consume the spin budget before actual rotation happens.
spinning = false;
if ~gnss_ok && ~public_vars.spin_done && ...
        public_vars.backup_counter == 0 && public_vars.rotate_counter == 0
    public_vars.motion_vector = [0.5, -0.5];
    spinning = true;
    public_vars.spin_step = public_vars.spin_step + 1;
    if public_vars.spin_step > N_SPIN
        public_vars.spin_done = true;
        spinning = false;
    end
end

% ── GNSS anchor ───────────────────────────────────────────────────────────
if gnss_ok
    Np = size(public_vars.particles, 1);
    if ~isempty(public_vars.mu) && ~any(isnan(public_vars.mu))
        anchor   = public_vars.mu(1:2)';
        sig_anch = 0.5;
    else
        anchor   = gnss(:)';
        sig_anch = 1.0;
    end
    public_vars.particles(:,1) = anchor(1) + sig_anch * randn(Np,1);
    public_vars.particles(:,2) = anchor(2) + sig_anch * randn(Np,1);
    if public_vars.vel_heading_locked && ~isempty(public_vars.mu) && ~any(isnan(public_vars.mu))
        public_vars.particles(:,3) = public_vars.mu(3) + 0.4*randn(Np,1);
    end
end

% ── GNSS-denied heading prior ─────────────────────────────────────────────
% Pull particle headings toward odom_pose(3) to prevent 180° LIDAR flips.
if ~gnss_ok && ~any(isnan(public_vars.odom_pose))
    Np       = size(public_vars.particles, 1);
    odom_hdg = public_vars.odom_pose(3);

    hdg_diff = mod(public_vars.particles(:,3) - odom_hdg + pi, 2*pi) - pi;
    public_vars.particles(:,3) = mod( ...
        public_vars.particles(:,3) - 0.30 * hdg_diff + pi, 2*pi) - pi;

    hdg_diff2 = abs(mod(public_vars.particles(:,3) - odom_hdg + pi, 2*pi) - pi);
    flipped   = hdg_diff2 > deg2rad(90);
    if any(flipped)
        nf = sum(flipped);
        public_vars.particles(flipped,3) = odom_hdg + 0.4*randn(nf,1);
    end
end

% ── Localisation ──────────────────────────────────────────────────────────
public_vars.particles = update_particle_filter(read_only_vars, public_vars);
pf_pose               = estimate_pose(public_vars);

[public_vars.mu, public_vars.sigma] = update_kalman_filter(read_only_vars, public_vars);

% ── Pose selection ────────────────────────────────────────────────────────
kf_valid = ~isempty(public_vars.mu) && ~any(isnan(public_vars.mu)) && ...
           public_vars.gnss_init_done;
pf_valid = ~isempty(pf_pose) && ~any(isnan(pf_pose));

% ── PF convergence tracking ───────────────────────────────────────────────
% Require stable PF estimate (< 0.8 m jump) for N_PF_STABLE consecutive
% steps AND low particle spread before trusting it to bootstrap odom.
if ~gnss_ok && pf_valid
    if ~any(isnan(public_vars.pf_last_estimate))
        pf_moved_ = norm(pf_pose(1:2) - public_vars.pf_last_estimate);
        if pf_moved_ < 0.8
            public_vars.pf_stable_count = public_vars.pf_stable_count + 1;
        else
            public_vars.pf_stable_count = 0;
        end
    end
    public_vars.pf_last_estimate = pf_pose(1:2);
else
    public_vars.pf_last_estimate = nan(1,2);
    if gnss_ok
        public_vars.pf_stable_count = N_PF_STABLE;
    end
end

if pf_valid
    px_std_ = std(public_vars.particles(:,1));
    py_std_ = std(public_vars.particles(:,2));
    pf_spread_ok_ = (px_std_ < 1.5 && py_std_ < 1.5);
else
    pf_spread_ok_ = false;
end
pf_ready_ = public_vars.spin_done && pf_spread_ok_ && ...
            public_vars.pf_stable_count >= N_PF_STABLE;

if gnss_ok && kf_valid
    if public_vars.vel_heading_locked
        new_pose = public_vars.mu(:)';
    elseif pf_valid
        new_pose = [public_vars.mu(1), public_vars.mu(2), pf_pose(3)];
    else
        new_pose = public_vars.mu(:)';
    end
elseif pf_valid
    new_pose = pf_pose;
else
    new_pose = public_vars.estimated_pose;
end

% ── Odom bootstrap ────────────────────────────────────────────────────────
if gnss_ok && kf_valid && ~any(isnan(new_pose))
    public_vars.odom_pose = new_pose;
elseif any(isnan(public_vars.odom_pose)) && ~any(isnan(new_pose)) && ...
        (gnss_ok || pf_ready_)
    public_vars.odom_pose = new_pose;
    % Catch 180° PF heading flip at bootstrap time
    if ~gnss_ok && ~isnan(public_vars.kf_vel_heading)
        hdiff = abs(mod(public_vars.odom_pose(3) - public_vars.kf_vel_heading + pi, 2*pi) - pi);
        if hdiff > pi/2
            public_vars.odom_pose(3) = public_vars.kf_vel_heading;
        end
    end
end

% ── Estimated pose ────────────────────────────────────────────────────────
POSE_WIN = 10;
DECAY    = 0.8;

if gnss_ok
    if ~isempty(new_pose) && ~any(isnan(new_pose))
        if isempty(public_vars.pose_history)
            public_vars.pose_history = new_pose;
        else
            public_vars.pose_history = [public_vars.pose_history; new_pose];
            if size(public_vars.pose_history,1) > POSE_WIN
                public_vars.pose_history = public_vars.pose_history(end-POSE_WIN+1:end,:);
            end
        end
    end
    if isempty(public_vars.pose_history)
        public_vars.estimated_pose = new_pose;
    else
        n = size(public_vars.pose_history,1);
        w = DECAY .^ ((n-1):-1:0)';
        w = w / sum(w);
        pos_mean   = w' * public_vars.pose_history(:,1:2);
        theta_mean = atan2(w'*sin(public_vars.pose_history(:,3)), ...
                           w'*cos(public_vars.pose_history(:,3)));
        public_vars.estimated_pose = [pos_mean, theta_mean];
    end
elseif ~any(isnan(public_vars.odom_pose))
    % GNSS-denied: odom xy + PF theta (LIDAR-corrected heading).
    % When odom_theta and pf_theta disagree by >60°, odom_theta was likely
    % just corrected (e.g. vel_heading bootstrap) while PF hasn't caught up;
    % use odom_theta so path planning runs from the corrected heading.
    if pf_valid
        hdg_gap_ = abs(mod(pf_pose(3) - public_vars.odom_pose(3) + pi, 2*pi) - pi);
        if hdg_gap_ > deg2rad(60)
            est_theta_ = public_vars.odom_pose(3);
        else
            est_theta_ = pf_pose(3);
        end
        public_vars.estimated_pose = [public_vars.odom_pose(1:2), est_theta_];
    else
        public_vars.estimated_pose = public_vars.odom_pose;
    end
    public_vars.pose_history = [];
else
    % Spin phase — odom not yet bootstrapped
    if ~isempty(new_pose) && ~any(isnan(new_pose))
        public_vars.estimated_pose = new_pose;
    end
    public_vars.pose_history = [];
end

% ── Phantom-goal detection ────────────────────────────────────────────────
% If estimated_pose is inside the goal zone but the robot hasn't won,
% localisation is wrong.  Gate: only fire when odom is young (< 150 steps).
if ~gnss_ok && public_vars.odom_tracking_steps < 150 && ~any(isnan(public_vars.estimated_pose))
    d_est_goal = norm(public_vars.estimated_pose(1:2) - read_only_vars.map.goal);
    if d_est_goal < read_only_vars.map.goal_tolerance
        public_vars.phantom_goal_count = public_vars.phantom_goal_count + 1;
    else
        public_vars.phantom_goal_count = 0;
    end
    if public_vars.phantom_goal_count >= 2
        Np_ = size(public_vars.particles, 1);
        lim = read_only_vars.map.limits;
        public_vars.particles(:,1) = lim(1) + (lim(3)-lim(1)) * rand(Np_,1);
        public_vars.particles(:,2) = lim(2) + (lim(4)-lim(2)) * rand(Np_,1);
        public_vars.particles(:,3) = -pi + 2*pi * rand(Np_,1);
        public_vars.estimated_pose      = nan(1,3);
        public_vars.odom_pose           = nan(1,3);
        public_vars.pose_history        = [];
        public_vars.path_planned        = false;
        public_vars.spin_done           = false;
        public_vars.spin_step           = 0;
        public_vars.phantom_goal_count  = 0;
        public_vars.odom_tracking_steps = 0;
        public_vars.pf_stable_count     = 0;
        public_vars.pf_last_estimate    = nan(1,2);
    end
else
    public_vars.phantom_goal_count = 0;
end

% ── Plan when ready ───────────────────────────────────────────────────────
ready_gnss   = gnss_ok && public_vars.gnss_init_done && ...
               read_only_vars.counter >= N_PLAN_GNSS;
ready_indoor = ~gnss_ok && public_vars.spin_done;
plan_now     = (ready_gnss || ready_indoor) && ~public_vars.path_planned;

% Stuck detection → force replan
if public_vars.path_planned && ~isempty(public_vars.estimated_pose) && ...
        ~any(isnan(public_vars.estimated_pose))
    goal   = read_only_vars.map.goal;
    d_goal = norm(public_vars.estimated_pose(1:2) - goal);
    if d_goal < public_vars.last_dist_goal - 0.05
        public_vars.stuck_counter  = 0;
        public_vars.last_dist_goal = d_goal;
    else
        public_vars.stuck_counter = public_vars.stuck_counter + 1;
    end
    stuck_limit = STUCK_STEPS;
    if ~gnss_ok
        stuck_limit = STUCK_STEPS * 3;
    end
    if public_vars.stuck_counter >= stuck_limit
        public_vars.path_planned  = false;
        public_vars.stuck_counter = 0;
        plan_now = true;

        if gnss_ok && public_vars.vel_heading_locked && ...
                ~isempty(public_vars.mu) && ~any(isnan(public_vars.mu)) && ...
                ~isempty(public_vars.estimated_pose) && ~any(isnan(public_vars.estimated_pose))
            ep_       = public_vars.estimated_pose;
            goal_xy_  = read_only_vars.map.goal;
            goal_dir_ = atan2(goal_xy_(2)-ep_(2), goal_xy_(1)-ep_(1));
            hdg_err_  = abs(mod(public_vars.kf_vel_heading - goal_dir_ + pi, 2*pi) - pi);
            if hdg_err_ > deg2rad(45)
                public_vars.kf_vel_heading = goal_dir_;
                public_vars.mu(3)          = goal_dir_;
                public_vars.odom_pose(3)   = goal_dir_;
                public_vars.sigma(3,3)     = (0.5)^2;
                public_vars.pose_history   = [];
            end
        end

        N = size(public_vars.particles, 1);
        if ~isnan(public_vars.kf_vel_heading)
            public_vars.particles(:,3) = public_vars.kf_vel_heading + 0.4*randn(N,1);
        else
            public_vars.particles(:,3) = -pi + 2*pi * rand(N,1);
        end
        public_vars.pose_history = [];
    end
end

if plan_now
    pose = public_vars.estimated_pose;
    if ~isempty(pose) && ~any(isnan(pose))
        public_vars.path          = plan_path(read_only_vars, public_vars);
        public_vars.path_planned  = true;
        public_vars.pp_target_idx = 1;
        public_vars.last_dist_goal = inf;
        public_vars.stuck_counter  = 0;

        if isempty(public_vars.path) && ~gnss_ok
            Np_ = size(public_vars.particles, 1);
            lim = read_only_vars.map.limits;
            public_vars.particles(:,1) = lim(1) + (lim(3)-lim(1)) * rand(Np_,1);
            public_vars.particles(:,2) = lim(2) + (lim(4)-lim(2)) * rand(Np_,1);
            public_vars.particles(:,3) = -pi + 2*pi * rand(Np_,1);
            public_vars.estimated_pose      = nan(1,3);
            public_vars.odom_pose           = nan(1,3);
            public_vars.pose_history        = [];
            public_vars.path_planned        = false;
            public_vars.spin_done           = false;
            public_vars.spin_step           = 0;
            public_vars.phantom_goal_count  = 0;
            public_vars.odom_tracking_steps = 0;
            public_vars.pf_stable_count     = 0;
            public_vars.pf_last_estimate    = nan(1,2);
        end

        % After backup, align to first waypoint before pure-pursuit.
        if isfield(public_vars,'pending_align') && public_vars.pending_align && ...
                ~isempty(public_vars.path) && size(public_vars.path,1) >= 1
            ep     = public_vars.estimated_pose;
            wp_idx = min(4, size(public_vars.path,1));
            wp     = public_vars.path(wp_idx,:);
            tgt    = atan2(wp(2)-ep(2), wp(1)-ep(1));
            delta  = mod(tgt - ep(3) + pi, 2*pi) - pi;
            OMEGA_ALIGN = 1.5;
            DT          = read_only_vars.sampling_period;
            if abs(delta) > deg2rad(15)
                public_vars.rotate_dir     = sign(delta);
                steps = ceil(abs(delta) / (OMEGA_ALIGN * DT));
                public_vars.rotate_counter = min(25, steps);
            end
            public_vars.pending_align = false;
        end
    end
end

% ── Motion control ────────────────────────────────────────────────────────
OMEGA_ROT = 1.5;
d_iw      = read_only_vars.agent_drive.interwheel_dist;

if public_vars.backup_counter > 0
    public_vars.motion_vector  = [-0.3, -0.3];
    public_vars.backup_counter = public_vars.backup_counter - 1;
    if public_vars.backup_counter == 0
        public_vars.path_planned = false;
        public_vars.pose_history = [];
        if public_vars.backup_cycle_count >= 3
            DT_rot   = read_only_vars.sampling_period;
            steps_90 = ceil(deg2rad(90) / (OMEGA_ROT * DT_rot));
            public_vars.rotate_dir     = 2*mod(public_vars.backup_cycle_count, 2) - 1;
            public_vars.rotate_counter = steps_90;
            public_vars.pending_align  = false;
        else
            public_vars.pending_align = true;
        end
    end

elseif public_vars.rotate_counter > 0
    vTurn = OMEGA_ROT * d_iw / 2;
    public_vars.motion_vector  = [ public_vars.rotate_dir * vTurn, ...
                                  -public_vars.rotate_dir * vTurn];
    public_vars.rotate_counter = public_vars.rotate_counter - 1;

elseif ~spinning && public_vars.path_planned
    if gnss_ok && ~public_vars.vel_heading_locked
        public_vars.motion_vector = [0.5, 0.5];
    else
        public_vars = plan_motion(read_only_vars, public_vars);
    end

elseif ~spinning && ~public_vars.path_planned
    if gnss_ok && ~public_vars.vel_heading_locked
        public_vars.motion_vector = [0.5, 0.5];
    else
        public_vars.motion_vector = [0, 0];
    end
end

% ── LIDAR proximity safety ────────────────────────────────────────────────
if ~isempty(read_only_vars.lidar_distances) && ...
        public_vars.backup_counter == 0 && public_vars.rotate_counter == 0
    ld           = read_only_vars.lidar_distances;
    min_ld_front = min(ld([1, 2, 8]));
    min_ld_all   = min(ld);
    DANGER  = 0.30;
    CAUTION = 0.70;

    if min_ld_front < DANGER
        % Map-probe 3 rays ahead: if all free but LIDAR says wall → odom drifted.
        if ~gnss_ok && ~any(isnan(public_vars.odom_pose)) && ...
                public_vars.odom_tracking_steps > 30
            ep_   = public_vars.odom_pose;
            lim_  = read_only_vars.map.limits;
            step_ = read_only_vars.map.discretization_step;
            dmap_ = read_only_vars.discrete_map;
            probe_dist_  = DANGER + step_;
            fan_offsets_ = [0, deg2rad(15), deg2rad(-15)];
            wall_in_map_ = false;
            for fi_ = 1:length(fan_offsets_)
                probe_th_ = ep_(3) + fan_offsets_(fi_);
                px_ = ep_(1) + probe_dist_ * cos(probe_th_);
                py_ = ep_(2) + probe_dist_ * sin(probe_th_);
                if ~map_cell_free(px_, py_, dmap_, lim_, step_)
                    wall_in_map_ = true; break;
                end
            end
            if ~wall_in_map_
                if pf_valid
                    pf_on_free_  = map_cell_free(pf_pose(1), pf_pose(2), dmap_, lim_, step_);
                    odom_pf_gap_ = norm(pf_pose(1:2) - ep_(1:2));
                    if pf_on_free_ && odom_pf_gap_ > 0.3 && odom_pf_gap_ < 4.0
                        public_vars.odom_pose(1:2)      = pf_pose(1:2);
                        public_vars.odom_tracking_steps = 0;
                    elseif ~pf_on_free_
                        Np_ = size(public_vars.particles, 1);
                        xlim_ = read_only_vars.map.limits;
                        public_vars.particles(:,1) = xlim_(1) + (xlim_(3)-xlim_(1)) * rand(Np_,1);
                        public_vars.particles(:,2) = xlim_(2) + (xlim_(4)-xlim_(2)) * rand(Np_,1);
                        public_vars.particles(:,3) = -pi + 2*pi * rand(Np_,1);
                        public_vars.estimated_pose      = nan(1,3);
                        public_vars.odom_pose           = nan(1,3);
                        public_vars.odom_tracking_steps = 0;
                        public_vars.spin_done           = false;
                        public_vars.spin_step           = 0;
                        public_vars.path_planned        = false;
                        public_vars.pf_stable_count     = 0;
                        public_vars.pf_last_estimate    = nan(1,2);
                    end
                end
            end
        end

        public_vars.motion_vector = [-0.3, -0.3];
        public_vars.pose_history  = [];

        if ~isempty(public_vars.estimated_pose) && ~any(isnan(public_vars.estimated_pose))
            ep = public_vars.estimated_pose;
            lp = public_vars.last_escape_pos;
            if ~any(isnan(lp)) && norm(ep(1:2) - lp) < 2.0
                public_vars.backup_cycle_count = public_vars.backup_cycle_count + 1;
            else
                public_vars.backup_cycle_count = 1;
            end
            public_vars.last_escape_pos = ep(1:2);
        end

        LOST_THRESHOLD = 5;
        if ~gnss_ok && public_vars.backup_cycle_count >= LOST_THRESHOLD
            Np_ = size(public_vars.particles, 1);
            lim = read_only_vars.map.limits;
            public_vars.particles(:,1) = lim(1) + (lim(3)-lim(1)) * rand(Np_,1);
            public_vars.particles(:,2) = lim(2) + (lim(4)-lim(2)) * rand(Np_,1);
            public_vars.particles(:,3) = -pi + 2*pi * rand(Np_,1);
            public_vars.estimated_pose      = nan(1,3);
            public_vars.odom_pose           = nan(1,3);
            public_vars.pose_history        = [];
            public_vars.path_planned        = false;
            public_vars.spin_done           = false;
            public_vars.spin_step           = 0;
            public_vars.phantom_goal_count  = 0;
            public_vars.odom_tracking_steps = 0;
            public_vars.backup_cycle_count  = 0;
            public_vars.backup_counter      = 0;
            public_vars.pf_stable_count     = 0;
            public_vars.pf_last_estimate    = nan(1,2);
        else
            if public_vars.backup_cycle_count >= 3
                public_vars.backup_counter = 35;
            else
                public_vars.backup_counter = 19;
            end
            if ~gnss_ok
                Np = size(public_vars.particles, 1);
                public_vars.particles(:,1) = public_vars.particles(:,1) + 0.3*randn(Np,1);
                public_vars.particles(:,2) = public_vars.particles(:,2) + 0.3*randn(Np,1);
            end
        end
    elseif min_ld_all < CAUTION
        scale = (min_ld_all - DANGER) / (CAUTION - DANGER);
        public_vars.motion_vector = public_vars.motion_vector * max(0.2, scale);
    end
end

end


function free = map_cell_free(x, y, discrete_map, map_limits, step)
% Returns true if world coordinate (x,y) falls on a free cell.
% Out-of-bounds coordinates are treated as free.
    grid = discrete_map.map;
    [nrows, ncols] = size(grid);
    col = round((x - map_limits(1)) / step) + 1;
    row = round((y - map_limits(2)) / step) + 1;
    if row < 1 || row > nrows || col < 1 || col > ncols
        free = true;
        return;
    end
    free = (grid(row, col) == 0);
end

function d = angle_diff(a, b)
% Signed shortest angular difference from b to a, wrapped to [-pi, pi].
    d = mod(a - b + pi, 2*pi) - pi;
end
