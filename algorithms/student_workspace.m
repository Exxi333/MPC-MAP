function [public_vars] = student_workspace(read_only_vars, public_vars)

N_SPIN         = 25;    % spin steps for PF convergence (indoor/GNSS-denied only)
N_PLAN_GNSS    = 5;     % plan after N steps when GNSS available
STUCK_STEPS    = 30;

% ── Initialisation ────────────────────────────────────────────────────────
if read_only_vars.counter == 1
    public_vars = init_particle_filter(read_only_vars, public_vars);
    public_vars = init_kalman_filter(read_only_vars, public_vars);

    public_vars.path           = [];
    public_vars.pp_target_idx  = 1;
    public_vars.motion_vector  = [0, 0];
    public_vars.path_planned   = false;
    public_vars.estimated_pose = nan(1, 3);
    public_vars.gnss_samples   = [];
    public_vars.gnss_init_done = false;
    public_vars.gnss_prev_ok   = false;
    public_vars.stuck_counter      = 0;
    public_vars.last_dist_goal     = inf;
    public_vars.spin_done          = false;
    public_vars.kf_pos_history     = [];
    public_vars.kf_vel_heading     = nan;
    public_vars.vel_heading_locked = false;
    public_vars.L_d                = 1.5;   % outdoor default; shrinks in indoor zone
    public_vars.backup_counter     = 0;     % steps remaining in backup maneuver
    public_vars.rotate_counter     = 0;     % steps remaining in post-backup rotation
    public_vars.rotate_dir         = 1;     % +1 = CCW, -1 = CW
    public_vars.pending_align      = false; % align to first path waypoint after next replan
    public_vars.kf_pos_used        = false; % true when KF xy is the active position source
end

% ── GNSS state (checked every step) ──────────────────────────────────────
gnss    = read_only_vars.gnss_position;
gnss_ok = ~isempty(gnss) && ~any(isnan(gnss));

% Accumulate GNSS samples and init KF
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

% ── KF velocity heading (used to anchor PF theta while GNSS is available) ──
% The LIDAR has heading ambiguity at many positions.  The KF x,y track is
% smooth (~0.3 m accuracy), so the displacement over a 20-step window gives
% a reliable heading estimate (~15° error for 1.6 m travel) that the LIDAR
% alone cannot provide in symmetric or corridor-like environments.
VEL_WIN     = 20;   % steps
VEL_MIN_M   = 1.0;  % min displacement (m) before trusting the estimate
VEL_ALPHA   = 0.3;  % EMA weight for incoming estimate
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
                % Angle-aware EMA
                dh = mod(new_hdg - public_vars.kf_vel_heading + pi, 2*pi) - pi;
                public_vars.kf_vel_heading = mod( ...
                    public_vars.kf_vel_heading + VEL_ALPHA * dh + pi, 2*pi) - pi;
            end
        end
    end
end

% When velocity heading becomes available for the first time, force a replan
% and correct KF theta so dead-reckoning in the GNSS-denied zone is accurate.
if ~public_vars.vel_heading_locked && ~isnan(public_vars.kf_vel_heading)
    % Sanity check: vel_hdg must not point ~180° away from goal direction.
    % If it does, the robot probably moved in the wrong direction early on
    % (wrong initial PF heading) and the displacement heading is flipped.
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
    public_vars.path_planned  = false;   % force replan
    public_vars.pose_history  = [];      % flush stale heading from window
    % Fix KF theta — it started at 0 but the real heading is kf_vel_heading.
    % This is essential: wrong KF theta → EKF dead-reckoning drifts laterally.
    if ~isempty(public_vars.mu) && ~any(isnan(public_vars.mu))
        public_vars.mu(3)       = public_vars.kf_vel_heading;
        public_vars.sigma(3,3)  = (0.35)^2;   % ~20° uncertainty on theta
    end
end

% GNSS loss: reinit PF around last KF pose + replan from accurate entry position
if public_vars.gnss_prev_ok && ~gnss_ok
    if ~isempty(public_vars.mu) && ~any(isnan(public_vars.mu))
        kf = public_vars.mu(:)';
        N  = size(public_vars.particles, 1);
        public_vars.particles(:,1) = kf(1) + 0.5 * randn(N,1);
        public_vars.particles(:,2) = kf(2) + 0.5 * randn(N,1);
        if ~isnan(public_vars.kf_vel_heading)
            public_vars.particles(:,3)  = public_vars.kf_vel_heading + 0.3 * randn(N,1);
            public_vars.mu(3)           = public_vars.kf_vel_heading;
            public_vars.sigma(3,3)      = (0.35)^2;
        else
            public_vars.particles(:,3) = kf(3) + 0.3 * randn(N,1);
        end
        public_vars.spin_done = true;
    end
    % Replan from the exact zone-entry position and switch to indoor L_d.
    public_vars.path_planned = false;
    public_vars.pose_history = [];
    public_vars.L_d          = 0.8;
end

% GNSS recovery: replan from re-acquired GNSS position + restore outdoor L_d
if ~public_vars.gnss_prev_ok && gnss_ok
    public_vars.path_planned = false;
    public_vars.L_d          = 1.5;
end

public_vars.gnss_prev_ok = gnss_ok;

% ── Spin phase: only when GNSS not available and not yet done ─────────────
spinning = false;
if ~gnss_ok && ~public_vars.spin_done
    public_vars.motion_vector = [0.5, -0.5];
    spinning = true;
    if read_only_vars.counter > N_SPIN
        public_vars.spin_done = true;
        spinning = false;
    end
end

% ── GNSS anchor ───────────────────────────────────────────────────────────
% Redistribute particle x,y around the KF position (filtered GNSS) each
% step.  When a reliable velocity heading is available, also anchor theta —
% this breaks the LIDAR heading ambiguity that otherwise traps PF in the
% wrong local minimum throughout the GNSS zone.
if gnss_ok
    Np = size(public_vars.particles, 1);
    if ~isempty(public_vars.mu) && ~any(isnan(public_vars.mu))
        anchor   = public_vars.mu(1:2)';   % KF position — smooth & accurate
        sig_anch = 0.5;
    else
        anchor   = gnss(:)';               % fallback to raw GNSS
        sig_anch = 1.0;
    end
    public_vars.particles(:,1) = anchor(1) + sig_anch * randn(Np,1);
    public_vars.particles(:,2) = anchor(2) + sig_anch * randn(Np,1);

    if public_vars.vel_heading_locked && ~isempty(public_vars.mu) && ~any(isnan(public_vars.mu))
        public_vars.particles(:,3) = public_vars.mu(3) + 0.4*randn(Np,1);
    end
end

% ── GNSS-denied theta anchor ──────────────────────────────────────────────
% Without GNSS the LIDAR alone has 180° ambiguity in corridor-like spaces,
% causing the PF heading to flip between θ and θ±180° repeatedly.
% Using the KF mu(3) — propagated accurately from kf_vel_heading via motion
% commands — as a heading prior prevents these flips while still letting
% the LIDAR refine within the ±0.4 rad (±23°) window.
if ~gnss_ok && ~isempty(public_vars.mu) && ~any(isnan(public_vars.mu))
    Np = size(public_vars.particles, 1);
    public_vars.particles(:,3) = public_vars.mu(3) + 0.4 * randn(Np, 1);
end

% ── Localisation ──────────────────────────────────────────────────────────
public_vars.particles = update_particle_filter(read_only_vars, public_vars);
pf_pose               = estimate_pose(public_vars);

[public_vars.mu, public_vars.sigma] = update_kalman_filter(read_only_vars, public_vars);

% Pose selection:
%   GNSS ok, hdg locked → full KF pose (x,y from GNSS; theta from odometry)
%   GNSS ok, hdg not yet → KF position + PF heading
%   GNSS off, KF valid  → KF dead-reckoning xy + PF heading
%                         KF dead-reckoning is stable (anchored to last
%                         known GNSS position; cannot jump 2 m in 1 step).
%                         PF xy jumps to LIDAR local-minima on GNSS loss,
%                         so we drop it for position in GNSS-denied zone.
%   no KF               → fall back to PF only
kf_valid = ~isempty(public_vars.mu) && ~any(isnan(public_vars.mu)) && ...
           public_vars.gnss_init_done;
pf_valid = ~isempty(pf_pose) && ~any(isnan(pf_pose));

if gnss_ok && kf_valid
    if public_vars.vel_heading_locked
        new_pose = public_vars.mu(:)';                          % full KF pose
    elseif pf_valid
        new_pose = [public_vars.mu(1), public_vars.mu(2), pf_pose(3)]; % KF pos + PF hdg
    else
        new_pose = public_vars.mu(:)';
    end
elseif ~gnss_ok && kf_valid
    % GNSS-denied: choose position source based on KF-PF agreement.
    %   |KF-PF| < 1.5 m → KF xy (dead-reckoning, no position jumps on GNSS loss).
    %   |KF-PF| ≥ 1.5 m → KF has accumulated too much drift; fall back to
    %                      LIDAR-anchored PF position (no cumulative error).
    % Theta always from PF (LIDAR angular matching beats dead-reckoning).
    if pf_valid
        kf_pf_dist     = norm([public_vars.mu(1) - pf_pose(1), ...
                               public_vars.mu(2) - pf_pose(2)]);
        KF_DRIFT_LIMIT = 1.5;   % m
        was_kf = isfield(public_vars,'kf_pos_used') && public_vars.kf_pos_used;
        if kf_pf_dist < KF_DRIFT_LIMIT
            new_pose = [public_vars.mu(1), public_vars.mu(2), pf_pose(3)];
            public_vars.kf_pos_used = true;
        else
            new_pose = pf_pose;
            if was_kf
                % First step of KF→PF transition: flush stale pose history
                % and trigger a fresh replan so the robot doesn't follow a
                % path computed from the old (drifted) KF position.
                public_vars.pose_history = [];
                public_vars.path_planned = false;
            end
            public_vars.kf_pos_used = false;
        end
    else
        new_pose = public_vars.mu(:)';
        public_vars.kf_pos_used = true;
    end
elseif pf_valid
    new_pose = pf_pose;
else
    new_pose = public_vars.estimated_pose;
end

% Exponentially weighted window over the last POSE_WIN raw estimates.
% POSE_WIN=10 / DECAY=0.8 → effective ~5-step smoothing of GNSS noise;
% combined with L_d=1.5m this prevents micro-corrections from noise.
POSE_WIN = 10;
DECAY    = 0.8;

if ~isempty(new_pose) && ~any(isnan(new_pose))
    if ~isfield(public_vars, 'pose_history') || isempty(public_vars.pose_history)
        public_vars.pose_history = new_pose;
    else
        public_vars.pose_history = [public_vars.pose_history; new_pose];
        if size(public_vars.pose_history, 1) > POSE_WIN
            public_vars.pose_history = public_vars.pose_history(end-POSE_WIN+1:end, :);
        end
    end
end

if ~isfield(public_vars, 'pose_history') || isempty(public_vars.pose_history)
    public_vars.estimated_pose = new_pose;
else
    n = size(public_vars.pose_history, 1);
    w = DECAY .^ ((n-1):-1:0)';   % w(end)=1 (newest), w(1)=DECAY^(n-1)
    w = w / sum(w);

    pos_mean   = w' * public_vars.pose_history(:, 1:2);
    theta_mean = atan2(w' * sin(public_vars.pose_history(:, 3)), ...
                       w' * cos(public_vars.pose_history(:, 3)));
    public_vars.estimated_pose = [pos_mean, theta_mean];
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
    if public_vars.stuck_counter >= STUCK_STEPS
        public_vars.path_planned  = false;
        public_vars.stuck_counter = 0;
        plan_now = true;

        % Theta re-init: if velocity heading is available, recentre there;
        % otherwise spread uniformly to escape wrong LIDAR local minima.
        N = size(public_vars.particles, 1);
        if ~isnan(public_vars.kf_vel_heading)
            public_vars.particles(:,3) = public_vars.kf_vel_heading + 0.4*randn(N,1);
        else
            public_vars.particles(:,3) = -pi + 2*pi * rand(N,1);
        end

        % Flush stale pose history so the wrong heading doesn't persist
        % in the windowed average for several more steps.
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

        % After a backup maneuver, align to the first path waypoint before
        % running pure-pursuit — otherwise the robot turns toward the goal
        % (which may be through a wall) instead of the actual corridor.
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
% Priority: backup escape > post-backup rotation > normal tracking.
OMEGA_ROT = 1.5;   % rad/s for in-place rotation after backup
d_iw      = read_only_vars.agent_drive.interwheel_dist;

if public_vars.backup_counter > 0
    % Phase 1 — reverse straight away from wall
    public_vars.motion_vector  = [-0.3, -0.3];
    public_vars.backup_counter = public_vars.backup_counter - 1;

    if public_vars.backup_counter == 0
        % Backup done — replan from new position, then align to first waypoint.
        public_vars.path_planned  = false;
        public_vars.pose_history  = [];
        public_vars.pending_align = true;
    end

elseif public_vars.rotate_counter > 0
    % Phase 2 — rotate in place toward first path waypoint.
    vTurn = OMEGA_ROT * d_iw / 2;
    public_vars.motion_vector  = [ public_vars.rotate_dir * vTurn, ...
                                  -public_vars.rotate_dir * vTurn];
    public_vars.rotate_counter = public_vars.rotate_counter - 1;

elseif ~spinning && public_vars.path_planned
    if gnss_ok && ~public_vars.vel_heading_locked
        % Drive straight until vel_hdg locks — avoids spinning caused by
        % wrong initial PF heading, and gives clean displacement data so
        % the vel_hdg estimate converges quickly.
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
% Only armed when no escape maneuver is already active.
if ~isempty(read_only_vars.lidar_distances) && ...
        public_vars.backup_counter == 0 && public_vars.rotate_counter == 0
    min_ld  = min(read_only_vars.lidar_distances);
    DANGER  = 0.30;   % m — start backup+rotate escape
    CAUTION = 0.70;   % m — proportional speed reduction
    if min_ld < DANGER
        public_vars.motion_vector  = [-0.3, -0.3];
        public_vars.backup_counter = 19;
        % Flush pose-smoothing history immediately.
        public_vars.pose_history = [];
        % Scatter particles so the PF can escape its collapsed wrong cluster
        if ~gnss_ok
            Np = size(public_vars.particles, 1);
            public_vars.particles(:,1) = public_vars.particles(:,1) + 0.3*randn(Np,1);
            public_vars.particles(:,2) = public_vars.particles(:,2) + 0.3*randn(Np,1);
        end
    elseif min_ld < CAUTION
        scale = (min_ld - DANGER) / (CAUTION - DANGER);
        public_vars.motion_vector = public_vars.motion_vector * max(0.2, scale);
    end
end

end


function d = angle_diff(a, b)
% Signed shortest angular difference from b to a, wrapped to [-pi, pi].
    d = mod(a - b + pi, 2*pi) - pi;
end
