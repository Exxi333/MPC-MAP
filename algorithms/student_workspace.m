function [public_vars] = student_workspace(read_only_vars, public_vars)

% ── Phase lengths ──────────────────────────────────────────────────────────
N_CALIB = 150;   % steps of standstill GNSS collection (Task 1)

% ── One-time initialisation ────────────────────────────────────────────────
if read_only_vars.counter == 1
    public_vars = init_particle_filter(read_only_vars, public_vars);
    public_vars = init_kalman_filter(read_only_vars, public_vars);

    public_vars.path          = make_path();
    public_vars.pp_target_idx = 1;
    public_vars.motion_vector = [0, 0];
end

% ── Phase 1: GNSS calibration (robot stationary) ───────────────────────────
if read_only_vars.counter <= N_CALIB
    public_vars.motion_vector = [0, 0];

    gp = read_only_vars.gnss_position;
    if ~any(isnan(gp))
        public_vars.gnss_samples = [public_vars.gnss_samples; gp(:)'];
    end

    if read_only_vars.counter == N_CALIB
        public_vars = finish_calibration(public_vars);
    end

    public_vars.estimated_pose = nan(1, 3);
    return
end

% ── Phase 2: EKF + motion control ─────────────────────────────────────────
[public_vars.mu, public_vars.sigma] = update_kalman_filter(read_only_vars, public_vars);

public_vars.estimated_pose = public_vars.mu(:)';

public_vars = plan_motion(read_only_vars, public_vars);

end


% ──────────────────────────────────────────────────────────────────────────
function public_vars = finish_calibration(public_vars)
% Compute GNSS mean + covariance → set Q and initial EKF belief

samples = public_vars.gnss_samples;
mu_gnss = mean(samples, 1);          % [mu_x, mu_y]
Q       = cov(samples);              % 2x2 measurement noise covariance

public_vars.kf.Q = Q;

% Initial belief: Task 4 mode — position from GNSS, heading unknown
mu_0    = [mu_gnss(1); mu_gnss(2); pi/2];
sigma_0 = diag([Q(1,1), Q(2,2), (pi/2)^2]);

%── Uncomment for Task 3 (known initial pose, zero uncertainty) ──
mu_0    = [2; 2; pi/2];
sigma_0 = zeros(3, 3);

public_vars.mu    = mu_0;
public_vars.sigma = sigma_0;

fprintf('GNSS calib: mu=[%.3f, %.3f]  sigma_x=%.4f  sigma_y=%.4f\n', ...
        mu_gnss(1), mu_gnss(2), sqrt(Q(1,1)), sqrt(Q(2,2)));

end


% ──────────────────────────────────────────────────────────────────────────
function path = make_path()
% L-shaped route avoiding the central polygon obstacle in outdoor_1.
% (2,2) → north to (2,8) → east to (16,8) → south to (16,2)

seg  = @(a, b, n) [linspace(a(1),b(1),n)', linspace(a(2),b(2),n)'];
path = [
    seg([2,2],  [2,8],  30);
    seg([2,8],  [16,8], 50);
    seg([16,8], [16,2], 25);
];

end
