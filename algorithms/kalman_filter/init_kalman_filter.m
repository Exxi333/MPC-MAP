function [public_vars] = init_kalman_filter(read_only_vars, public_vars)

% Measurement matrix: GNSS observes x and y only
public_vars.kf.C = [1 0 0;
                    0 1 0];

% Q: measurement noise covariance — filled after GNSS calibration in student_workspace
public_vars.kf.Q = eye(2);

% R: process noise covariance (tuned; see report)
public_vars.kf.R = diag([0.01, 0.01, 0.005]);

public_vars.mu    = [];
public_vars.sigma = [];

% Flag: 0 = collecting GNSS samples, 1 = EKF running
public_vars.kf_ready    = 0;
public_vars.gnss_samples = [];

end
