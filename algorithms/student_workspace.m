function [public_vars] = student_workspace(read_only_vars, public_vars)
%STUDENT_WORKSPACE  Week 2 – Uncertainty
%
%  Phase 1 (counter 1..N_SAMPLES):
%    Robot is held still; LiDAR and GNSS measurements are accumulated.
%    After N_SAMPLES steps the sensor analysis (Tasks 2-4) is triggered once.
%
%  Phase 2 (counter > N_SAMPLES):
%    Normal simulation loop: particle filter, Kalman filter, pose estimation,
%    path planning, and motion control.  For the indoor_1 map (Task 5) the
%    blind dead-reckoning sequence defined in plan_motion.m takes over.

% ---------------------------------------------------------------------------
% Persistent storage for sensor data and a "done" flag
% ---------------------------------------------------------------------------
persistent lidar_history gnss_history analysis_done

N_SAMPLES = 150;   % number of static measurement frames to collect

% ---------------------------------------------------------------------------
% Initialisation (first iteration only)
% ---------------------------------------------------------------------------
if read_only_vars.counter == 1
    lidar_history  = zeros(0, 8);
    gnss_history   = zeros(0, 2);
    analysis_done  = false;

    public_vars = init_particle_filter(read_only_vars, public_vars);
    public_vars = init_kalman_filter(read_only_vars, public_vars);
end

% ---------------------------------------------------------------------------
% PHASE 1 — Static data collection  (Tasks 2, 3, 4)
% ---------------------------------------------------------------------------
if read_only_vars.counter <= N_SAMPLES

    % Keep the robot perfectly still
    public_vars.motion_vector = [0, 0];

    % Accumulate LiDAR readings (one 1×8 row per step)
    lidar_history(end+1, :) = read_only_vars.lidar_distances;

    % Accumulate GNSS readings — skip frames where GNSS is denied (NaN)
    gp = read_only_vars.gnss_position;
    if ~any(isnan(gp))
        gnss_history(end+1, :) = gp;
    end

    % Run analysis exactly once when we have enough data
    if read_only_vars.counter == N_SAMPLES && ~analysis_done
        analysis_done = true;
        sensor_analysis(lidar_history, gnss_history);
    end

    % Return a placeholder pose; filtering is not active yet
    public_vars.estimated_pose = nan(1, 3);
    return
end

% ---------------------------------------------------------------------------
% PHASE 2 — Normal operation
% ---------------------------------------------------------------------------

% 9. Update particle filter
public_vars.particles = update_particle_filter(read_only_vars, public_vars);

% 10. Update Kalman filter
[public_vars.mu, public_vars.sigma] = update_kalman_filter(read_only_vars, public_vars);

% 11. Estimate current robot position
public_vars.estimated_pose = estimate_pose(public_vars);

% 12. Path planning
public_vars.path = plan_path(read_only_vars, public_vars);

% 13. Plan next motion command
%     For the indoor_1 map (10 m wide arena) the dead-reckoning sequence in
%     plan_motion.m is activated.  For other maps the robot stays still so
%     that results from the data-collection phase remain the focus.
map_width = read_only_vars.map.limits(3) - read_only_vars.map.limits(1);
if abs(map_width - 10) < 0.1   % indoor_1 / indoor_2 / indoor_3 → navigate
    public_vars = plan_motion(read_only_vars, public_vars);
else
    public_vars.motion_vector = [0, 0];  % outdoor maps → stay still
end

end  % student_workspace


% ===========================================================================
%  LOCAL HELPER — sensor_analysis
%  Implements Tasks 2, 3, and 4.
% ===========================================================================
function sensor_analysis(lidar_data, gnss_data)
%SENSOR_ANALYSIS  Compute sensor statistics and generate plots.
%
%  lidar_data  – N×8 matrix of LiDAR distance measurements (metres)
%  gnss_data   – M×2 matrix of GNSS position measurements (metres)

fprintf('\n===== SENSOR ANALYSIS (Tasks 2-4) =====\n\n');

% ---- Task 2 — standard deviation ----------------------------------------

lidar_sigma = std(lidar_data, 0, 1);   % 1×8, one std per channel
fprintf('--- Task 2: Sensor Noise (sigma = std) ---\n');
fprintf('LiDAR sigma per channel (m):\n');
for ch = 1:8
    fprintf('  Channel %d (%3d deg): sigma = %.5f m\n', ch, (ch-1)*45, lidar_sigma(ch));
end
fprintf('Mean LiDAR sigma = %.5f m,  Std across channels = %.5f m\n', ...
        mean(lidar_sigma), std(lidar_sigma));

if ~isempty(gnss_data)
    gnss_sigma = std(gnss_data, 0, 1);   % 1×2
    fprintf('\nGNSS sigma:\n');
    fprintf('  X-axis: sigma = %.5f m\n', gnss_sigma(1));
    fprintf('  Y-axis: sigma = %.5f m\n', gnss_sigma(2));
else
    gnss_sigma = [NaN, NaN];
    fprintf('\nGNSS: no measurements collected (GNSS-denied zone).\n');
end

% ---- Task 3 — covariance matrices ----------------------------------------

lidar_cov = cov(lidar_data);   % 8×8
fprintf('\n--- Task 3: Covariance Matrices ---\n');
fprintf('LiDAR covariance matrix size: %d×%d\n', size(lidar_cov, 1), size(lidar_cov, 2));
fprintf('LiDAR diagonal (should equal sigma^2):\n');
for ch = 1:8
    fprintf('  Ch %d: diag = %.2e, sigma^2 = %.2e\n', ch, lidar_cov(ch,ch), lidar_sigma(ch)^2);
end

if ~isempty(gnss_data)
    gnss_cov = cov(gnss_data);   % 2×2
    fprintf('\nGNSS covariance matrix (%d×%d):\n', size(gnss_cov,1), size(gnss_cov,2));
    disp(gnss_cov);
    fprintf('GNSS diagonal (should equal sigma^2):\n');
    fprintf('  X: diag = %.2e, sigma^2 = %.2e\n', gnss_cov(1,1), gnss_sigma(1)^2);
    fprintf('  Y: diag = %.2e, sigma^2 = %.2e\n', gnss_cov(2,2), gnss_sigma(2)^2);
else
    gnss_cov = [];
end

% ---- Task 4 — normal PDF -------------------------------------------------
% norm_pdf is defined in algorithms/norm_pdf.m and is on the MATLAB path.

x_lidar = linspace(-5*max(lidar_sigma), 5*max(lidar_sigma), 500);
x_gnss  = linspace(-5*max([gnss_sigma, 0.01]), 5*max([gnss_sigma, 0.01]), 500);

pdf_lidar = norm_pdf(x_lidar, 0, mean(lidar_sigma));

% ---- Figure 2 — Histograms -----------------------------------------------
figure(2);
clf;
sgtitle('Task 2 – LiDAR Measurement Histograms', 'FontSize', 14, 'FontWeight', 'bold');
for ch = 1:8
    subplot(2, 4, ch);
    mu_ch = mean(lidar_data(:, ch));
    data_centered = lidar_data(:, ch) - mu_ch;   % centre on 0 for noise view
    histogram(data_centered, 20, 'Normalization', 'pdf', ...
              'FaceColor', [0.2 0.5 0.8], 'EdgeColor', 'white', 'FaceAlpha', 0.7);
    hold on;
    x_ch = linspace(min(data_centered)-0.01, max(data_centered)+0.01, 300);
    plot(x_ch, norm_pdf(x_ch, 0, lidar_sigma(ch)), 'r-', 'LineWidth', 1.5);
    xlabel('Residual (m)');
    ylabel('PDF');
    title(sprintf('Ch %d (%d°)\n\\sigma=%.4f m', ch, (ch-1)*45, lidar_sigma(ch)));
    grid on;
end

if ~isempty(gnss_data)
    figure(3);
    clf;
    sgtitle('Task 2 – GNSS Measurement Histograms', 'FontSize', 14, 'FontWeight', 'bold');
    labels = {'X-axis', 'Y-axis'};
    for ax = 1:2
        subplot(1, 2, ax);
        mu_ax = mean(gnss_data(:, ax));
        data_c = gnss_data(:, ax) - mu_ax;
        histogram(data_c, 20, 'Normalization', 'pdf', ...
                  'FaceColor', [0.2 0.7 0.4], 'EdgeColor', 'white', 'FaceAlpha', 0.7);
        hold on;
        x_ax = linspace(min(data_c)-0.01, max(data_c)+0.01, 300);
        plot(x_ax, norm_pdf(x_ax, 0, gnss_sigma(ax)), 'r-', 'LineWidth', 1.5);
        xlabel('Residual (m)');
        ylabel('PDF');
        title(sprintf('GNSS %s\n\\sigma=%.4f m', labels{ax}, gnss_sigma(ax)));
        grid on;
    end
end

% ---- Figure 4 — Normal PDFs (Task 4) ------------------------------------
figure(4);
clf;
hold on;

% LiDAR — use channel 1 sigma (mu = 0)
sigma_lidar_ch1 = lidar_sigma(1);
x_plot = linspace(-0.15, 0.15, 600);
plot(x_plot, norm_pdf(x_plot, 0, sigma_lidar_ch1), 'b-', 'LineWidth', 2);

% GNSS — use X-axis sigma (mu = 0)
if ~isnan(gnss_sigma(1))
    sigma_gnss_x = gnss_sigma(1);
    plot(x_plot, norm_pdf(x_plot, 0, sigma_gnss_x), 'g-', 'LineWidth', 2);
    legend(sprintf('LiDAR ch1 (\\sigma=%.4f m)', sigma_lidar_ch1), ...
           sprintf('GNSS X   (\\sigma=%.4f m)', sigma_gnss_x), ...
           'Location', 'best');
else
    legend(sprintf('LiDAR ch1 (\\sigma=%.4f m)', sigma_lidar_ch1), 'Location', 'best');
end

xlabel('x (m)');
ylabel('Probability Density');
title('Task 4 – Normal PDF of Sensor Noise (\mu = 0)', 'FontSize', 13);
grid on;
hold off;

fprintf('\nPlots generated in Figure 2 (LiDAR histograms), ');
fprintf('Figure 3 (GNSS histograms), Figure 4 (Normal PDFs).\n');
fprintf('========================================\n\n');

end  % sensor_analysis
