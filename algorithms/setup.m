% =========================================================================
% SETUP — Week 2: Uncertainty
% =========================================================================
% Choose the configuration that matches the current task:
%
%   TASKS 2-4 (Sensor Uncertainty, Covariance, PDF):
%       Use outdoor_1 map — GNSS is available everywhere.
%       The robot is placed at a suitable static position.
%
%   TASK 5 (Motion Uncertainty / Blind Navigation):
%       Use indoor_1 map with start at (1,1,pi/2).
%       Comment out the outdoor block and uncomment the indoor block.
% =========================================================================

% --- Default: outdoor_1 for Tasks 2-4 (sensor data collection) -----------
%start_position = [4, 2, 0];        % (x, y, theta)  — open area with walls visible
%map_name       = 'maps/outdoor_1.txt';

% --- Alternative: indoor_1 for Task 5 (blind navigation) -----------------
 start_position = [1, 1, pi/2];
 map_name       = 'maps/indoor_1.txt';
