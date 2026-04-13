function [weights] = weight_particles(particle_measurements, lidar_distances)

sigma  = 0.4;
N      = size(particle_measurements, 1);
log_w  = zeros(N, 1);

for i = 1:N
    e        = particle_measurements(i,:) - lidar_distances;
    log_w(i) = -0.5 * sum((e / sigma).^2);
end

log_w   = log_w - max(log_w);
weights = exp(log_w);
weights = weights / sum(weights);

end
