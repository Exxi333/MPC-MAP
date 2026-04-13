function [new_particles] = resample_particles(particles, weights)

N            = size(particles, 1);
new_particles = zeros(N, size(particles, 2));
cumulative   = cumsum(weights);
step         = 1 / N;
pos          = rand * step;

j = 1;
for i = 1:N
    while pos > cumulative(j)
        j = j + 1;
    end
    new_particles(i,:) = particles(j,:);
    pos = pos + step;
end

end
