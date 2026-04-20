function [new_mu, new_sigma] = kf_measure(mu, sigma, z, kf)

if isempty(mu) || isempty(sigma) || isempty(z) || any(isnan(z))
    new_mu    = mu;
    new_sigma = sigma;
    return
end

C = kf.C;  % 2x3
Q = kf.Q;  % 2x2

S = C * sigma * C' + Q;
K = sigma * C' / S;

new_mu    = mu + K * (z(:) - C * mu(:));
new_sigma = (eye(3) - K * C) * sigma;

end
