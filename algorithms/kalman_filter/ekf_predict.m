function [new_mu, new_sigma] = ekf_predict(mu, sigma, u, kf, T)

if isempty(mu) || isempty(sigma)
    new_mu    = mu;
    new_sigma = sigma;
    return
end

d     = 0.2;                        % inter-wheel distance (m)
vR    = u(1);  vL = u(2);
v     = (vR + vL) / 2;
omega = (vR - vL) / d;

theta  = mu(3);
dtheta = omega * T;
phi    = theta + dtheta / 2;        % midpoint heading

% Nonlinear state transition g(mu, u)
new_mu    = mu;
new_mu(1) = mu(1) + v * cos(phi) * T;
new_mu(2) = mu(2) + v * sin(phi) * T;
new_mu(3) = mu(3) + dtheta;

% Jacobian G = dg/dmu
G = [1, 0, -v * sin(phi) * T;
     0, 1,  v * cos(phi) * T;
     0, 0,  1              ];

new_sigma = G * sigma * G' + kf.R;

end
