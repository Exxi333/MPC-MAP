function pdf_vals = norm_pdf(x, mu, sigma)
%NORM_PDF  Probability density function of the normal (Gaussian) distribution.
%
%   pdf_vals = norm_pdf(x, mu, sigma)
%
%   Arguments:
%     x     – values at which to evaluate the PDF (scalar or array)
%     mu    – mean of the distribution
%     sigma – standard deviation (must be > 0)
%
%   Returns:
%     pdf_vals – PDF evaluated at each element of x (same shape as x)
%
%   Formula:  f(x) = 1 / (sigma * sqrt(2*pi)) * exp(-(x-mu)^2 / (2*sigma^2))

pdf_vals = (1 ./ (sigma .* sqrt(2 .* pi))) .* exp(-((x - mu).^2) ./ (2 .* sigma.^2));

end
