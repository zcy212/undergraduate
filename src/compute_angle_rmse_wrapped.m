function rmse_xyz = compute_angle_rmse_wrapped(angle_est_deg, angle_true_deg)
% compute_angle_rmse_wrapped  Euler-angle RMSE with wrapToPi-equivalent handling.
% Inputs are expected in degrees because the existing plotting helpers use deg.
% Output is returned in radians so the callers match their documented units.

    err_rad = deg2rad(angle_est_deg - angle_true_deg);
    err_rad = mod(err_rad + pi, 2 * pi) - pi;
    rmse_xyz = sqrt(mean(err_rad.^2, 2));
end
