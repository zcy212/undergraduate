function G = reset_jacobian_leftinv_vel(delta)
    delta = reshape(delta, [], 1);
    if numel(delta) ~= 27
        error('reset_jacobian_leftinv_vel expects a 27x1 correction.');
    end

    % State order: [rot; p; v; ba; bg; d0; d1; d2; d3].
    % The group algebra internally follows [rot; v; p; d0; d1; d2; d3],
    % matching the columns used by exp_extended_leftinv_vel.
    group_filter_idx = [1:9, 16:27];
    filter_to_internal = [1:3, 7:9, 4:6, 10:21];
    internal_to_filter = [1:3, 7:9, 4:6, 10:21];

    delta_filter = delta(group_filter_idx);
    delta_internal = delta_filter(filter_to_internal);

    ad_delta = ad_sek3(delta_internal);
    G_internal = eye(21) - 0.5 * ad_delta + (1 / 12) * (ad_delta * ad_delta);
    G_filter = G_internal(internal_to_filter, filter_to_internal);

    G = eye(27);
    G(group_filter_idx, group_filter_idx) = G_filter;
end

function ad_x = ad_sek3(x)
    omega = x(1:3);
    ad_x = zeros(21, 21);
    ad_x(1:3, 1:3) = skew(omega);

    for block_start = 4:3:19
        rho = x(block_start:block_start + 2);
        ad_x(block_start:block_start + 2, 1:3) = skew(rho);
        ad_x(block_start:block_start + 2, block_start:block_start + 2) = skew(omega);
    end
end
