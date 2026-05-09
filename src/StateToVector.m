function x39 = StateToVector(X, theta)
    R_ = X(:, 1:3);
    v_ = X(:, 4);
    p_ = X(:, 5);
    d0 = X(:, 6);
    d1 = X(:, 7);
    d2 = X(:, 8);
    d3 = X(:, 9);
    fv0 = X(:, 10);
    fv1 = X(:, 11);
    fv2 = X(:, 12);
    fv3 = X(:, 13);
    ba = theta(1:3);
    bg = theta(4:6);
    rot = RotLog(R_);
    x39 = [rot; p_; v_; ba; bg; d0; d1; d2; d3; fv0; fv1; fv2; fv3];
end
