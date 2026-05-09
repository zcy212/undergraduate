function x27 = StateToVector_Vel(X, theta)
    R_ = X(:, 1:3);
    v_ = X(:, 4);
    p_ = X(:, 5);
    d0 = X(:, 6);
    d1 = X(:, 7);
    d2 = X(:, 8);
    d3 = X(:, 9);
    ba = theta(1:3);
    bg = theta(4:6);
    rot = RotLog(R_);
    x27 = [rot; p_; v_; ba; bg; d0; d1; d2; d3];
end
