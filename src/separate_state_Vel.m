function [R_, v_, p_, d0, d1, d2, d3, ba_, bg_] = separate_state_Vel(X, theta)
    R_ = X(:, 1:3);
    v_ = X(:, 4);
    p_ = X(:, 5);
    d0 = X(:, 6);
    d1 = X(:, 7);
    d2 = X(:, 8);
    d3 = X(:, 9);
    ba_ = theta(1:3);
    bg_ = theta(4:6);
end
