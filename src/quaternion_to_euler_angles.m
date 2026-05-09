function euler_angles = quaternion_to_euler_angles(quaternion)
    x = quaternion(1); y = quaternion(2); z = quaternion(3); w = quaternion(4);
    norm_q = sqrt(x^2 + y^2 + z^2 + w^2);
    x = x / norm_q; y = y / norm_q; z = z / norm_q; w = w / norm_q;
    sinr_cosp = 2 * (w * x + y * z);
    cosr_cosp = 1 - 2 * (x * x + y * y);
    roll = atan2(sinr_cosp, cosr_cosp);
    sinp = 2 * (w * y - z * x);
    if abs(sinp) >= 1
        pitch = sign(sinp) * pi / 2;
    else
        pitch = asin(sinp);
    end
    siny_cosp = 2 * (w * z + x * y);
    cosy_cosp = 1 - 2 * (y * y + z * z);
    yaw = atan2(siny_cosp, cosy_cosp);
    euler_angles = rad2deg([roll; pitch; yaw]);
end
