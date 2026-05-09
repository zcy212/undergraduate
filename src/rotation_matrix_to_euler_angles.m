function euler_angles = rotation_matrix_to_euler_angles(rotation_matrix)
    quaternion = rotation_matrix_to_quaternion(rotation_matrix);
    euler_angles = quaternion_to_euler_angles(quaternion);
    euler_angles = euler_angles(:);
end
