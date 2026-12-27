use verim::Vec3;

/// Compose translation, angular motion and rotated local velocity about positive Y.
pub fn platform_world_velocity(
    v_island: Vec3,
    omega_y: f32,
    lever_arm: Vec3,
    yaw_rad: f32,
    v_local: Vec3,
) -> Vec3 {
    let (sin, cos) = verim::sin_cos(yaw_rad);
    v_island
        + Vec3::new(omega_y * lever_arm.z, 0.0, -omega_y * lever_arm.x)
        + Vec3::new(
            cos * v_local.x + sin * v_local.z,
            v_local.y,
            cos * v_local.z - sin * v_local.x,
        )
}

/// Convert a world velocity back to the island-local frame.
pub fn platform_local_velocity(
    v_island: Vec3,
    omega_y: f32,
    lever_arm: Vec3,
    yaw_rad: f32,
    v_world: Vec3,
) -> Vec3 {
    let (sin, cos) = verim::sin_cos(yaw_rad);
    let relative =
        v_world - v_island - Vec3::new(omega_y * lever_arm.z, 0.0, -omega_y * lever_arm.x);
    Vec3::new(
        cos * relative.x - sin * relative.z,
        relative.y,
        sin * relative.x + cos * relative.z,
    )
}
