use verim::{DVec2, DVec3, Vec2, Vec3, canonicalize_zero_f32};

fn platform_motion(v_island: Vec3, omega_y: f32, lever_arm: Vec3) -> DVec3 {
    let omega = f64::from(omega_y);
    DVec3::from(v_island)
        + DVec3::new(
            omega * f64::from(lever_arm.z),
            0.0,
            -omega * f64::from(lever_arm.x),
        )
}

fn rotate(v: DVec3, yaw_rad: f32) -> DVec3 {
    let (sin, cos) = verim::sin_cos(yaw_rad);
    let (sin, cos) = (f64::from(sin), f64::from(cos));
    DVec3::new(cos * v.x + sin * v.z, v.y, cos * v.z - sin * v.x)
}

fn narrow(v: DVec3) -> Vec3 {
    let component = |x: f64| canonicalize_zero_f32(x as f32);
    Vec3::new(component(v.x), component(v.y), component(v.z))
}

/// Compose translation, angular motion and rotated local velocity about positive Y.
pub fn platform_world_velocity(
    v_island: Vec3,
    omega_y: f32,
    lever_arm: Vec3,
    yaw_rad: f32,
    v_local: Vec3,
) -> Vec3 {
    narrow(platform_motion(v_island, omega_y, lever_arm) + rotate(v_local.into(), yaw_rad))
}

/// Convert a world velocity back to the island-local frame.
pub fn platform_local_velocity(
    v_island: Vec3,
    omega_y: f32,
    lever_arm: Vec3,
    yaw_rad: f32,
    v_world: Vec3,
) -> Vec3 {
    let relative = DVec3::from(v_world) - platform_motion(v_island, omega_y, lever_arm);
    narrow(rotate(relative, -yaw_rad))
}

fn platform_motion_2d(v_island: Vec2, omega_z: f32, lever_arm: Vec2) -> DVec2 {
    let r = DVec2::from(lever_arm);
    DVec2::from(v_island) + DVec2::new(-r.y, r.x) * f64::from(omega_z)
}

fn rotate_2d(v: DVec2, yaw_rad: f32) -> DVec2 {
    let (sin, cos) = verim::sin_cos(yaw_rad);
    let (sin, cos) = (f64::from(sin), f64::from(cos));
    DVec2::new(cos * v.x - sin * v.y, sin * v.x + cos * v.y)
}

fn narrow_2d(v: DVec2) -> Vec2 {
    Vec2::new(
        canonicalize_zero_f32(v.x as f32),
        canonicalize_zero_f32(v.y as f32),
    )
}

/// Compose island translation, angular motion at a world-space lever arm and
/// local velocity rotated counterclockwise about positive Z.
pub fn platform_world_velocity_2d(
    v_island: Vec2,
    omega_z: f32,
    lever_arm: Vec2,
    yaw_rad: f32,
    v_local: Vec2,
) -> Vec2 {
    narrow_2d(platform_motion_2d(v_island, omega_z, lever_arm) + rotate_2d(v_local.into(), yaw_rad))
}

/// Undo [`platform_world_velocity_2d`] using the same world-space lever arm
/// and counterclockwise yaw to recover the island-local velocity.
pub fn platform_local_velocity_2d(
    v_island: Vec2,
    omega_z: f32,
    lever_arm: Vec2,
    yaw_rad: f32,
    v_world: Vec2,
) -> Vec2 {
    let relative = DVec2::from(v_world) - platform_motion_2d(v_island, omega_z, lever_arm);
    narrow_2d(rotate_2d(relative, -yaw_rad))
}
