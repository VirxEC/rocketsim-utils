pub const TICK_TIME: f32 = 1.0 / 120.0;

pub mod car {
    pub const MAX_ANG_SPEED: f32 = 5.5;

    pub mod air_control {
        use std::f32::consts::PI;

        use glam::Vec3A;

        pub const TORQUE: Vec3A = Vec3A::new(130., 95., 400.);
        pub const DAMPING: Vec3A = Vec3A::new(30., 20., 50.);

        const ROTATOR_TO_RAD: f32 = 2.0 * PI / (1 << 16) as f32;
        pub(crate) const TORQUE_UNIT_SCALE: f32 = 1000.0;
        pub const TORQUE_APPLY_SCALE: f32 = ROTATOR_TO_RAD * TORQUE_UNIT_SCALE;
        pub(crate) const DAMPING_RAD: Vec3A = {
            let [pitch, yaw, roll] = DAMPING.to_array();
            Vec3A::new(
                pitch * ROTATOR_TO_RAD,
                yaw * ROTATOR_TO_RAD,
                roll * ROTATOR_TO_RAD,
            )
        };
    }
}

pub mod quantize {
    pub const ANG_VEL_SCALE: f32 = 10000.0;
}
