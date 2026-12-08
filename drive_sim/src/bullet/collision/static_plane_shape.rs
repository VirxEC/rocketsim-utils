use glam::Vec3A;

pub struct StaticPlaneShape;

impl StaticPlaneShape {
    /// Intersect a ray with the flat floor plane at `z = 0`.
    ///
    /// This mirrors the static floor fast path of the 0.4.1 vehicle
    /// raycaster. A ray that points up, starts below the floor, or does not
    /// reach the floor returns `None`.
    pub fn perform_raycast(source: Vec3A, target: Vec3A) -> Option<Vec3A> {
        let delta = target - source;
        let denom = -delta.z;
        let numer = source.z;
        const EPS: f32 = 1.1920929e-7;
        if EPS < denom && EPS < numer && numer <= denom {
            let fraction = numer / denom;
            if (0.0..1.0).contains(&fraction) {
                let s = 1.0 - fraction;
                return Some(s * source + fraction * target);
            }
        }
        None
    }
}
