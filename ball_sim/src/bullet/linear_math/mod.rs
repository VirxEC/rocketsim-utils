use std::f32::consts::FRAC_1_SQRT_2;

use glam::{Mat3A, Quat, Vec3A, Vec3Swizzles, Vec4};
pub mod angle;

/// Cross product with a separate round for each product.
///
/// `Vec3A::cross` can fuse one product with the subtraction on some targets.
#[inline]
pub(crate) fn cross_unfused(a: Vec3A, b: Vec3A) -> Vec3A {
    a.yzx() * b.zxy() - a.zxy() * b.yzx()
}

/// Convert a quaternion to basis columns.
///
/// Scale by the quaternion length squared before constructing the columns.
/// `q` must have a finite, nonzero length.
#[must_use]
pub(crate) fn basis_columns_from_quat(q: Quat) -> Mat3A {
    let quat = Vec4::from(q);
    let xyz = Vec3A::from_vec4(quat);
    let scaled = xyz * (2.0 / quat_length_squared(quat));

    let squares = xyz * scaled;
    let diagonal = 1.0 - (squares.yzx() + squares.zxy());
    let products = xyz.xxy() * scaled.yzz();
    let mixed = (scaled * q.w).zyx();
    let plus = products + mixed;
    let minus = products - mixed;

    Mat3A::from_cols(
        Vec3A::new(diagonal.x, plus.x, minus.y),
        Vec3A::new(minus.x, diagonal.y, plus.z),
        Vec3A::new(plus.y, minus.z, diagonal.z),
    )
}

#[inline]
fn quat_length_squared(q: Vec4) -> f32 {
    let [x, y, z, w] = (q * q).to_array();
    ((x + y) + z) + w
}

pub trait QuatExt {
    fn from_axis_angle_simd(axis: Vec3A, angle: f32) -> Self;
}

impl QuatExt for Quat {
    #[inline]
    /// An implementation of `Quat::from_axis_angle` that leverages simd
    fn from_axis_angle_simd(axis: Vec3A, angle: f32) -> Self {
        debug_assert!(axis.is_normalized());
        let (s, c) = f32::sin_cos(angle * 0.5);
        let v = axis * s;
        Self::from_xyzw(v.x, v.y, v.z, c)
    }
}

pub fn plane_space_1(n: Vec3A) -> Vec3A {
    if n.z.abs() > FRAC_1_SQRT_2 {
        let a = n.y * n.y + n.z * n.z;
        let k = a.sqrt().recip();
        Vec3A::new(0., -n.z * k, n.y * k)
    } else {
        let a = n.x * n.x + n.y * n.y;
        let k = a.sqrt().recip();
        Vec3A::new(-n.y * k, n.x * k, 0.)
    }
}
