//! Linear math helpers for the rotation model.

use glam::{Mat3A, Vec3A, Vec3Swizzles};

/// Cross product with a separate round for each product.
///
/// `Vec3A::cross` can fuse one product with the subtraction on some targets.
#[inline]
pub(crate) fn cross_unfused(a: Vec3A, b: Vec3A) -> Vec3A {
    a.yzx() * b.zxy() - a.zxy() * b.yzx()
}

/// Build `basis * diag(local) * basis.transpose()` in column order.
///
/// Scale the rows before the final product. Scaling the columns first yields
/// the transpose in exact arithmetic but can give different `f32` bits.
#[inline]
pub(crate) fn world_inverse_inertia(basis: Mat3A, local: Vec3A) -> Mat3A {
    let mut scaled_rows = basis.transpose();
    scaled_rows.x_axis *= local;
    scaled_rows.y_axis *= local;
    scaled_rows.z_axis *= local;

    basis * scaled_rows
}
