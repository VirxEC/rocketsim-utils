//! Conversions between body basis columns and quaternions.
//!
//! This backend uses `glam` conversions and the platform `f32` sin and cos
//! functions. Integrate orientation from the current basis columns.

use glam::{Mat3A, Quat, Vec3A};

/// Normalize a quaternion with glam.
///
/// Return the identity when the squared length is zero, is NaN, or is not
/// greater than `min_len_sq`.
#[allow(clippy::neg_cmp_op_on_partial_ord)]
pub(crate) fn game_quat_normalize_scalar(q: Quat, min_len_sq: f32) -> Quat {
    let len_sq = q.length_squared();
    if len_sq == 0.0 || !(len_sq > min_len_sq) {
        return Quat::IDENTITY;
    }

    q.normalize()
}

/// Convert basis columns to a quaternion.
///
/// Use the direct glam conversion when the columns are normalized. Otherwise,
/// normalize a local copy and replace unusable columns with world axes.
#[must_use]
pub(crate) fn quat_from_basis_columns(fwd: Vec3A, right: Vec3A, up: Vec3A) -> Quat {
    if fwd.is_normalized() && right.is_normalized() && up.is_normalized() {
        let quat = Quat::from_mat3a(&Mat3A::from_cols(fwd, right, up));
        if quat.is_normalized() {
            return quat;
        }

        return game_quat_normalize_scalar(quat, 0.0);
    }

    let axes = [Vec3A::X, Vec3A::Y, Vec3A::Z];
    let mut columns = [fwd, right, up];
    for (column, axis) in columns.iter_mut().zip(axes) {
        *column = if column.is_finite() {
            let unit = column.normalize_or_zero();
            if unit == Vec3A::ZERO { axis } else { unit }
        } else {
            axis
        };
    }

    let quat = Quat::from_mat3a(&Mat3A::from_cols(columns[0], columns[1], columns[2]));
    if !quat.is_finite() {
        return Quat::IDENTITY;
    }

    game_quat_normalize_scalar(quat, -1.0)
}

/// Convert a unit quaternion to basis columns.
#[must_use]
pub(crate) fn game_set_rotation_scalar_columns(q: Quat) -> Mat3A {
    Mat3A::from_quat(q)
}
