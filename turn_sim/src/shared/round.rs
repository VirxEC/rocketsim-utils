//! Inline rounding helpers for physics quantization.
//!
//! The helper uses the magic-constant method. It does not call a library
//! function. The result is the same as [`f32::round_ties_even`].

/// The smallest `f32` whose adjacent binade has an integer unit in the last
/// place. This is `2^23`.
const MAGIC: f32 = 8_388_608.0;

/// Rounds to the nearest integer. Rounds halfway cases to the nearest even
/// integer.
///
/// Finite results match [`f32::round_ties_even`] bit for bit. Signed zeros
/// stay signed. Values at or above `2^23` in magnitude are already integral.
#[inline]
#[must_use]
pub(crate) fn round_ties_even(x: f32) -> f32 {
    if x.abs() < MAGIC {
        let magic = MAGIC.copysign(x);
        let rounded = (x + magic) - magic;
        if rounded == 0.0 {
            0.0f32.copysign(x)
        } else {
            rounded
        }
    } else {
        x
    }
}
