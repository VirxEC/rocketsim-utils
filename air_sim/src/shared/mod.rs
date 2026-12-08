//! Shared helpers used by the simulation modules.

#[allow(dead_code)]
pub(crate) mod math;
mod round;
#[allow(dead_code)]
pub(crate) mod ucrt_math;

pub(crate) use round::{round_ties_even, round_ties_even_vec3a};
