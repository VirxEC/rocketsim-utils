//! Shared helpers used by the simulation modules.

pub(crate) mod math;
mod round;
pub(crate) mod ucrt_math;

pub(crate) use round::round_ties_even;
