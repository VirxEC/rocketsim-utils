//! Ball-only RocketSim physics.
//!
//! This crate does not model the ball sleeping state. RocketSim puts a slow
//! ball to sleep after 2 seconds. A sleeping ball has zero velocity and does
//! not move. This crate keeps the ball active because the sleep logic costs
//! time and changes no motion.
//!
//! If the ball is asleep, do not step this arena. The state cannot change.

mod base;
mod bullet;
mod logging;
pub mod shared;
mod sim;

pub use base::*;

pub use crate::sim::*;
