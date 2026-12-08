use glam::Vec3A;

use crate::{
    BoostPadConfig, MutatorConfig,
    consts::{UU_TO_BT, boost_pads},
    shared::Aabb,
};

#[derive(Debug, Clone)]
pub struct BoostPad {
    pub config: BoostPadConfig,
    cyl_radius_sq: f32,
    /// Cylinder radius in Bullet units.
    cyl_radius_bt: f32,
    /// Sweep axis in Bullet units.
    sweep_center_bt: Vec3A,
    /// Pad half sizes for the oriented-box test.
    pad_half: Vec3A,
    pub max_cooldown: f32,
    pub boost_amount: f32,
    pub aabb: Aabb,
    pub gave_boost_tick_count: Option<i64>,
    pub touching: bool,
}

impl BoostPad {
    pub fn new(config: BoostPadConfig, mutator_config: &MutatorConfig) -> Self {
        let box_radius = if config.is_big {
            boost_pads::BOX_RAD_BIG
        } else {
            boost_pads::BOX_RAD_SMALL
        };

        let cyl_radius = if config.is_big {
            boost_pads::CYL_RAD_BIG
        } else {
            boost_pads::CYL_RAD_SMALL
        };

        let max_cooldown = if config.is_big {
            mutator_config.boost_pad_cooldown_big
        } else {
            mutator_config.boost_pad_cooldown_small
        };

        let boost_amount = if config.is_big {
            mutator_config.boost_pad_amount_big
        } else {
            mutator_config.boost_pad_amount_small
        };

        let sweep_offset = if config.is_big {
            boost_pads::SWEEP_CENTER_OFFSET_BIG
        } else {
            boost_pads::SWEEP_CENTER_OFFSET_SMALL
        };

        let extent = Vec3A::new(cyl_radius, cyl_radius, boost_pads::CYL_HEIGHT);
        let aabb = Aabb::new(config.pos - extent, config.pos + extent);

        Self {
            config,
            cyl_radius_sq: cyl_radius.powi(2),
            cyl_radius_bt: cyl_radius * UU_TO_BT,
            sweep_center_bt: Vec3A::new(
                config.pos.x * UU_TO_BT,
                config.pos.y * UU_TO_BT,
                (config.pos.z - sweep_offset) * UU_TO_BT,
            ),
            pad_half: Vec3A::new(box_radius, box_radius, boost_pads::BOX_HEIGHT),
            max_cooldown,
            boost_amount,
            aabb,
            gave_boost_tick_count: None,
            touching: false,
        }
    }

    pub const fn config(&self) -> &BoostPadConfig {
        &self.config
    }

    pub const fn aabb(&self) -> Aabb {
        self.aabb
    }

    pub const fn cyl_radius_sq(&self) -> f32 {
        self.cyl_radius_sq
    }

    pub const fn cyl_radius_bt(&self) -> f32 {
        self.cyl_radius_bt
    }

    /// Pad sweep axis in Bullet units.
    pub const fn sweep_center_bt(&self) -> Vec3A {
        self.sweep_center_bt
    }

    /// Pad half sizes for the oriented-box test.
    pub const fn pad_half(&self) -> Vec3A {
        self.pad_half
    }
}
