//! Convert car configuration into collision and wheel setup data.

use glam::Vec3A;

use crate::{
    CarBodyConfig, WheelPairConfig,
    bullet::collision::BoxShape,
    consts::{
        BT_TO_UU, UU_TO_BT,
        bullet_vehicle::{AXLE_REST_HEIGHT_SCALE, MAX_SUSPENSION_TRAVEL},
        car::{HITBOX_PADDING_UU, HITBOX_UNPADDED_SIZES_UU},
    },
};

impl CarBodyConfig {
    /// Build the same hitbox for the rigid body and for overlap queries.
    pub(crate) fn collision_shape(&self) -> BoxShape {
        let half = self.preset_index().map_or_else(
            || self.hitbox_size * UU_TO_BT * 0.5,
            stock_box_half_extent_bt,
        );

        BoxShape::new(half)
    }

    /// Build front and rear wheel setup in uu. The caller mirrors the Y offset.
    pub(crate) fn wheel_setup(&self) -> [WheelPairConfig; 2] {
        let stock = self.preset_index().is_some();
        let hitbox_z = self.hitbox_pos_offset.z;

        [self.front_wheels, self.back_wheels].map(|mut pair| {
            pair.suspension_rest_length -= MAX_SUSPENSION_TRAVEL;

            if stock {
                let axle_z = hitbox_z - pair.suspension_rest_length;
                let axle_z =
                    (axle_z * AXLE_REST_HEIGHT_SCALE + 0.5).floor() / AXLE_REST_HEIGHT_SCALE;

                pair.connection_point_offset.z = hitbox_z;
                pair.suspension_rest_length = hitbox_z - axle_z;
            }

            pair
        })
    }
}

fn stock_box_half_extent_bt(index: usize) -> Vec3A {
    let unpadded = HITBOX_UNPADDED_SIZES_UU[index];
    let half_padding_bt = (HITBOX_PADDING_UU * 0.5) / BT_TO_UU;

    // Apply padding after converting the half extent. Keep the unit round trip.
    let setup_half = (unpadded * UU_TO_BT) * 0.5 + Vec3A::splat(half_padding_bt);
    (setup_half * BT_TO_UU) * UU_TO_BT
}
