use glam::Vec3A;

use crate::{
    BoostPad, BoostPadConfig, CarBodyConfig, CarState, MutatorConfig,
    bullet::linear_math::cross_unfused,
    consts::{BT_TO_UU, UU_TO_BT, boost_pads},
    shared::{Aabb, bvh},
    sim::quantize::position_uu,
};

struct MembershipProcessor<'a> {
    all_pads: &'a mut [BoostPad],
    pad_idx: Option<usize>,
    from_bt: Vec3A,
    to_bt: Vec3A,
}

impl bvh::ProcessNode for MembershipProcessor<'_> {
    fn process_node(&mut self, pad_idx: usize) {
        if self.pad_idx.is_some() {
            return; // Already found a pad to give boost from, no need to check more
        }

        if sweep_hits_cylinder(&self.all_pads[pad_idx], self.from_bt, self.to_bt) {
            self.all_pads[pad_idx].touching = true;
            self.pad_idx = Some(pad_idx);
        }
    }
}

/// Test the swept car path against a pad pickup cylinder in Bullet units.
///
/// A pad uses a render-frame sample. A car with no horizontal path cannot
/// enter a cylinder by sweeping, so a still car does not acquire a pad.
fn sweep_hits_cylinder(pad: &BoostPad, from_bt: Vec3A, to_bt: Vec3A) -> bool {
    let center = pad.sweep_center_bt();
    let radius_bt = pad.cyl_radius_bt();
    let half_z_bt = boost_pads::SWEEP_HALF_HEIGHT_BT;

    let mut s0 = 0.0f32;
    let mut s1 = 1.0f32;
    let z0 = from_bt.z - center.z;
    let dz = to_bt.z - from_bt.z;
    if dz.abs() < 1e-7 {
        if z0.abs() >= half_z_bt {
            return false;
        }
    } else {
        let ta = (-half_z_bt - z0) / dz;
        let tb = (half_z_bt - z0) / dz;
        s0 = s0.max(ta.min(tb));
        s1 = s1.min(ta.max(tb));
    }

    let ax = from_bt.x - center.x;
    let ay = from_bt.y - center.y;
    let dx = to_bt.x - from_bt.x;
    let dy = to_bt.y - from_bt.y;
    let a = dx * dx + dy * dy;
    let b = ax * dx + ay * dy;
    let c = ax * ax + ay * ay - radius_bt * radius_bt;
    if a < 1e-12 {
        return false;
    }
    let disc = b * b - a * c;
    if disc <= 0.0 {
        return false;
    }
    let root = disc.sqrt();
    let enter = s0.max((-b - root) / a);
    enter < s1.min((-b + root) / a)
}

fn overlaps_values(pad: &BoostPad, pos: Vec3A) -> bool {
    let pad_pos = pad.config().pos;
    let dist_sq_2d = pad_pos.truncate().distance_squared(pos.truncate());
    dist_sq_2d < pad.cyl_radius_sq() && (pos.z - pad_pos.z).abs() <= boost_pads::CYL_HEIGHT
}

fn hitbox_overlaps_pad_box(pad: &BoostPad, car_center: Vec3A, car_state: &CarState) -> bool {
    // The arena hardcodes the Octane body config.
    let config = CarBodyConfig::OCTANE;
    let rot = car_state.phys.rot_mat;
    let center = car_center + rot * config.hitbox_pos_offset;
    let car_axes = [rot.x_axis, rot.y_axis, rot.z_axis];
    let car_half = config.hitbox_size * 0.5;
    let pad_half = pad.pad_half();
    let delta = center - pad.config().pos;
    let world_axes = [Vec3A::X, Vec3A::Y, Vec3A::Z];

    for axis in world_axes
        .into_iter()
        .chain(car_axes)
        .chain(car_axes.into_iter().flat_map(|car_axis| {
            world_axes
                .into_iter()
                .map(move |world_axis| cross_unfused(car_axis, world_axis))
        }))
    {
        if axis.length_squared() <= f32::EPSILON {
            continue;
        }

        let pad_radius = pad_half.dot(Vec3A::new(
            world_axes[0].dot(axis).abs(),
            world_axes[1].dot(axis).abs(),
            world_axes[2].dot(axis).abs(),
        ));
        let car_radius = car_half.dot(Vec3A::new(
            car_axes[0].dot(axis).abs(),
            car_axes[1].dot(axis).abs(),
            car_axes[2].dot(axis).abs(),
        ));
        if delta.dot(axis).abs() > pad_radius + car_radius {
            return false;
        }
    }

    true
}

/// Retained pad sampling state for the single car.
#[derive(Debug, Clone, Copy)]
struct CarPadSample {
    /// Previous frame sample position, in Bullet units.
    frame_bt: Vec3A,
    /// True when `frame_bt` holds a sample.
    frame_valid: bool,
    /// Last processed end position, in Unreal units.
    last_end_uu: Vec3A,
    /// True when `last_end_uu` holds an end position.
    last_end_valid: bool,
    /// Quantized end position. Reused as the next tick start.
    last_end_quantized: Vec3A,
}

impl CarPadSample {
    const UNSET: Self = Self {
        frame_bt: Vec3A::ZERO,
        frame_valid: false,
        last_end_uu: Vec3A::ZERO,
        last_end_valid: false,
        last_end_quantized: Vec3A::ZERO,
    };
}

#[derive(Debug, Clone)]
pub struct BoostPadGrid {
    pub bvh_tree: bvh::Tree,
    pub all_pads: Box<[BoostPad]>,
    pub max_pad_z: f32,
    /// The only car can touch one pad at a time.
    touching_pad: Option<usize>,
    sample: CarPadSample,
}

impl BoostPadGrid {
    pub fn new(pad_configs: &[BoostPadConfig], mutator_config: &MutatorConfig) -> Self {
        assert!(!pad_configs.is_empty());

        let mut all_pads: Box<[BoostPad]> = pad_configs
            .iter()
            .map(|&pad_config| BoostPad::new(pad_config, mutator_config))
            .collect();

        // Sort them to match RLBot/RLGym ordering
        all_pads.sort_by(|a, b| {
            let a_pos = a.config.pos;
            let b_pos = b.config.pos;
            match a_pos.y.total_cmp(&b_pos.y) {
                std::cmp::Ordering::Equal => a_pos.x.total_cmp(&b_pos.x),
                other => other,
            }
        });

        let all_aabb = {
            let mut all_aabb_accum: Option<Aabb> = None;

            for pad in &all_pads {
                let pad_aabb = pad.aabb();
                if let Some(all_aabb) = all_aabb_accum {
                    all_aabb_accum = Some(all_aabb + pad_aabb);
                } else {
                    all_aabb_accum = Some(pad_aabb);
                }
            }
            all_aabb_accum.unwrap()
        };

        let mut aabb_nodes = Vec::with_capacity(all_pads.len());
        for (i, pad) in all_pads.iter().enumerate() {
            aabb_nodes.push(bvh::Node {
                aabb: pad.aabb(),
                node_type: bvh::BvhNodeType::Leaf { leaf_idx: i },
            });
        }

        let bvh_tree = bvh::Tree::build(all_aabb, &mut aabb_nodes);

        Self {
            bvh_tree,
            all_pads,
            max_pad_z: all_aabb.max.z,
            touching_pad: None,
            sample: CarPadSample::UNSET,
        }
    }

    /// Reuse the pad sample's position snap when the raw position matches.
    pub(crate) fn snapped_end_position(&self, pos: Vec3A) -> Option<Vec3A> {
        (self.sample.last_end_valid && self.sample.last_end_uu == pos)
            .then_some(self.sample.last_end_quantized)
    }

    pub(crate) fn update_membership(&mut self, car_state: &CarState, _tick_time: f32) {
        // Sample the frame midpoint between the quantized tick-start and
        // current positions. Sweep from the previous sample, or from the
        // tick start when no sample is retained.
        let tick_start = car_state.tick_start_pos;
        let continued = self.sample.last_end_valid && self.sample.last_end_uu == tick_start;
        let start = if continued {
            self.sample.last_end_quantized
        } else {
            position_uu(tick_start)
        };
        let end = position_uu(car_state.phys.pos);
        let delta = end - start;
        let frame_uu = start + delta * 0.5;
        let frame_bt = frame_uu * UU_TO_BT;
        let from_bt = if self.sample.frame_valid && continued {
            let previous = self.sample.frame_bt;
            let moved = frame_bt - previous;

            if moved.length_squared() <= boost_pads::MAX_SWEEP_TRAVEL_SQ_BT {
                previous
            } else {
                frame_bt - delta * UU_TO_BT
            }
        } else {
            frame_bt - delta * UU_TO_BT
        };
        self.sample.last_end_uu = car_state.phys.pos;
        self.sample.last_end_valid = true;
        self.sample.last_end_quantized = end;
        self.sample.frame_bt = frame_bt;
        self.sample.frame_valid = true;

        if let Some(pad_idx) = self.touching_pad {
            let pad = &self.all_pads[pad_idx];
            if overlaps_values(pad, frame_uu) || hitbox_overlaps_pad_box(pad, frame_uu, car_state) {
                return; // Membership is unchanged.
            }

            self.all_pads[pad_idx].touching = false;
            self.touching_pad = None;
        }

        if car_state.phys.pos.z > self.max_pad_z {
            return;
        }

        let from_uu = from_bt * BT_TO_UU;
        let car_aabb = Aabb::new(from_uu.min(frame_uu), from_uu.max(frame_uu));
        let mut processor = MembershipProcessor {
            all_pads: &mut self.all_pads,
            pad_idx: None,
            from_bt,
            to_bt: frame_bt,
        };

        self.bvh_tree
            .report_aabb_overlapping_node(&mut processor, &car_aabb);
        self.touching_pad = processor.pad_idx;
    }

    /// If boost was collected, returns the pad index
    pub(crate) fn maybe_give_car_boost(
        &mut self,
        car_state: &mut CarState,
        tick_count: u64,
        tick_time: f32,
        max_boost: f32,
    ) -> Option<usize> {
        if car_state.boost >= max_boost {
            return None; // Already full on boost
        }

        let pad_idx = self.touching_pad?;
        let pad = &mut self.all_pads[pad_idx];
        if let Some(last_give_tick_count) = pad.gave_boost_tick_count
            && ((tick_count as i64 - last_give_tick_count) as f32 * tick_time) < pad.max_cooldown
        {
            return None;
        }

        // Pad boost uses a `0..1` amount and the tank clamps in the same
        // units. Convert the configured percent amount once.
        let pad_amount = pad.boost_amount / 100.0;
        let amount = (car_state.car_boost_amount() + pad_amount).min(max_boost / 100.0);
        car_state.set_car_boost_amount(amount);

        // Keep the documented tank cap when `max / 100` rounds upward.
        if car_state.boost > max_boost {
            car_state.boost = max_boost;
        }

        pad.gave_boost_tick_count = Some(tick_count as i64);
        Some(pad_idx)
    }

    /// Restore a pad's membership flag from a snapshot.
    pub(crate) fn set_touching(&mut self, pad_idx: usize, touching: bool) {
        self.all_pads[pad_idx].touching = touching;

        if touching {
            if let Some(previous) = self.touching_pad
                && previous != pad_idx
            {
                self.all_pads[previous].touching = false;
            }
            self.touching_pad = Some(pad_idx);
        } else if self.touching_pad == Some(pad_idx) {
            self.touching_pad = None;
        }
    }
}
