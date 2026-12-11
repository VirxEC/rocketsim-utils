use super::{
    axis_sweep::AxisSweep3,
    broadphase_proxy::{BroadphaseProxy, CollisionFilterGroups},
};
use crate::{
    ArenaContactTracker,
    bullet::{
        collision::dispatch::collision_dispatcher::CollisionDispatcher,
        dynamics::{rigid_body::RigidBody, sphere_rigid_body::SphereRigidBody},
    },
    shared::Aabb,
};

const BALL_BODY_IDX: usize = 0;

/// Pair broadphase for the ball-only world.
///
/// The ball is the only dynamic handle; all other handles are static arena
/// components. Pairs and their retained order come from the axis sweep.
#[derive(Clone)]
pub struct GridBroadphase {
    axis_sweep: AxisSweep3,
    ball_handle: usize,
    /// Scratch indices for ball-only static contact order.
    dispatch_order: Vec<usize>,
}

impl GridBroadphase {
    pub fn new(_min_pos: glam::Vec3A, _max_pos: glam::Vec3A, _cell_size: f32) -> Self {
        Self {
            axis_sweep: AxisSweep3::new(),
            ball_handle: 0,
            dispatch_order: Vec::with_capacity(32),
        }
    }

    pub fn create_ball_proxy(&mut self, aabb: Aabb, dispatcher: &mut CollisionDispatcher) -> usize {
        let proxy = BroadphaseProxy {
            client_obj_idx: 0,
            collision_filter_group: CollisionFilterGroups::Default as u8
                | CollisionFilterGroups::HoopsNet as u8
                | CollisionFilterGroups::DropshotTile as u8,
            collision_filter_mask: CollisionFilterGroups::ALL,
            unique_id: 0,
        };
        self.ball_handle = self.axis_sweep.add_handle(aabb, proxy, dispatcher);
        self.ball_handle
    }

    pub fn create_static_proxy(
        &mut self,
        aabb: Aabb,
        exact_plane_aabb: Option<Aabb>,
        client_obj_idx: usize,
        dispatcher: &mut CollisionDispatcher,
    ) -> usize {
        let proxy = BroadphaseProxy {
            client_obj_idx,
            collision_filter_group: CollisionFilterGroups::Static as u8,
            collision_filter_mask: CollisionFilterGroups::ALL ^ CollisionFilterGroups::Static,
            unique_id: 0,
        };
        let handle = self.axis_sweep.add_handle(aabb, proxy, dispatcher);
        if let Some(exact_aabb) = exact_plane_aabb {
            self.axis_sweep.cache_exact_plane_bounds(handle, exact_aabb);
        }
        handle
    }

    pub fn set_aabb(&mut self, aabb: Aabb, dispatcher: &mut CollisionDispatcher) {
        self.axis_sweep.set_aabb(self.ball_handle, aabb, dispatcher);
        self.axis_sweep
            .reconcile_plane_pairs([self.ball_handle].into_iter(), dispatcher);
    }

    pub fn process_all_overlapping_pairs(
        &mut self,
        ball_obj: &SphereRigidBody,
        collision_objs: &[RigidBody],
        dispatcher: &mut CollisionDispatcher,
        contact_added_callback: &mut ArenaContactTracker,
    ) {
        let Self {
            axis_sweep,
            ball_handle,
            dispatch_order,
        } = self;
        let handles = axis_sweep.handles();
        let pairs = axis_sweep.retained_pairs();

        let other_proxy = |pair: &crate::bullet::collision::broadphase::BroadphasePair| {
            if pair.proxy0 == *ball_handle {
                pair.proxy1
            } else {
                pair.proxy0
            }
        };

        // Dispatch static contacts in component order when only the ball can
        // move. The sweep can retain these pairs in a different order as its
        // edges move. Dispatch order affects the split impulses.
        let ball_idx = BALL_BODY_IDX;
        dispatch_order.clear();
        // Only the ball moves. Pairs without the ball cannot make a
        // contact that affects the ball. Skip them. This also keeps the
        // sort small when many static bodies overlap each other.
        for (index, pair) in pairs.iter().enumerate() {
            let a = handles[pair.proxy0].client_obj_idx;
            let b = handles[pair.proxy1].client_obj_idx;
            if a == ball_idx || b == ball_idx {
                dispatch_order.push(index);
            }
        }
        if dispatch_order.len() > 1 {
            dispatch_order.sort_by_key(|&i| {
                let pair = &pairs[i];
                let a = handles[pair.proxy0].client_obj_idx;
                let b = handles[pair.proxy1].client_obj_idx;
                if a == ball_idx { b } else { a }
            });
        }
        for &i in dispatch_order.iter() {
            let pair = &pairs[i];
            dispatcher.near_callback(
                ball_obj,
                collision_objs,
                &handles[other_proxy(pair)],
                contact_added_callback,
            );
        }
    }
}
