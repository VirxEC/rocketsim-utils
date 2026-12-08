//! Wheel contact state for the car.

use super::base::Car;

impl Car {
    /// Clear a car's stored wheel contacts for planning reuse.
    ///
    /// Drops wheel raycasts and impulses, the sticky gate, grounding, and the
    /// exported wheel contacts. Keeps core state and tuning.
    pub fn reset_transient_contacts(&mut self) {
        self.bullet_vehicle.reset_transient_contacts();
        self.refresh_sticky_on_step = false;
        self.sticky_gate_prev = false;
        self.state.is_on_ground = false;
        self.state.wheels_with_contact = [false; 4];
    }

    /// Refresh per-wheel contact reports and the world-contact gates.
    pub(super) fn update_contact_state(&mut self) {
        let mut num_wheels_in_contact = 0u8;
        let mut any_world_contact = false;
        for (wheel, contact) in self
            .bullet_vehicle
            .wheels
            .iter()
            .zip(&mut self.state.wheels_with_contact)
        {
            let hit = wheel.raycast_info.is_some();
            if let Some(info) = wheel.raycast_info.as_ref()
                && info.is_in_contact_with_world
            {
                any_world_contact = true;
            }
            *contact = hit;
            num_wheels_in_contact += u8::from(hit);
        }
        self.state.is_on_ground = num_wheels_in_contact >= 3;
        self.sticky_gate_prev = any_world_contact;
    }
}
