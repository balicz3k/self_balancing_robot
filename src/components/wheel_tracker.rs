use super::board_resources::WheelTrackerResources;
use super::encoder::Encoder;
use crate::config::ENCODER_COUNTS_PER_REV;
use std::f32::consts::TAU;
use std::time::Duration;

#[derive(Default, Clone, Copy)]
pub struct WheelState {
    pub position: f32,
    pub velocity: f32,
}

#[derive(Default, Clone, Copy)]
pub struct WheelsState {
    pub left: WheelState,
    pub right: WheelState,
}

pub struct WheelTracker {
    left_encoder: Encoder,
    right_encoder: Encoder,
    previous_left_count: i32,
    previous_right_count: i32,
    wheels_state: WheelsState,
}

impl WheelTracker {
    pub fn new(wheel_tracker_resources: WheelTrackerResources) -> Self {
        Self {
            left_encoder: Encoder::new(wheel_tracker_resources.left_encoder_resources),
            right_encoder: Encoder::new(wheel_tracker_resources.right_encoder_resources),
            wheels_state: Default::default(),
            previous_left_count: 0,
            previous_right_count: 0,
        }
    }

    pub fn update(&mut self, dt: Duration) -> WheelsState {
        let dt = dt.as_secs_f32();
        let current_left_count = self.left_encoder.get_count();
        let current_right_count = self.right_encoder.get_count();
        let delta_left = (current_left_count - self.previous_left_count) as f32;
        let delta_right = (current_right_count - self.previous_right_count) as f32;
        self.previous_left_count = current_left_count;
        self.previous_right_count = current_right_count;

        self.wheels_state = WheelsState {
            left: WheelState {
                position: current_left_count as f32 / ENCODER_COUNTS_PER_REV * TAU,
                velocity: delta_left / ENCODER_COUNTS_PER_REV * TAU / dt,
            },
            right: WheelState {
                position: current_right_count as f32 / ENCODER_COUNTS_PER_REV * TAU,
                velocity: delta_right / ENCODER_COUNTS_PER_REV * TAU / dt,
            },
        };
        self.wheels_state
    }

    pub fn reset(&mut self) {
        self.left_encoder.reset();
        self.right_encoder.reset();
        self.previous_left_count = 0;
        self.previous_right_count = 0;
        self.wheels_state = Default::default();
    }
}
