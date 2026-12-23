pub struct MotorPower {
    pub val: f32,
}

impl MotorPower {
    pub fn new(power: f32) -> Self {
        Self {
            val: power.clamp(-1.0, 1.0),
        }
    }
}

pub struct DrivePower {
    pub left: MotorPower,
    pub right: MotorPower,
}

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

#[derive(Debug)]
pub struct AxisData {
    pub x: f32,
    pub y: f32,
    pub z: f32,
}

#[derive(Debug)]
pub struct ImuData {
    pub accelerator: AxisData,
    pub gyroscope: AxisData,
}

pub struct RobotState {
    pub tilt_angle: f32,
    pub tilt_velocity: f32,
    pub drive_power: DrivePower,
    pub last_wheels_state: WheelsState,
}
