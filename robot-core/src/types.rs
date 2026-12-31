pub const MAX_MOTOR_VOLTAGE: f32 = 6.0;

pub struct MotorVoltage {
    pub val: f32,
}

impl MotorVoltage {
    pub fn new(voltage: f32) -> Self {
        Self {
            val: voltage.clamp(-MAX_MOTOR_VOLTAGE, MAX_MOTOR_VOLTAGE),
        }
    }
}

pub struct DriveVoltage {
    pub left: MotorVoltage,
    pub right: MotorVoltage,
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
    pub drive_voltage: DriveVoltage,
    pub last_wheels_state: WheelsState,
}
