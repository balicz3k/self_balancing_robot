use super::board_resources::DriveResources;
use super::motor::Motor;
use crate::config::{PWM_FREQUENCY, PWM_RESOLUTION};
use esp_idf_hal::gpio::{Output, PinDriver};
use esp_idf_hal::ledc::{config::TimerConfig, LedcTimerDriver};
use robot_core::types::DriveVoltage;

pub struct DriveTrain {
    left_motor: Motor,
    right_motor: Motor,
    stby_driver: PinDriver<'static, Output>,
}

impl DriveTrain {
    pub fn new(drive_resources: DriveResources) -> Self {
        let timer_config = TimerConfig::new()
            .frequency(PWM_FREQUENCY)
            .resolution(PWM_RESOLUTION);
        let pwm_timer = LedcTimerDriver::new(drive_resources.pwm_timer, &timer_config).unwrap();
        Self {
            left_motor: Motor::new(drive_resources.left_motor_resources, &pwm_timer),
            right_motor: Motor::new(drive_resources.right_motor_resources, &pwm_timer),
            stby_driver: PinDriver::output(drive_resources.stby_pin).unwrap(),
        }
    }

    pub fn activate(&mut self) {
        Self::stop(self);
        self.stby_driver.set_high().unwrap();
    }

    pub fn deactivate(&mut self) {
        Self::stop(self);
        self.stby_driver.set_low().unwrap();
    }

    pub fn stop(&mut self) {
        self.left_motor.stop();
        self.right_motor.stop();
    }

    pub fn run(&mut self, drive_voltage: DriveVoltage, battery_voltage: f32) {
        if self.stby_driver.is_set_low() {
            return;
        }
        self.left_motor.run(drive_voltage.left, battery_voltage);
        self.right_motor.run(drive_voltage.right, battery_voltage);
    }
}
