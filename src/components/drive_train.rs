use super::board_resources::DriveResources;
use super::motor::Motor;
use crate::components::motor::MotorPower;
use crate::config::{PWM_FREQUENCY, PWM_RESOLUTION};
use esp_idf_hal::gpio::{Output, PinDriver};
use esp_idf_hal::ledc::{config::TimerConfig, LedcTimerDriver};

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

    pub fn run(&mut self, left_motor_power: MotorPower, right_motor_power: MotorPower) {
        if self.stby_driver.is_set_low() {
            return;
        }
        self.left_motor.run(left_motor_power);
        self.right_motor.run(right_motor_power);
    }
}
