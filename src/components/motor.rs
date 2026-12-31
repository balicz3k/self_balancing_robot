use super::board_resources::MotorResources;
use esp_idf_hal::gpio::{Output, PinDriver};
use esp_idf_hal::ledc::{LedcChannel, LedcDriver, LedcTimerDriver, LowSpeed};
use robot_core::types::MotorVoltage;

pub struct Motor {
    forward_driver: PinDriver<'static, Output>,
    backward_driver: PinDriver<'static, Output>,
    pwm_driver: LedcDriver<'static>,
    max_motor_duty: u32,
}

impl Motor {
    pub fn new<Channel: LedcChannel<SpeedMode = LowSpeed> + 'static>(
        motor_resources: MotorResources<Channel>,
        timer: &LedcTimerDriver<'static, LowSpeed>,
    ) -> Self {
        let forward_driver = PinDriver::output(motor_resources.forward_pin).unwrap();
        let backward_driver = PinDriver::output(motor_resources.backward_pin).unwrap();
        let pwm_driver =
            LedcDriver::new(motor_resources.pwm_channel, timer, motor_resources.pwm_pin).unwrap();
        let max_motor_duty = pwm_driver.get_max_duty();

        let mut motor = Self {
            forward_driver,
            backward_driver,
            pwm_driver,
            max_motor_duty,
        };
        motor.stop();
        motor
    }

    pub fn run(&mut self, voltage: MotorVoltage, battery_voltage: f32) {
        if battery_voltage <= 0.0 {
            self.stop();
            return;
        }
        let duty_fraction = (voltage.val.abs() / battery_voltage).min(1.0);
        let duty = (duty_fraction * self.max_motor_duty as f32) as u32;

        // todo dynamic deadband based on battery percentage after measurements
        if voltage.val > 0.0 {
            self.run_forward(duty);
        } else if voltage.val < 0.0 {
            self.run_backward(duty);
        } else {
            self.stop();
        }
    }

    fn run_forward(&mut self, duty: u32) {
        let duty = duty.min(self.max_motor_duty);
        self.backward_driver.set_low().unwrap();
        self.forward_driver.set_high().unwrap();
        self.pwm_driver.set_duty(duty).unwrap();
    }

    fn run_backward(&mut self, duty: u32) {
        let duty = duty.min(self.max_motor_duty);
        self.forward_driver.set_low().unwrap();
        self.backward_driver.set_high().unwrap();
        self.pwm_driver.set_duty(duty).unwrap();
    }

    pub fn stop(&mut self) {
        self.forward_driver.set_low().unwrap();
        self.backward_driver.set_low().unwrap();
        self.pwm_driver.set_duty(0).unwrap();
    }
}
