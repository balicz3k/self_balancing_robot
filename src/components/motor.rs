use super::board_resources::MotorResources;
use esp_idf_hal::ledc::{LedcChannel, LedcDriver, LedcTimerDriver, LowSpeed};
use esp_idf_hal::gpio::{Output, PinDriver};

pub struct MotorPower{
    val: f32,
}

impl MotorPower {
    pub fn new(power: f32) -> Self {
        Self{val:power.clamp(-1.0, 1.0)}
    }
}

pub struct Motor {
    forward_driver: PinDriver<'static, Output>,
    backward_driver: PinDriver<'static, Output>,
    pwm_driver: LedcDriver<'static>,
    max_motor_duty: u32,
}

impl Motor {
    pub fn new<
        Channel: LedcChannel<SpeedMode = LowSpeed> + 'static,
    >(
        motor_resources: MotorResources<Channel>,
        timer: &LedcTimerDriver<'static, LowSpeed>,
    ) -> Self {
        let forward_driver = PinDriver::output(motor_resources.forward_pin).unwrap();
        let backward_driver = PinDriver::output(motor_resources.backward_pin).unwrap();
        let pwm_driver = LedcDriver::new(motor_resources.pwm_channel,
            timer,
            motor_resources.pwm_pin).unwrap();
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

    pub fn run(&mut self, power: MotorPower) {
        let duty = (power.val.abs() * self.max_motor_duty as f32) as u32;

        // todo dynamic deadband based on battery percentage after measurements
        if power.val > 0.0 {
            self.run_forward(duty);
        } else if power.val < 0.0 {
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
