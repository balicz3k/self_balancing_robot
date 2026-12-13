use esp_idf_hal::gpio::{AnyIOPin, AnyInputPin, AnyOutputPin};
use esp_idf_hal::i2c::{I2C0, I2C1};
use esp_idf_hal::ledc::{CHANNEL0, CHANNEL1, TIMER0};
use esp_idf_hal::peripherals::Peripherals;

pub struct MotorResources<Channel> {
    pub forward_pin: AnyOutputPin<'static>,
    pub backward_pin: AnyOutputPin<'static>,
    pub pwm_pin: AnyOutputPin<'static>,
    pub pwm_channel: Channel,
}

pub struct DriveResources {
    pub left_motor_resources: MotorResources<CHANNEL0<'static>>,
    pub right_motor_resources: MotorResources<CHANNEL1<'static>>,
    pub pwm_timer: TIMER0<'static>,
    pub stby_pin: AnyOutputPin<'static>,
}

pub struct I2cBusResources<I2C> {
    pub sda_pin: AnyIOPin<'static>,
    pub scl_pin: AnyIOPin<'static>,
    pub i2c_controller: I2C,
}

pub struct ImuResources {
    pub i2c: I2cBusResources<I2C0<'static>>,
    pub int_pin: AnyInputPin<'static>
}

pub struct BoardResources {
    pub drive_resources: DriveResources,
    pub imu_resources: ImuResources,
    pub oled_i2c: I2cBusResources<I2C1<'static>>
}

impl BoardResources {
    pub fn new(peripherals: Peripherals) -> Self {
        Self {
            drive_resources: DriveResources {
                left_motor_resources: MotorResources {
                    forward_pin: peripherals.pins.gpio5.into(),
                    backward_pin: peripherals.pins.gpio6.into(),
                    pwm_pin: peripherals.pins.gpio4.into(),
                    pwm_channel: peripherals.ledc.channel0.into(),
                },
                right_motor_resources: MotorResources {
                    forward_pin: peripherals.pins.gpio15.into(),
                    backward_pin: peripherals.pins.gpio16.into(),
                    pwm_pin: peripherals.pins.gpio7.into(),
                    pwm_channel: peripherals.ledc.channel1.into(),
                },
                pwm_timer: peripherals.ledc.timer0,
                stby_pin: peripherals.pins.gpio17.into(),
            },
            imu_resources: ImuResources {
                i2c: I2cBusResources {
                    sda_pin: peripherals.pins.gpio9.into(),
                    scl_pin: peripherals.pins.gpio8.into(),
                    i2c_controller: peripherals.i2c0.into(),
                },
                int_pin: peripherals.pins.gpio14.into(),
            },
            oled_i2c: I2cBusResources {
                sda_pin: peripherals.pins.gpio18.into(),
                scl_pin: peripherals.pins.gpio21.into(),
                i2c_controller: peripherals.i2c1.into(),
            }
        }
    }
}
