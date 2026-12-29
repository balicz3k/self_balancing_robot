use esp_idf_hal::adc::ADC1;
use esp_idf_hal::gpio::{AnyIOPin, AnyInputPin, AnyOutputPin, Gpio1};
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
    pub _int_pin: AnyInputPin<'static>, //todo implement after hardware preparation
}

pub struct DisplayResources {
    pub i2c: I2cBusResources<I2C1<'static>>,
}

pub struct EncoderResources {
    pub pin_a: AnyInputPin<'static>,
    pub pin_b: AnyInputPin<'static>,
}

pub struct BatteryResources {
    pub adc: ADC1<'static>,
    pub pin: Gpio1<'static>,
}

pub struct WheelTrackerResources {
    pub left_encoder_resources: EncoderResources,
    pub right_encoder_resources: EncoderResources,
}

pub struct BoardResources {
    pub drive_resources: DriveResources,
    pub imu_resources: ImuResources,
    pub display_resources: DisplayResources,
    pub wheel_tracker_resources: WheelTrackerResources,
    pub battery_resources: BatteryResources,
}

impl BoardResources {
    pub fn new(peripherals: Peripherals) -> Self {
        let pins = peripherals.pins;
        Self {
            drive_resources: DriveResources {
                left_motor_resources: MotorResources {
                    forward_pin: pins.gpio5.into(),
                    backward_pin: pins.gpio6.into(),
                    pwm_pin: pins.gpio4.into(),
                    pwm_channel: peripherals.ledc.channel0.into(),
                },
                right_motor_resources: MotorResources {
                    forward_pin: pins.gpio15.into(),
                    backward_pin: pins.gpio16.into(),
                    pwm_pin: pins.gpio7.into(),
                    pwm_channel: peripherals.ledc.channel1.into(),
                },
                pwm_timer: peripherals.ledc.timer0,
                stby_pin: pins.gpio17.into(),
            },
            imu_resources: ImuResources {
                i2c: I2cBusResources {
                    sda_pin: pins.gpio9.into(),
                    scl_pin: pins.gpio8.into(),
                    i2c_controller: peripherals.i2c0.into(),
                },
                _int_pin: pins.gpio14.into(),
            },
            display_resources: DisplayResources {
                i2c: I2cBusResources {
                sda_pin: pins.gpio18.into(),
                scl_pin: pins.gpio21.into(),
                i2c_controller: peripherals.i2c1.into(),
                }
            },
            wheel_tracker_resources: WheelTrackerResources {
                left_encoder_resources: EncoderResources {
                    pin_a: pins.gpio10.into(),
                    pin_b: pins.gpio11.into(),
                },
                right_encoder_resources: EncoderResources {
                    pin_a: pins.gpio12.into(),
                    pin_b: pins.gpio13.into(),
                },
            },
            battery_resources: BatteryResources {
                pin: pins.gpio1,
                adc: peripherals.adc1,
            },
        }
    }
}
