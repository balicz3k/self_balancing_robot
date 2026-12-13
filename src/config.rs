use esp_idf_hal::{units::Hertz,
ledc::Resolution,
delay::TickType};


/* Motor */
pub const PWM_FREQUENCY: Hertz = Hertz(2_000);
pub const PWM_RESOLUTION: Resolution = Resolution::Bits10;

/* IMU */
pub const IMU_I2C_TIMEOUT: u32 = TickType::new_millis(50).ticks();
pub const IMU_I2C_FREQUENCY: Hertz = Hertz(400_000);

/* Encoder */
pub const ENCODER_GLITCH_FILTER_NS: u64 = 1_000;
pub const ENCODER_COUNTS_PER_REV: i32 = 1;  // todo measure empirically