use esp_idf_hal::{delay::TickType, ledc::Resolution, units::Hertz};

/* Motor */
pub const PWM_FREQUENCY: Hertz = Hertz(2_000);
pub const PWM_RESOLUTION: Resolution = Resolution::Bits10;

/* IMU */
pub const IMU_I2C_TIMEOUT: u32 = TickType::new_millis(50).ticks();
pub const IMU_SAMPLE_RATE_HZ: u32 = 200;
const IMU_MISSED_SAMPLES_BEFORE_TIMEOUT: u64 = 4;
pub const IMU_DATA_TIMEOUT: u32 =
    TickType::new_millis(IMU_MISSED_SAMPLES_BEFORE_TIMEOUT * 1_000 / IMU_SAMPLE_RATE_HZ as u64)
        .ticks();
pub const IMU_I2C_FREQUENCY: Hertz = Hertz(400_000);

/* Display */
pub const DISPLAY_I2C_TIMEOUT: u32 = TickType::new_millis(50).ticks();
pub const DISPLAY_I2C_FREQUENCY: Hertz = Hertz(400_000);

/* Encoder */
pub const ENCODER_GLITCH_FILTER_NS: u64 = 1_000;
pub const ENCODER_COUNTS_PER_REV: f32 = 1.0; // todo measure empirically

/* Battery */
pub const BATTERY_DIVIDER_RATIO: f32 = 3.0;
