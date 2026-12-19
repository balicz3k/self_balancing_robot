use crate::components::board_resources::ImuResources;
use crate::config::{IMU_I2C_FREQUENCY, IMU_I2C_TIMEOUT};
use esp_idf_hal::i2c::{I2cConfig, I2cDriver};
use robot_core::types::{AxisData, ImuData};

const DEVICE_ADDRESS: u8 = 0x68;
const REG_PWR_MGMT_1: u8 = 0x6B;
const PWR_MGMT_1_USE_GYRO_CLK: u8 = 0x01;
const REG_ACCEL_XOUT_H: u8 = 0x3B;
pub const IMU_DATA_LEN: usize = 14;

const ACCEL_LSB_PER_G: f32 = 16384.0;
const GYRO_LSB_PER_DEG_S: f32 = 131.0;
const STANDARD_GRAVITY: f32 = 9.80665;

const ACCEL_TO_MS2: f32 = STANDARD_GRAVITY / ACCEL_LSB_PER_G;
const GYRO_TO_RAD_S: f32 = std::f32::consts::PI / 180.0 / GYRO_LSB_PER_DEG_S;

fn parse(b: [u8; IMU_DATA_LEN]) -> ImuData {
    let word = |i: usize| i16::from_be_bytes([b[i], b[i + 1]]);
    ImuData {
        accelerator: AxisData {
            x: word(0) as f32 * ACCEL_TO_MS2,
            y: word(2) as f32 * ACCEL_TO_MS2,
            z: word(4) as f32 * ACCEL_TO_MS2,
        },
        gyroscope: AxisData {
            x: word(8) as f32 * GYRO_TO_RAD_S,
            y: word(10) as f32 * GYRO_TO_RAD_S,
            z: word(12) as f32 * GYRO_TO_RAD_S,
        },
    }
}

pub struct Imu<'d> {
    i2c_driver: I2cDriver<'d>,
}

impl<'d> Imu<'d> {
    pub fn new(imu_resources: ImuResources) -> Self {
        let i2c_config = I2cConfig::new().baudrate(IMU_I2C_FREQUENCY);
        let i2c_driver = I2cDriver::new(
            imu_resources.i2c.i2c_controller,
            imu_resources.i2c.sda_pin,
            imu_resources.i2c.scl_pin,
            &i2c_config,
        )
        .unwrap();
        Self { i2c_driver }
    }

    pub fn activate(&mut self) {
        self.i2c_driver
            .write(
                DEVICE_ADDRESS,
                &[REG_PWR_MGMT_1, PWR_MGMT_1_USE_GYRO_CLK],
                IMU_I2C_TIMEOUT,
            )
            .unwrap();
    }

    pub fn get_data(&mut self) -> ImuData {
        let mut buffer = [0u8; IMU_DATA_LEN];
        self.i2c_driver
            .write_read(
                DEVICE_ADDRESS,
                &[REG_ACCEL_XOUT_H],
                &mut buffer,
                IMU_I2C_TIMEOUT,
            )
            .unwrap();
        parse(buffer)
    }
}
