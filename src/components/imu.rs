use crate::components::board_resources::ImuResources;
use crate::config::{IMU_I2C_FREQUENCY, IMU_I2C_TIMEOUT};
use esp_idf_hal::i2c::{I2cConfig, I2cDriver};

const DEVICE_ADDRESS: u8 = 0x68;
const REG_PWR_MGMT_1: u8 = 0x6B;
const PWR_MGMT_1_USE_GYRO_CLK: u8 = 0x01;
const REG_ACCEL_XOUT_H: u8 = 0x3B;
pub const IMU_DATA_LEN: usize = 14;

#[derive(Debug)]
pub struct ImuData {
    pub ax: i16,
    pub ay: i16,
    pub az: i16,
    pub gx: i16,
    pub gy: i16,
    pub gz: i16,
}

impl From<[u8; IMU_DATA_LEN]> for ImuData {
    fn from(b: [u8; IMU_DATA_LEN]) -> Self {
        let word = |i: usize| i16::from_be_bytes([b[i], b[i + 1]]);
        Self {
            ax: word(0),
            ay: word(2),
            az: word(4),
            gx: word(8),
            gy: word(10),
            gz: word(12),
        }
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
        buffer.into()
    }
}
