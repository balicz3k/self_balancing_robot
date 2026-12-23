use super::board_resources::BatteryResources;
use crate::config::BATTERY_DIVIDER_RATIO;
use esp_idf_hal::adc::attenuation::DB_12;
use esp_idf_hal::adc::oneshot::config::{AdcChannelConfig, Calibration};
use esp_idf_hal::adc::oneshot::{AdcChannelDriver, AdcDriver};
use esp_idf_hal::adc::{ADCCH0, ADCU1};
use esp_idf_hal::sys::EspError;

const MEASUREMENT_ATTEMPTS: u8 = 16;

pub struct Battery {
    channel: AdcChannelDriver<'static, ADCCH0<ADCU1>, AdcDriver<'static, ADCU1>>,
}

impl Battery {
    pub fn new(battery_resources: BatteryResources) -> Self {
        let adc_driver = AdcDriver::new(battery_resources.adc).unwrap();
        let channel_config = AdcChannelConfig {
            attenuation: DB_12,
            calibration: Calibration::Curve,
            ..Default::default()
        };
        let channel =
            AdcChannelDriver::new(adc_driver, battery_resources.pin, &channel_config).unwrap();
        Self { channel }
    }

    pub fn get_voltage(&mut self) -> Result<f32, EspError> {
        let mut voltage_sum = 0u32;
        for _ in 0..MEASUREMENT_ATTEMPTS {
            let result = self.channel.read();
            match result {
                Ok(value) => voltage_sum += value as u32,
                Err(e) => return Err(e),
            }
        }
        let mut result = voltage_sum as f32 / MEASUREMENT_ATTEMPTS as f32;
        result /= 1000.0; // convert from miliV to V
        Ok(result * BATTERY_DIVIDER_RATIO)
    }
}
