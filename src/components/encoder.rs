use super::board_resources::EncoderResources;
use crate::config::ENCODER_GLITCH_FILTER_NS;
use esp_idf_hal::gpio::{AnyInputPin, Pin};
use esp_idf_hal::pcnt::{
    config::{ChannelEdgeAction, ChannelLevelAction, GlitchFilterConfig, UnitConfig},
    PcntUnitDriver,
};
use std::time::Duration;

const ENC_LIMIT: i32 = i16::MAX as i32;

pub struct Encoder {
    pcnt_unit_driver: PcntUnitDriver<'static>,
}

impl Encoder {
    pub fn new(encoder_resources: EncoderResources) -> Self {
        let EncoderResources { pin_a, pin_b } = encoder_resources;
        let (pin_a_num, pin_b_num) = (pin_a.pin(), pin_b.pin());

        let mut unit = PcntUnitDriver::new(&UnitConfig {
            low_limit: -ENC_LIMIT,
            high_limit: ENC_LIMIT,
            accum_count: true,
            ..Default::default()
        })
        .unwrap();

        unit.set_glitch_filter(Some(&GlitchFilterConfig {
            max_glitch: Duration::from_nanos(ENCODER_GLITCH_FILTER_NS),
            ..Default::default()
        }))
        .unwrap();

        let (pin_a_dup, pin_b_dup) =
            unsafe { (AnyInputPin::steal(pin_a_num), AnyInputPin::steal(pin_b_num)) };

        unit.add_channel(Some(pin_a), Some(pin_b), &Default::default())
            .unwrap()
            .set_edge_action(ChannelEdgeAction::Decrease, ChannelEdgeAction::Increase)
            .unwrap()
            .set_level_action(ChannelLevelAction::Keep, ChannelLevelAction::Inverse)
            .unwrap();

        unit.add_channel(Some(pin_b_dup), Some(pin_a_dup), &Default::default())
            .unwrap()
            .set_edge_action(ChannelEdgeAction::Increase, ChannelEdgeAction::Decrease)
            .unwrap()
            .set_level_action(ChannelLevelAction::Keep, ChannelLevelAction::Inverse)
            .unwrap();

        unit.enable().unwrap();
        unit.add_watch_points_and_clear([-ENC_LIMIT, ENC_LIMIT])
            .unwrap();
        unit.start().unwrap();

        Self {
            pcnt_unit_driver: unit,
        }
    }

    pub fn get_count(&self) -> i32 {
        self.pcnt_unit_driver.get_count().unwrap()
    }

    pub fn reset(&mut self) {
        self.pcnt_unit_driver.clear_count().unwrap();
    }
}
