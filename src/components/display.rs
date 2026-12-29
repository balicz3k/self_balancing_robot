use crate::components::board_resources::DisplayResources;
use crate::config::DISPLAY_I2C_FREQUENCY;
use embedded_graphics::{
    mono_font::{ascii::FONT_6X10, MonoTextStyle},
    pixelcolor::BinaryColor,
    prelude::{Drawable, Point},
    text::{Baseline, Text},
};
use esp_idf_hal::i2c::{I2cConfig, I2cDriver, I2cError};
use sh1106::{
    prelude::{GraphicsMode, I2cInterface},
    Builder,
};

// The top pixel rows of current screen are broken, so text starts below them.
const PADDING_FOR_BROKEN_DISPLAY: i32 = 16;

const TEXT_STYLE: MonoTextStyle<'static, BinaryColor> =
    MonoTextStyle::new(&FONT_6X10, BinaryColor::On);

type Sh1106 = GraphicsMode<I2cInterface<I2cDriver<'static>>>;

pub struct Display {
    driver: Sh1106,
}

impl Display {
    pub fn new(display_resources: DisplayResources) -> Self {
        let i2c_config = I2cConfig::new().baudrate(DISPLAY_I2C_FREQUENCY);
        let display_i2c = display_resources.i2c;
        let i2c_driver = I2cDriver::new(
            display_i2c.i2c_controller,
            display_i2c.sda_pin,
            display_i2c.scl_pin,
            &i2c_config,
        )
        .unwrap();
        let mut driver: Sh1106 = Builder::new().connect_i2c(i2c_driver).into();
        driver.init().unwrap();
        Display { driver }
    }

    pub fn print(&mut self, fstr: &str) -> Result<(), sh1106::Error<I2cError, ()>> {
        self.driver.clear();
        let Ok(_) = Text::with_baseline(
            fstr,
            Point::new(0, PADDING_FOR_BROKEN_DISPLAY),
            TEXT_STYLE,
            Baseline::Top,
        )
        .draw(&mut self.driver);
        self.driver.flush()
    }
}
