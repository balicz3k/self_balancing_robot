mod components;
mod config;

use esp_idf_hal::delay::FreeRtos;
use esp_idf_hal::peripherals::Peripherals;
use components::board_resources::BoardResources;
use components::imu::Imu;
use components::drive_train::DriveTrain;

use crate::components::motor::MotorPower;

fn main() {
    esp_idf_svc::sys::link_patches();
    esp_idf_svc::log::EspLogger::initialize_default();

    let peripherals = Peripherals::take().unwrap();
    let board_resources = BoardResources::new(peripherals);

    let mut imu = Imu::new(board_resources.imu_resources);

    imu.activate();

    let mut drive_train = DriveTrain::new(board_resources.drive_resources);


    let duty: f32 = 0.47 as f32;
    drive_train.activate();
    loop {
        println!("{:?}", imu.get_data());
        drive_train.run(MotorPower::new(duty), MotorPower::new(duty));
        log::info!("both motors run forward with speed: {}", duty);
        FreeRtos::delay_ms(1000);
    }
}
