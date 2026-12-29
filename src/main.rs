//! ROUGH DEMO: a cascade PID that tries to balance the robot. Everything is in this one file on purpose.
//!
//! Use it in this order (change `MODE`, then `cargo run`):
//!   1. Mode::Check     - wheels IN THE AIR. Finds the axis and the signs. Copy the results below.
//!   2. Mode::AngleOnly - wheels IN THE AIR. Tilt forward -> wheels must roll forward.
//!   3. Mode::Balance   - on the floor, with your hands around the robot.

mod components;
mod config;

use std::f32::consts::TAU;
use std::num::NonZeroU32;
use std::sync::Mutex;
use std::time::{Duration, Instant};

use components::battery::Battery;
use components::board_resources::{BoardResources, I2cBusResources};
use components::drive_train::DriveTrain;
use components::imu::Imu;
use components::wheel_tracker::WheelTracker;
use config::ENCODER_COUNTS_PER_REV;
use esp_idf_hal::cpu::Core;
use esp_idf_hal::delay::{FreeRtos, TickType};
use esp_idf_hal::gpio::Pin;
use esp_idf_hal::i2c::{I2cConfig, I2cDriver, I2C1};
use esp_idf_hal::peripherals::Peripherals;
use esp_idf_hal::reset::{restart, ResetReason};
use esp_idf_hal::sys::EspError;
use esp_idf_hal::task::notification::Notification;
use esp_idf_hal::task::thread::ThreadSpawnConfiguration;
use esp_idf_hal::units::Hertz;
use esp_idf_svc::timer::EspTaskTimerService;
use log::info;
use robot_core::types::{AxisData, MotorPower};

#[allow(dead_code)]
#[derive(Clone, Copy, PartialEq)]
enum Mode {
    Check,
    AngleOnly,
    Balance,
}

/* ---------- Change these ---------- */

const MODE: Mode = Mode::Balance;

// Results of Mode::Check, measured on the robot on 2026-12-24.
const PITCH_AXIS: Vec3 = [0.0, 1.0, 0.0]; // gyro axis that is positive when the robot tilts forward
const LEFT_MOTOR_SIGN: f32 = 1.0; // -1.0 if "left +" rolls the wheel backward
const RIGHT_MOTOR_SIGN: f32 = 1.0; // -1.0 if "right +" rolls the wheel backward
const RIGHT_ENCODER_SIGN: f32 = -1.0; // -1.0 if the count goes down when the wheel rolls forward

/* ---------- Loop and safety ---------- */

const LOOP_PERIOD: Duration = Duration::from_millis(5); // 200 Hz, the same as in the simulator
const PRINT_EVERY: u32 = 100; // loops, so 0.5 s
const BATTERY_EVERY: u32 = 20; // loops, so 0.1 s
const LOW_BATTERY_V: f32 = 6.4;
const BATTERY_OFF_V: f32 = 5.0; // two real cells are never this low, so the switch is off
const LOW_BATTERY_TIME: f32 = 0.5; // s, a short voltage drop is normal when the motors start
const FALL_ANGLE: f32 = 0.785; // rad, 45 degrees
const START_ANGLE: f32 = 0.052; // rad, 3 degrees
const START_TIME: f32 = 2.0; // s, the robot must be upright this long before the motors start
const FULL_POWER_TIME: f32 = 0.6; // s at full power = the robot was lifted or it is running away

/* ---------- Screen ---------- */

const SCREEN_ADDRESS: u8 = 0x3C;
const SCREEN_SPEED: Hertz = Hertz(100_000); // slow, because 400 kHz failed on the real wires
const SCREEN_TIMEOUT: u32 = TickType::new_millis(50).ticks();
const SCREEN_WIDTH: usize = 128;
const SCREEN_PAGES: usize = 8; // the screen memory has 8 rows, each 8 pixels high

const SCREEN_TOP: usize = 16; // the top pixel rows of this screen are broken, so nothing is drawn there

/// The text that should be on the screen now. Any code can change it with `show`.
static SCREEN_TEXT: Mutex<String> = Mutex::new(String::new());

/// Fast: it only stores the text. The screen thread draws it later.
/// Up to 3 lines of 10 characters are drawn big, longer text is drawn small.
fn show(text: &str) {
    if let Ok(mut current) = SCREEN_TEXT.lock() {
        if *current != text {
            text.clone_into(&mut current);
        }
    }
}

/// A picture in memory: 1 bit is 1 pixel, 1 byte is 8 pixels from top to bottom.
type Frame = [[u8; SCREEN_WIDTH]; SCREEN_PAGES];

/// Draws up to 3 lines of 10 big characters, or 6 lines of 21 small ones if the text is longer.
fn draw_text(text: &str) -> Frame {
    let mut frame = [[0; SCREEN_WIDTH]; SCREEN_PAGES];
    let big = text.lines().count() <= 3 && text.lines().all(|line| line.len() <= 10);
    let scale = if big { 2 } else { 1 }; // 2: one font dot becomes 2 x 2 pixels
    for (line_number, line) in text.lines().enumerate() {
        for (column, character) in line.bytes().enumerate() {
            let glyph = FONT
                .get(character.wrapping_sub(b' ') as usize)
                .unwrap_or(&FONT[0]);
            for dot_x in 0..5 {
                for dot_y in 0..8 {
                    if glyph[dot_x] & (1 << dot_y) == 0 {
                        continue;
                    }
                    for i in 0..scale * scale {
                        let x = (column * 6 + dot_x) * scale + i % scale;
                        let y = SCREEN_TOP + (line_number * 8 + dot_y) * scale + i / scale;
                        if x < SCREEN_WIDTH && y < SCREEN_PAGES * 8 {
                            frame[y / 8][x] |= 1 << (y % 8);
                        }
                    }
                }
            }
        }
    }
    frame
}

/// These commands work with both possible chips, SH1106 and SSD1306.
fn screen_setup(i2c: &mut I2cDriver) -> Result<(), EspError> {
    const SETUP: [u8; 23] = [
        0x00, // "commands follow"
        0xD5, 0x80, // clock
        0xA8, 0x3F, // 64 rows
        0xD3, 0x00, // no vertical shift
        0x40, // start at row 0
        0xAD, 0x8B, // SH1106: power for the pixels
        0x8D, 0x14, // SSD1306: power for the pixels
        0xA1, 0xC8, // not upside down
        0xDA, 0x12, // how the rows are wired
        0x81, 0xCF, // brightness
        0xD9, 0xF1, // pixel charging time
        0xA4, // show the memory
        0xA6, // white text on black
        0x2E, // no scrolling
    ];
    i2c.write(SCREEN_ADDRESS, &SETUP, SCREEN_TIMEOUT)
}

fn screen_send(i2c: &mut I2cDriver, frame: &Frame) -> Result<(), EspError> {
    for (page, row) in frame.iter().enumerate() {
        // Start at column 2: the SH1106 memory is 132 wide and the screen shows its middle part.
        let position = [0x00, 0xB0 | page as u8, 0x02, 0x10];
        i2c.write(SCREEN_ADDRESS, &position, SCREEN_TIMEOUT)?;
        let mut data = [0x40; SCREEN_WIDTH + 1]; // 0x40 = "pixels follow"
        data[1..].copy_from_slice(row);
        i2c.write(SCREEN_ADDRESS, &data, SCREEN_TIMEOUT)?;
    }
    i2c.write(SCREEN_ADDRESS, &[0x00, 0xAF], SCREEN_TIMEOUT) // screen on
}

/// What one screen wire looks like, tested without I2C.
#[derive(Debug, PartialEq)]
enum Wire {
    Good,         // the resistor on the screen board pulls it up to 3.3 V
    NotConnected, // nothing pulls it up: broken wire, or the screen has no power
    StuckLow,     // something holds it at 0 V
}

/// The screen board has a resistor from SDA and from SCL to its VCC. We look for that resistor:
/// the ESP32 pulls the wire down weakly, and the resistor must win.
fn test_wire(pin: i32) -> Wire {
    use esp_idf_hal::sys::*;
    // Safe: only the screen thread uses these two pins, and the I2C driver does not exist now.
    let level_with = |pull| unsafe {
        gpio_reset_pin(pin);
        gpio_set_direction(pin, gpio_mode_t_GPIO_MODE_INPUT);
        gpio_set_pull_mode(pin, pull);
        FreeRtos::delay_ms(10);
        gpio_get_level(pin)
    };
    if level_with(gpio_pull_mode_t_GPIO_PULLDOWN_ONLY) == 1 {
        Wire::Good
    } else if level_with(gpio_pull_mode_t_GPIO_PULLUP_ONLY) == 1 {
        Wire::NotConnected
    } else {
        Wire::StuckLow
    }
}

/// True if pulling SCL to 0 V also pulls SDA down. Use it only when both wires are `Good`.
fn wires_touch(sda: i32, scl: i32) -> bool {
    use esp_idf_hal::sys::*;
    // Safe: the same reason as in `test_wire`.
    unsafe {
        gpio_set_direction(scl, gpio_mode_t_GPIO_MODE_OUTPUT_OD);
        gpio_set_level(scl, 0);
        FreeRtos::delay_ms(10);
        let touch = gpio_get_level(sda) == 0;
        gpio_reset_pin(scl);
        touch
    }
}

/// Which of the two possible screen addresses answers?
fn find_screen(bus: &mut I2cBusResources<I2C1<'static>>, swapped: bool) -> Option<u8> {
    let config = I2cConfig::new().baudrate(SCREEN_SPEED);
    // Safe: the driver is dropped at the end of this function, so nobody else has these pins.
    let (sda, scl) = unsafe { (bus.sda_pin.reborrow(), bus.scl_pin.reborrow()) };
    let (sda, scl) = if swapped { (scl, sda) } else { (sda, scl) };
    let controller = unsafe { bus.i2c_controller.reborrow() };
    let mut i2c: I2cDriver<'_> = I2cDriver::new(controller, sda, scl, &config).ok()?;
    // 0xE3 is "do nothing"
    [0x3C, 0x3D]
        .into_iter()
        .find(|&address| i2c.write(address, &[0x00, 0xE3], SCREEN_TIMEOUT).is_ok())
}

/// Repeats the wire test every 2 s until the screen answers, so you can move the wires and watch.
fn wait_for_screen(bus: &mut I2cBusResources<I2C1<'static>>) {
    let (sda, scl) = (bus.sda_pin.pin() as i32, bus.scl_pin.pin() as i32);
    loop {
        let (sda_wire, scl_wire) = (test_wire(sda), test_wire(scl));
        let both_good = sda_wire == Wire::Good && scl_wire == Wire::Good;
        let touch = both_good && wires_touch(sda, scl);
        let answer = find_screen(bus, false);
        if answer == Some(SCREEN_ADDRESS) {
            info!("SCREEN TEST: OK, the screen answers");
            return;
        }
        let problem = if let Some(address) = answer {
            format!("the address is {:#x}, not {:#x}", address, SCREEN_ADDRESS)
        } else if touch {
            "SDA and SCL touch each other".to_string()
        } else if both_good && find_screen(bus, true).is_some() {
            "SDA and SCL are swapped".to_string()
        } else if both_good {
            "wires look good, but no answer: check GND".to_string()
        } else if sda_wire != Wire::Good && scl_wire != Wire::Good {
            "both wires are bad: check VCC first".to_string()
        } else {
            "one wire is bad".to_string()
        };
        info!(
            "SCREEN TEST: SDA {:?}, SCL {:?} -> {}",
            sda_wire, scl_wire, problem
        );
        FreeRtos::delay_ms(2000);
    }
}

/// Draws on core 1. The balance loop runs on core 0, so drawing cannot slow it down.
/// A missing or broken screen does not stop the robot.
fn start_screen(mut bus: I2cBusResources<I2C1<'static>>) {
    ThreadSpawnConfiguration {
        pin_to_core: Some(Core::Core1),
        ..Default::default()
    }
    .set()
    .unwrap();
    std::thread::Builder::new()
        .stack_size(8192)
        .spawn(move || {
            FreeRtos::delay_ms(100); // the screen needs a moment after power on
            wait_for_screen(&mut bus);
            let config = I2cConfig::new().baudrate(SCREEN_SPEED);
            let mut i2c =
                I2cDriver::new(bus.i2c_controller, bus.sda_pin, bus.scl_pin, &config).unwrap();
            let mut on_screen: Option<String> = None; // None = nothing was drawn yet
            let mut last_draw = Instant::now();
            let mut errors = 0;
            loop {
                let text = SCREEN_TEXT.lock().map(|t| t.clone()).unwrap_or_default();
                // Also draw the same text again every second, with a full setup. If a loose wire cuts
                // the power for a moment, the screen forgets its setup and would stay black.
                if on_screen.as_ref() != Some(&text) || last_draw.elapsed() > Duration::from_secs(1)
                {
                    last_draw = Instant::now();
                    match screen_setup(&mut i2c)
                        .and_then(|()| screen_send(&mut i2c, &draw_text(&text)))
                    {
                        Ok(()) => {
                            if on_screen.is_none() {
                                info!("SCREEN: picture sent ({} errors so far)", errors);
                            }
                            on_screen = Some(text);
                        }
                        Err(error) => {
                            errors += 1;
                            info!("SCREEN: error number {} ({})", errors, error);
                            on_screen = None;
                            FreeRtos::delay_ms(1000);
                        }
                    }
                }
                FreeRtos::delay_ms(50);
            }
        })
        .unwrap();
    ThreadSpawnConfiguration::default().set().unwrap();
}

/// If the program crashes: first stop the motors, then show where it happened.
fn show_crashes() {
    std::panic::set_hook(Box::new(|info| {
        // Safe: GPIO17 is the STBY pin. Low = the motor driver sleeps.
        unsafe { esp_idf_hal::sys::gpio_set_level(17, 0) };
        let place = info
            .location()
            .map(|l| format!("{}:{}", l.file().rsplit('/').next().unwrap_or(""), l.line()))
            .unwrap_or_default();
        log::error!("CRASH: {}", info);
        show(&format!(
            "CRASH, I will restart\n{}\n\nPlease write down\nthis line!",
            place
        ));
        FreeRtos::delay_ms(5000);
    }));
}

// === CONTROL BEGIN === (pure maths, no hardware)

type Vec3 = [f32; 3];

const WHEEL_RADIUS: f32 = 0.043; // m
const TRACK_WIDTH: f32 = 0.2009; // m, distance between the wheels
const COUNTS_PER_WHEEL_REV: f32 = 937.2; // 4 * 11 * 21.3, not measured yet
const MAX_VOLTS: f32 = 6.0;

// Gains tuned in the simulator (config/gains.json)
const KP: f32 = 33.4; // V per rad of tilt error: "push harder when you lean more"
const KD: f32 = 0.829; // V per rad/s: "brake the falling movement"
const KX: f32 = 49.3; // degrees of lean per metre away from the start point
const KV: f32 = 43.3; // degrees of lean per m/s
const KI: f32 = 0.895; // degrees of lean per (m * s): removes a constant offset
const KP_YAW: f32 = 16.3; // V per rad of heading error
const KD_YAW: f32 = 0.884; // V per rad/s of turning
const MAX_LEAN_DEG: f32 = 15.0;
const MAX_INTEGRAL_DEG: f32 = 5.0;

// Extra volts that only beat the friction inside the motor and gearbox. Mode::Check measures it.
const FRICTION_VOLTS: f32 = 0.6;

const GYRO_TRUST: f32 = 0.995; // complementary filter: 99.5% gyro, 0.5% accelerometer
const VELOCITY_FILTER_HZ: f32 = 8.0;

fn dot(a: Vec3, b: Vec3) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn normalize(a: Vec3) -> Vec3 {
    let length = dot(a, a).sqrt();
    [a[0] / length, a[1] / length, a[2] / length]
}

/// What the robot measured while it was held still and upright.
#[derive(Clone, Copy)]
struct Calibration {
    up: Vec3,
    gyro_bias: Vec3,
}

/// Everything the PID needs to know about the robot.
#[derive(Clone, Copy, Default)]
struct State {
    tilt: f32,      // rad, + = forward
    tilt_rate: f32, // rad/s
    position: f32,  // m, + = forward
    velocity: f32,  // m/s
    yaw: f32,       // rad, + = left
    yaw_rate: f32,  // rad/s
}

/// Turns raw sensor numbers into `State`.
struct Estimator {
    up: Vec3,
    forward: Vec3,
    pitch_axis: Vec3,
    gyro_bias: Vec3,
    previous_position: Option<f32>,
    state: State,
}

impl Estimator {
    fn new(calibration: Calibration, pitch_axis: Vec3) -> Self {
        let up = calibration.up;
        let forward = normalize(cross(pitch_axis, up));
        Self {
            up,
            forward,
            pitch_axis: cross(up, forward), // now exactly 90 degrees to "up"
            gyro_bias: calibration.gyro_bias,
            previous_position: None,
            state: State::default(),
        }
    }

    /// `wheel_angle` is the right wheel angle in rad, measured relative to the body.
    fn update(&mut self, accel: Vec3, gyro: Vec3, wheel_angle: f32, dt: f32) -> State {
        let gyro = [
            gyro[0] - self.gyro_bias[0],
            gyro[1] - self.gyro_bias[1],
            gyro[2] - self.gyro_bias[2],
        ];
        let s = &mut self.state;
        s.tilt_rate = dot(gyro, self.pitch_axis);
        s.yaw_rate = dot(gyro, self.up);
        s.yaw += s.yaw_rate * dt;

        // Gyro: fast but drifts. Accelerometer: noisy but always knows where "down" is.
        let accel_tilt = (-dot(accel, self.forward)).atan2(dot(accel, self.up));
        s.tilt = GYRO_TRUST * (s.tilt + s.tilt_rate * dt) + (1.0 - GYRO_TRUST) * accel_tilt;

        // Only the right encoder works, so the gyro removes the part that comes from turning.
        s.position = WHEEL_RADIUS * (wheel_angle + s.tilt) - 0.5 * TRACK_WIDTH * s.yaw;
        let previous = self.previous_position.replace(s.position);
        let raw_velocity = (s.position - previous.unwrap_or(s.position)) / dt;
        let alpha = dt / (dt + 1.0 / (std::f32::consts::TAU * VELOCITY_FILTER_HZ));
        s.velocity += alpha * (raw_velocity - s.velocity);
        *s
    }
}

/// Two loops. The outer loop chooses how much to lean, the inner loop keeps that lean.
#[derive(Default)]
struct BalancePid {
    start_position: f32,
    start_yaw: f32,
    integral_deg: f32,
}

impl BalancePid {
    fn start_at(state: State) -> Self {
        Self {
            start_position: state.position,
            start_yaw: state.yaw,
            integral_deg: 0.0,
        }
    }

    /// Returns volts for the left and the right motor.
    fn update(&mut self, s: State, dt: f32) -> (f32, f32) {
        let position_error = s.position - self.start_position;
        self.integral_deg = (self.integral_deg + KI * position_error * dt)
            .clamp(-MAX_INTEGRAL_DEG, MAX_INTEGRAL_DEG);
        let target_deg = -(KX * position_error + KV * s.velocity + self.integral_deg);
        let target = target_deg.clamp(-MAX_LEAN_DEG, MAX_LEAN_DEG).to_radians();

        let drive = angle_pd(s, target);
        // Turning only gets the voltage that balancing does not need.
        let room = (MAX_VOLTS - drive.abs()).min(0.5 * MAX_VOLTS);
        let turn = -(KP_YAW * (s.yaw - self.start_yaw) + KD_YAW * s.yaw_rate);
        let turn = turn.clamp(-room, room);
        (beat_friction(drive - turn), beat_friction(drive + turn))
    }
}

/// Adds `FRICTION_VOLTS` in the direction of the push, smoothly around zero.
fn beat_friction(volts: f32) -> f32 {
    let extra = FRICTION_VOLTS * (volts / 0.5).clamp(-1.0, 1.0);
    (volts + extra).clamp(-MAX_VOLTS, MAX_VOLTS)
}

/// The inner loop: falling forward -> drive forward.
fn angle_pd(s: State, target: f32) -> f32 {
    (KP * (s.tilt - target) + KD * s.tilt_rate).clamp(-MAX_VOLTS, MAX_VOLTS)
}

// === CONTROL END ===

fn to_vec(a: &AxisData) -> Vec3 {
    [a.x, a.y, a.z]
}

fn run_volts(drive_train: &mut DriveTrain, left: f32, right: f32, battery_volts: f32) {
    // The same voltage gives the same push with a full and with a weak battery.
    drive_train.run(
        MotorPower::new(LEFT_MOTOR_SIGN * left / battery_volts),
        MotorPower::new(RIGHT_MOTOR_SIGN * right / battery_volts),
    );
}

/// Waits until the robot does not move for 2 s, then stores "up" and the gyro error.
fn calibrate(imu: &mut Imu) -> Calibration {
    const SAMPLES: usize = 200;
    const MAX_MOVEMENT: f32 = 0.08; // rad/s
    loop {
        info!("CALIBRATION: hold the robot upright, at its balance point, and still...");
        show("DO NOT\nMOVE\nmeasuring");
        let mut accel_sum = [0.0; 3];
        let mut gyro_sum = [0.0; 3];
        let mut gyro_min = [f32::MAX; 3];
        let mut gyro_max = [f32::MIN; 3];
        for _ in 0..SAMPLES {
            let data = imu.get_data();
            let (accel, gyro) = (to_vec(&data.accelerator), to_vec(&data.gyroscope));
            for i in 0..3 {
                accel_sum[i] += accel[i];
                gyro_sum[i] += gyro[i];
                gyro_min[i] = gyro_min[i].min(gyro[i]);
                gyro_max[i] = gyro_max[i].max(gyro[i]);
            }
            FreeRtos::delay_ms(10);
        }
        if (0..3).all(|i| gyro_max[i] - gyro_min[i] < MAX_MOVEMENT) {
            info!("CALIBRATION: done");
            return Calibration {
                up: normalize(accel_sum),
                gyro_bias: gyro_sum.map(|v| v / SAMPLES as f32),
            };
        }
        info!("It moved, trying again.");
        show("I MOVED!\ntry again");
        FreeRtos::delay_ms(1500);
    }
}

/// Right wheel angle in rad. `WheelTracker` uses `ENCODER_COUNTS_PER_REV` from the config, which is
/// still 1.0, so this goes back to raw counts first.
fn right_counts(wheels: &mut WheelTracker) -> f32 {
    wheels.update(LOOP_PERIOD).right.position / TAU * ENCODER_COUNTS_PER_REV
}

/// Gives you time to read and get ready. `text` goes to the screen, above the seconds.
fn countdown(text: &str, seconds: u32) {
    for left in (1..=seconds).rev() {
        show(&format!("{}\nwait {} s", text, left));
        if left % 5 == 0 || left <= 3 {
            info!("   ... starts in {} s", left);
        }
        FreeRtos::delay_ms(1000);
    }
    info!("   NOW!");
}

/// Waits here until the battery is switched on and charged.
fn wait_for_battery(battery: &mut Battery) {
    loop {
        let volts = battery.get_voltage().unwrap();
        if volts >= LOW_BATTERY_V {
            return;
        }
        info!("Battery: {:.2} V, waiting", volts);
        show(&battery_problem(volts));
        FreeRtos::delay_ms(1000);
    }
}

fn battery_problem(volts: f32) -> String {
    if volts < BATTERY_OFF_V {
        "BATTERY\nIS OFF\nswitch on".to_string()
    } else {
        format!("LOW {:.1} V\nBATTERY\ncharge me", volts)
    }
}

/// Finds the values for the constants at the top of this file. Wheels in the air!
fn check(
    imu: &mut Imu,
    wheels: &mut WheelTracker,
    drive_train: &mut DriveTrain,
    battery: &mut Battery,
) {
    const TEST_VOLTS: f32 = 3.0;

    info!("\n=== STEP 1 of 3: MOTORS ===");
    info!("   Hold the robot so that the wheels are IN THE AIR.");
    info!("   Both wheels will turn for a few seconds. Look which way they roll.");
    info!("   That direction is the FRONT of the robot.");
    countdown("CHECK MODE\nsee USB", 20);
    let volts = battery.get_voltage().unwrap();
    if volts < LOW_BATTERY_V {
        info!("   Battery is {:.2} V: too low or switched off.", volts);
        info!("   Fix this, then press RST to start again.");
        return;
    }

    // Slowly more voltage, until the right wheel starts to move.
    drive_train.activate();
    let start = right_counts(wheels);
    let mut friction_volts = 0.0;
    while friction_volts < TEST_VOLTS && (right_counts(wheels) - start).abs() < 40.0 {
        friction_volts += 0.05;
        run_volts(drive_train, friction_volts, friction_volts, volts);
        FreeRtos::delay_ms(50);
    }
    let before = right_counts(wheels);
    run_volts(drive_train, TEST_VOLTS, TEST_VOLTS, volts);
    FreeRtos::delay_ms(3000);
    drive_train.deactivate();
    let moved = right_counts(wheels) - before;
    info!("   Done, the motors are off now.");

    info!("\n=== STEP 2 of 3: STAND STILL ===");
    info!("   Hold the robot upright, like when it balances. Do not move it for 2 s.");
    countdown("CHECK MODE\nsee USB", 20);
    let calibration = calibrate(imu);

    info!("\n=== STEP 3 of 3: TILT ===");
    info!("   Keep it upright. After NOW, tilt it slowly to the FRONT,");
    info!("   about 30 degrees.");
    countdown("CHECK MODE\nsee USB", 20);
    let mut rotation = [0.0f32; 3];
    let mut last = Instant::now();
    while dot(rotation, rotation).sqrt() < 0.45 {
        FreeRtos::delay_ms(10);
        let gyro = to_vec(&imu.get_data().gyroscope);
        let dt = last.elapsed().as_secs_f32();
        last = Instant::now();
        for i in 0..3 {
            rotation[i] += (gyro[i] - calibration.gyro_bias[i]) * dt;
        }
    }
    let main_axis = (0..3)
        .max_by(|&a, &b| rotation[a].abs().total_cmp(&rotation[b].abs()))
        .unwrap();
    let mut axis = [0.0f32; 3];
    axis[main_axis] = rotation[main_axis].signum();

    info!("\n=== FINISHED. Copy everything below ===");
    info!("const PITCH_AXIS: Vec3 = {:?};", axis);
    info!("const RIGHT_ENCODER_SIGN: f32 = {:.1};", moved.signum());
    info!("const FRICTION_VOLTS: f32 = {:.1};", friction_volts);
    info!("(battery {:.2} V, encoder moved {} counts)", volts, moved);
    if moved.abs() < 50.0 {
        info!("PROBLEM: the right encoder almost did not move!");
    }
    info!("=== END ===");
}

fn balance(
    imu: &mut Imu,
    wheels: &mut WheelTracker,
    drive_train: &mut DriveTrain,
    battery: &mut Battery,
) {
    wait_for_battery(battery);
    if MODE == Mode::Balance {
        info!("\n=== BALANCE: robot on the FLOOR, your hands around it ===");
    } else {
        info!("\n=== ANGLE TEST: hold the robot, wheels IN THE AIR ===");
    }
    info!("   Hold it upright and still.");
    let text = if MODE == Mode::Balance {
        "HOLD ME\nUPRIGHT"
    } else {
        "WHEELS UP\nHOLD ME"
    };
    countdown(text, 10);
    let mut estimator = Estimator::new(calibrate(imu), PITCH_AXIS);
    let mut pid = BalancePid::default();
    let mut running = false;
    let mut battery_was_off = false;
    let mut waiting_text = "HOLD ME\nUPRIGHT"; // shown while the motors are off

    let mut upright_time = 0.0f32;
    let mut full_power_time = 0.0f32;
    let mut low_battery_time = 0.0f32;
    let mut battery_volts = battery.get_voltage().unwrap();
    let mut longest_dt = 0.0f32;
    let mut loops = 0u32;

    // A hardware timer wakes this loop every 5 ms. `delay_ms` cannot do it: its step is 10 ms.
    let notification = Notification::new();
    let notifier = notification.notifier();
    let timer = EspTaskTimerService::new()
        .unwrap()
        .timer(move || {
            // Safe: this function never returns, so the task that waits always exists.
            unsafe { notifier.notify_and_yield(NonZeroU32::MIN) };
        })
        .unwrap();
    timer.every(LOOP_PERIOD).unwrap();

    info!("Keep it upright. The motors start after {} s.", START_TIME);
    let mut last = Instant::now();
    loop {
        notification.wait_any();
        let dt = last.elapsed().as_secs_f32();
        last = Instant::now();
        longest_dt = longest_dt.max(dt);
        loops = loops.wrapping_add(1);

        // 1. Measure
        let data = imu.get_data(); // a read error panics: the ESP32 restarts and the motors turn off
        let wheel_angle = RIGHT_ENCODER_SIGN * right_counts(wheels) / COUNTS_PER_WHEEL_REV * TAU;
        let state = estimator.update(
            to_vec(&data.accelerator),
            to_vec(&data.gyroscope),
            wheel_angle,
            dt,
        );
        if loops % BATTERY_EVERY == 0 {
            battery_volts = battery.get_voltage().unwrap();
        }
        low_battery_time = if battery_volts < LOW_BATTERY_V {
            low_battery_time + dt
        } else {
            0.0
        };
        let battery_ok = low_battery_time < LOW_BATTERY_TIME;

        // With USB plugged in, the ESP32 stays on when you switch the battery off.
        // So when the battery comes back, restart everything from the first step.
        if !battery_ok && battery_volts < BATTERY_OFF_V {
            battery_was_off = true;
        } else if battery_was_off && battery_volts > LOW_BATTERY_V {
            restart();
        }

        // 2. Decide and drive
        let mut volts = (0.0, 0.0);
        if running {
            volts = match MODE {
                Mode::Balance => pid.update(state, dt),
                _ => {
                    let v = beat_friction(angle_pd(state, 0.0));
                    (v, v)
                }
            };
            let full_power = 0.5 * (volts.0 + volts.1).abs() > 0.98 * MAX_VOLTS;
            full_power_time = if full_power {
                full_power_time + dt
            } else {
                0.0
            };

            let stop_reason = if state.tilt.abs() > FALL_ANGLE {
                Some(("it fell over", "I FELL\nSTAND\nME UP"))
            } else if !battery_ok {
                Some(("low battery", "LOW\nBATTERY"))
            } else if MODE == Mode::Balance && full_power_time > FULL_POWER_TIME {
                Some(("full power for too long", "TOO FAST!\nSTAND\nME UP"))
            } else {
                None
            };
            if let Some((reason, text)) = stop_reason {
                waiting_text = text;
                drive_train.deactivate();
                running = false;
                upright_time = 0.0;
                info!("STOP: {}", reason);
            } else {
                run_volts(
                    drive_train,
                    volts.0,
                    volts.1,
                    battery_volts.max(LOW_BATTERY_V),
                );
            }
        } else {
            let upright = state.tilt.abs() < START_ANGLE && state.tilt_rate.abs() < 0.5;
            upright_time = if upright && battery_ok {
                upright_time + dt
            } else {
                0.0
            };
            if upright_time > START_TIME {
                pid = BalancePid::start_at(state);
                full_power_time = 0.0;
                drive_train.activate();
                running = true;
                info!("START");
            }
        }

        // 3. Report (short lines, so that printing does not slow the loop down)
        if loops % PRINT_EVERY == 0 {
            info!(
                "{} tilt {:.1} x {:.2} u {:.1} bat {:.2} dt {:.1}",
                if running { "RUN" } else { "off" },
                state.tilt.to_degrees(),
                state.position - pid.start_position,
                0.5 * (volts.0 + volts.1),
                battery_volts,
                longest_dt * 1000.0,
            );
            longest_dt = 0.0;

            if !battery_ok {
                show(&battery_problem(battery_volts));
            } else if running {
                show(&format!(
                    "BALANCING\ntilt {:.1}\nbat {:.1} V",
                    state.tilt.to_degrees(),
                    battery_volts
                ));
            } else if upright_time > 0.0 {
                show("KEEP STILL\nstarting");
            } else {
                show(waiting_text);
            }
        }
    }
}

fn main() {
    esp_idf_svc::sys::link_patches();
    esp_idf_svc::log::EspLogger::initialize_default();

    let peripherals = Peripherals::take().unwrap();
    let board_resources = BoardResources::new(peripherals);

    // First, so that the motor pins are safe from the start. The motors stay off until `activate()`.
    let mut drive_train = DriveTrain::new(board_resources.drive_resources);
    drive_train.deactivate();
    show_crashes();
    show("HELLO!");
    start_screen(board_resources._oled_i2c);
    let last_reset = ResetReason::get();
    info!("Reason of the last restart: {:?}", last_reset);
    if matches!(
        last_reset,
        ResetReason::Brownout | ResetReason::TaskWatchdog | ResetReason::InterruptWatchdog
    ) {
        show(&format!(
            "Last restart:\n{:?}\n\nPlease write it down!",
            last_reset
        ));
        FreeRtos::delay_ms(5000);
    }
    let mut battery = Battery::new(board_resources.battery_resources);
    let mut wheels = WheelTracker::new(board_resources.wheel_tracker_resources);
    let mut imu = Imu::new(board_resources.imu_resources);
    imu.activate();
    FreeRtos::delay_ms(100); // the IMU needs a moment after it wakes up

    match MODE {
        Mode::Check => check(&mut imu, &mut wheels, &mut drive_train, &mut battery),
        _ => balance(&mut imu, &mut wheels, &mut drive_train, &mut battery),
    }
}

/// 5 x 8 dots per character, from space to '~'. One byte is one column, lowest bit at the top.
#[rustfmt::skip]
const FONT: [[u8; 5]; 95] = [
    [0x00, 0x00, 0x00, 0x00, 0x00], // space
    [0x00, 0x00, 0x5F, 0x00, 0x00], // !
    [0x00, 0x07, 0x00, 0x07, 0x00], // "
    [0x14, 0x7F, 0x14, 0x7F, 0x14], // #
    [0x24, 0x2A, 0x7F, 0x2A, 0x12], // $
    [0x23, 0x13, 0x08, 0x64, 0x62], // %
    [0x36, 0x49, 0x56, 0x20, 0x50], // &
    [0x00, 0x08, 0x07, 0x03, 0x00], // '
    [0x00, 0x1C, 0x22, 0x41, 0x00], // (
    [0x00, 0x41, 0x22, 0x1C, 0x00], // )
    [0x2A, 0x1C, 0x7F, 0x1C, 0x2A], // *
    [0x08, 0x08, 0x3E, 0x08, 0x08], // +
    [0x00, 0x80, 0x70, 0x30, 0x00], // ,
    [0x08, 0x08, 0x08, 0x08, 0x08], // -
    [0x00, 0x00, 0x60, 0x60, 0x00], // .
    [0x20, 0x10, 0x08, 0x04, 0x02], // /
    [0x3E, 0x51, 0x49, 0x45, 0x3E], // 0
    [0x00, 0x42, 0x7F, 0x40, 0x00], // 1
    [0x72, 0x49, 0x49, 0x49, 0x46], // 2
    [0x21, 0x41, 0x49, 0x4D, 0x33], // 3
    [0x18, 0x14, 0x12, 0x7F, 0x10], // 4
    [0x27, 0x45, 0x45, 0x45, 0x39], // 5
    [0x3C, 0x4A, 0x49, 0x49, 0x31], // 6
    [0x41, 0x21, 0x11, 0x09, 0x07], // 7
    [0x36, 0x49, 0x49, 0x49, 0x36], // 8
    [0x46, 0x49, 0x49, 0x29, 0x1E], // 9
    [0x00, 0x00, 0x14, 0x00, 0x00], // :
    [0x00, 0x40, 0x34, 0x00, 0x00], // ;
    [0x00, 0x08, 0x14, 0x22, 0x41], // <
    [0x14, 0x14, 0x14, 0x14, 0x14], // =
    [0x00, 0x41, 0x22, 0x14, 0x08], // >
    [0x02, 0x01, 0x59, 0x09, 0x06], // ?
    [0x3E, 0x41, 0x5D, 0x59, 0x4E], // @
    [0x7C, 0x12, 0x11, 0x12, 0x7C], // A
    [0x7F, 0x49, 0x49, 0x49, 0x36], // B
    [0x3E, 0x41, 0x41, 0x41, 0x22], // C
    [0x7F, 0x41, 0x41, 0x41, 0x3E], // D
    [0x7F, 0x49, 0x49, 0x49, 0x41], // E
    [0x7F, 0x09, 0x09, 0x09, 0x01], // F
    [0x3E, 0x41, 0x41, 0x51, 0x73], // G
    [0x7F, 0x08, 0x08, 0x08, 0x7F], // H
    [0x00, 0x41, 0x7F, 0x41, 0x00], // I
    [0x20, 0x40, 0x41, 0x3F, 0x01], // J
    [0x7F, 0x08, 0x14, 0x22, 0x41], // K
    [0x7F, 0x40, 0x40, 0x40, 0x40], // L
    [0x7F, 0x02, 0x1C, 0x02, 0x7F], // M
    [0x7F, 0x04, 0x08, 0x10, 0x7F], // N
    [0x3E, 0x41, 0x41, 0x41, 0x3E], // O
    [0x7F, 0x09, 0x09, 0x09, 0x06], // P
    [0x3E, 0x41, 0x51, 0x21, 0x5E], // Q
    [0x7F, 0x09, 0x19, 0x29, 0x46], // R
    [0x26, 0x49, 0x49, 0x49, 0x32], // S
    [0x03, 0x01, 0x7F, 0x01, 0x03], // T
    [0x3F, 0x40, 0x40, 0x40, 0x3F], // U
    [0x1F, 0x20, 0x40, 0x20, 0x1F], // V
    [0x3F, 0x40, 0x38, 0x40, 0x3F], // W
    [0x63, 0x14, 0x08, 0x14, 0x63], // X
    [0x03, 0x04, 0x78, 0x04, 0x03], // Y
    [0x61, 0x59, 0x49, 0x4D, 0x43], // Z
    [0x00, 0x7F, 0x41, 0x41, 0x41], // [
    [0x02, 0x04, 0x08, 0x10, 0x20], // backslash
    [0x00, 0x41, 0x41, 0x41, 0x7F], // ]
    [0x04, 0x02, 0x01, 0x02, 0x04], // ^
    [0x40, 0x40, 0x40, 0x40, 0x40], // _
    [0x00, 0x03, 0x07, 0x08, 0x00], // `
    [0x20, 0x54, 0x54, 0x78, 0x40], // a
    [0x7F, 0x28, 0x44, 0x44, 0x38], // b
    [0x38, 0x44, 0x44, 0x44, 0x28], // c
    [0x38, 0x44, 0x44, 0x28, 0x7F], // d
    [0x38, 0x54, 0x54, 0x54, 0x18], // e
    [0x00, 0x08, 0x7E, 0x09, 0x02], // f
    [0x18, 0xA4, 0xA4, 0x9C, 0x78], // g
    [0x7F, 0x08, 0x04, 0x04, 0x78], // h
    [0x00, 0x44, 0x7D, 0x40, 0x00], // i
    [0x20, 0x40, 0x40, 0x3D, 0x00], // j
    [0x7F, 0x10, 0x28, 0x44, 0x00], // k
    [0x00, 0x41, 0x7F, 0x40, 0x00], // l
    [0x7C, 0x04, 0x78, 0x04, 0x78], // m
    [0x7C, 0x08, 0x04, 0x04, 0x78], // n
    [0x38, 0x44, 0x44, 0x44, 0x38], // o
    [0xFC, 0x18, 0x24, 0x24, 0x18], // p
    [0x18, 0x24, 0x24, 0x18, 0xFC], // q
    [0x7C, 0x08, 0x04, 0x04, 0x08], // r
    [0x48, 0x54, 0x54, 0x54, 0x24], // s
    [0x04, 0x04, 0x3F, 0x44, 0x24], // t
    [0x3C, 0x40, 0x40, 0x20, 0x7C], // u
    [0x1C, 0x20, 0x40, 0x20, 0x1C], // v
    [0x3C, 0x40, 0x30, 0x40, 0x3C], // w
    [0x44, 0x28, 0x10, 0x28, 0x44], // x
    [0x4C, 0x90, 0x90, 0x90, 0x7C], // y
    [0x44, 0x64, 0x54, 0x4C, 0x44], // z
    [0x00, 0x08, 0x36, 0x41, 0x00], // {
    [0x00, 0x00, 0x77, 0x00, 0x00], // |
    [0x00, 0x41, 0x36, 0x08, 0x00], // }
    [0x02, 0x01, 0x02, 0x04, 0x02], // ~
];
