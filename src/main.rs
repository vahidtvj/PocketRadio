mod ble;
mod display;
mod input;
mod menu;
mod pinout;
mod power;
mod radio;
mod settings;
mod state;

use std::sync::{mpsc, Arc, Mutex};

#[cfg(not(feature = "stub-radio"))]
use esp_idf_svc::hal::{
    gpio::Pull,
    i2c::{I2cConfig, I2cDriver},
    units::Hertz,
};
use esp_idf_svc::{
    hal::{
        gpio::{Level, Output, PinDriver},
        peripherals::Peripherals,
    },
    sys::{esp, gpio_hold_dis, gpio_hold_en, EspError},
};
use input::{ButtonId, ButtonKind, InputEvent};
use pinout::{AUDIO_SEL, AUDIO_SEL_HEADPHONE_ACTIVE_LEVEL};
use settings::Settings;
use state::{Cmd, CmdSender, RadioState, StateEvents};

fn send_command(commands: &CmdSender, cmd: Cmd) {
    if let Err(err) = commands.send(cmd) {
        log::error!("failed to queue radio command: {err}");
    }
}

fn set_audio_sel(audio_sel: &mut PinDriver<'_, Output>, headphones: bool) -> Result<(), EspError> {
    esp!(unsafe { gpio_hold_dis(AUDIO_SEL as _) })?;
    audio_sel.set_level(if headphones == (AUDIO_SEL_HEADPHONE_ACTIVE_LEVEL != 0) {
        Level::High
    } else {
        Level::Low
    })?;
    esp!(unsafe { gpio_hold_en(AUDIO_SEL as _) })
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    esp_idf_svc::sys::link_patches();
    let logger = esp_idf_svc::log::init_from_esp_idf();
    log::set_max_level(log::LevelFilter::Debug);
    logger
        .filter()
        .set_target_level("pocket_radio::radio::si4732", log::LevelFilter::Info)?;
    logger
        .filter()
        .set_target_level("pocket_radio::settings", log::LevelFilter::Off)?;
    logger
        .filter()
        .set_target_level("pocket_radio::ble", log::LevelFilter::Off)?;
    logger
        .filter()
        .set_target_level("pocket_radio::ble::connection", log::LevelFilter::Off)?;
    logger
        .filter()
        .set_target_level("pocket_radio::ble::connection::imp", log::LevelFilter::Off)?;
    logger
        .filter()
        .set_target_level("pocket_radio::ble::service", log::LevelFilter::Off)?;
    logger
        .filter()
        .set_target_level("pocket_radio::ble::service::imp", log::LevelFilter::Off)?;
    power::configure()?;

    let settings = Settings::load()?;
    let peripherals = Peripherals::take()?;
    let mut inputs = input::Device::new()?;
    let mut headphones = inputs.headphones_detected();
    log::debug!(
        "inputs: headphones={headphones}, MW active={}",
        inputs.mw_active()
    );

    let mut audio_sel = PinDriver::output(peripherals.pins.gpio8)?;
    set_audio_sel(&mut audio_sel, headphones)?;

    let volume = settings.volume(headphones);
    let mut initial_state = RadioState {
        volume,
        rx_config: settings.rx_config,
        ..RadioState::default()
    };
    initial_state.restore(settings.last_band, settings.band_memory);
    let state = Arc::new(Mutex::new(initial_state));
    let state_events = Arc::new(StateEvents::default());
    let settings = Arc::new(Mutex::new(settings));
    let (command_sender, command_receiver) = mpsc::channel();
    #[cfg(not(feature = "stub-radio"))]
    let radio_hardware = {
        let i2c = I2cDriver::new(
            peripherals.i2c0,
            peripherals.pins.gpio7,
            peripherals.pins.gpio6,
            &I2cConfig::new().baudrate(Hertz(pinout::RADIO_I2C_BAUDRATE_HZ)),
        )?;
        radio::Hardware {
            i2c: radio::RadioI2c::new(i2c),
            reset: PinDriver::output(peripherals.pins.gpio10)?,
            interrupt: PinDriver::input(peripherals.pins.gpio1, Pull::Floating)?,
        }
    };
    radio::spawn(
        command_sender.clone(),
        command_receiver,
        state.clone(),
        state_events.clone(),
        settings.clone(),
        headphones,
        #[cfg(not(feature = "stub-radio"))]
        radio_hardware,
    )?;

    if settings.lock().unwrap().ble_enabled {
        if let Err(err) = ble::start(command_sender.clone(), state, state_events) {
            log::error!("failed to start BLE: {err}");
        }
    }

    if !cfg!(debug_assertions) {
        log::set_max_level(log::LevelFilter::Warn);
    }
    loop {
        let events = inputs.next_events().inspect_err(|err| {
            log::error!("input processing failed: {err}");
        })?;
        for event in events {
            // The future menu/display consumer replaces this single dispatch point.
            match event {
                InputEvent::Headphones(detected) => {
                    headphones = detected;
                    set_audio_sel(&mut audio_sel, headphones)?;
                    send_command(&command_sender, Cmd::SetHeadphonesDetected(headphones));
                }
                InputEvent::Encoder(steps) => {
                    send_command(&command_sender, Cmd::AdjustVolume(steps));
                }
                InputEvent::Button {
                    id: ButtonId::Sw2,
                    kind: ButtonKind::Short,
                } => {
                    // TEMP: toggle BLE with BOOT until the menu is implemented.
                    let enabled = !settings.lock().unwrap().ble_enabled;
                    send_command(&command_sender, Cmd::SetBle(enabled));
                }
                InputEvent::Button { id, kind } => {
                    log::debug!("unimplemented button {id:?}: {kind:?}");
                }
                event => log::debug!("input: {event:?}"),
            }
        }
    }
}
