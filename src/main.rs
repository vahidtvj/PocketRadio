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
use state::{Cmd, RadioState, StateEvents};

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
    esp_idf_svc::log::EspLogger::initialize_default();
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
        ..RadioState::default()
    };
    initial_state.restore(settings.last_band, settings.band_memory);
    let state = Arc::new(Mutex::new(initial_state));
    let state_events = Arc::new(StateEvents::default());
    let settings = Arc::new(Mutex::new(settings));
    let (command_sender, command_receiver) = mpsc::channel();
    radio::spawn(
        command_sender.clone(),
        command_receiver,
        state.clone(),
        state_events.clone(),
        settings.clone(),
        headphones,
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
        for event in inputs.next_events()? {
            // The future menu/display consumer replaces this single dispatch point.
            match event {
                InputEvent::Headphones(detected) => {
                    headphones = detected;
                    set_audio_sel(&mut audio_sel, headphones)?;
                    command_sender.send(Cmd::SetHeadphonesDetected(headphones))?;
                }
                InputEvent::Encoder(steps) => {
                    command_sender.send(Cmd::AdjustVolume(steps))?;
                }
                InputEvent::Button {
                    id: ButtonId::Sw2,
                    kind: ButtonKind::Short,
                } => {
                    // TEMP: toggle BLE with BOOT until the menu is implemented.
                    let enabled = !settings.lock().unwrap().ble_enabled;
                    command_sender.send(Cmd::SetBle(enabled))?;
                }
                InputEvent::Button { id, kind } => {
                    log::debug!("unimplemented button {id:?}: {kind:?}");
                }
                event => log::debug!("input: {event:?}"),
            }
        }
    }
}
