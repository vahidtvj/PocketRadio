mod stub;

use std::{
    sync::{mpsc::Receiver, Arc, Mutex},
    thread,
    time::{Duration, Instant},
};

use crate::{
    ble,
    settings::Settings,
    state::{
        coalesce_commands, should_poll_status, BandMemory, Cmd, CmdSender, SharedState,
        SharedStateEvents, BAND_COUNT, VOLUME_MAX,
    },
};
use stub::StubRadio;

pub fn spawn(
    command_sender: CmdSender,
    command_receiver: Receiver<Cmd>,
    state: SharedState,
    events: SharedStateEvents,
    settings: Arc<Mutex<Settings>>,
    headphones: bool,
) -> std::io::Result<thread::JoinHandle<()>> {
    thread::Builder::new()
        .name("radio".into())
        .stack_size(6144)
        .spawn(move || {
            run(
                command_sender,
                command_receiver,
                state,
                events,
                settings,
                headphones,
            )
        })
}

const SAVE_DEBOUNCE: Duration = Duration::from_secs(10);
const STATUS_INTERVAL: Duration = Duration::from_secs(1);
const SEEK_INTERVAL: Duration = Duration::from_millis(100);

struct PendingSave {
    band: u8,
    band_memory: [Option<BandMemory>; BAND_COUNT],
    changed_at: Instant,
}

fn run(
    command_sender: CmdSender,
    command_receiver: Receiver<Cmd>,
    state: SharedState,
    events: SharedStateEvents,
    settings: Arc<Mutex<Settings>>,
    mut headphones: bool,
) {
    let mut radio = StubRadio::new(state.clone(), events.clone());
    let mut pending_save: Option<PendingSave> = None;
    let mut status_subscribed = false;

    loop {
        flush_due_save(&settings, &mut pending_save);
        let (power, seeking) = {
            let state = state.lock().unwrap();
            (state.power, state.seek != 0)
        };
        let mut timeout = if seeking {
            Some(SEEK_INTERVAL)
        } else if should_poll_status(power, status_subscribed) {
            Some(STATUS_INTERVAL)
        } else {
            None
        };
        if let Some(pending) = pending_save.as_ref() {
            let save_timeout = SAVE_DEBOUNCE.saturating_sub(pending.changed_at.elapsed());
            timeout = Some(timeout.map_or(save_timeout, |timeout| timeout.min(save_timeout)));
        }

        let received = if let Some(timeout) = timeout {
            command_receiver.recv_timeout(timeout)
        } else {
            command_receiver
                .recv()
                .map_err(|_| std::sync::mpsc::RecvTimeoutError::Disconnected)
        };
        match received {
            Ok(first) => {
                for cmd in coalesce_commands(first, &command_receiver) {
                    match cmd {
                        Cmd::SetBle(enabled) => {
                            if !enabled {
                                status_subscribed = false;
                            }
                            set_ble(enabled, &settings, &command_sender, &state, &events);
                        }
                        Cmd::SetStatusSubscribed(subscribed) => {
                            status_subscribed = subscribed;
                        }
                        Cmd::SetVolume(volume) => {
                            log::debug!("processing volume change to {volume}");
                            radio.apply(Cmd::SetVolume(volume));
                            send_volume_i2c(volume);
                            queue_save(&state, &settings, headphones, &mut pending_save);
                        }
                        Cmd::AdjustVolume(delta) => {
                            let current = state.lock().unwrap().volume;
                            let volume =
                                (i32::from(current) + delta).clamp(0, i32::from(VOLUME_MAX)) as u8;
                            if volume != current {
                                log::debug!("processing volume change to {volume}");
                                radio.apply(Cmd::SetVolume(volume));
                                send_volume_i2c(volume);
                                queue_save(&state, &settings, headphones, &mut pending_save);
                            }
                        }
                        Cmd::SetHeadphonesDetected(detected) => {
                            headphones = detected;
                            let volume = settings.lock().unwrap().volume(headphones);
                            radio.apply(Cmd::SetVolume(volume));
                            send_volume_i2c(volume);
                        }
                        cmd @ (Cmd::SetFreq(_)
                        | Cmd::SetBand(_)
                        | Cmd::SetMode(_)
                        | Cmd::SetStep(_)) => {
                            log::debug!("processing {cmd:?}");
                            radio.apply(cmd);
                            queue_save(&state, &settings, headphones, &mut pending_save);
                        }
                        Cmd::SetSeek(direction) => {
                            radio.apply(Cmd::SetSeek(direction));
                            if direction == 0 {
                                queue_save(&state, &settings, headphones, &mut pending_save);
                            }
                        }
                        cmd => {
                            log::debug!("processing {cmd:?}");
                            radio.apply(cmd);
                        }
                    }
                }
            }
            Err(std::sync::mpsc::RecvTimeoutError::Timeout) => {
                if seeking {
                    radio.seek_step();
                    if state.lock().unwrap().seek == 0 {
                        queue_save(&state, &settings, headphones, &mut pending_save);
                    }
                } else if should_poll_status(state.lock().unwrap().power, status_subscribed) {
                    radio.simulate();
                }
            }
            Err(std::sync::mpsc::RecvTimeoutError::Disconnected) => {
                flush_save(&settings, &mut pending_save);
                break;
            }
        }
    }
}

fn queue_save(
    state: &SharedState,
    settings: &Arc<Mutex<Settings>>,
    headphones: bool,
    pending: &mut Option<PendingSave>,
) {
    let state = state.lock().unwrap();
    settings
        .lock()
        .unwrap()
        .set_volume(headphones, state.volume);
    *pending = Some(PendingSave {
        band: state.band,
        band_memory: state.band_memory,
        changed_at: Instant::now(),
    });
}

fn flush_due_save(settings: &Arc<Mutex<Settings>>, pending: &mut Option<PendingSave>) {
    if pending
        .as_ref()
        .is_some_and(|pending| pending.changed_at.elapsed() >= SAVE_DEBOUNCE)
    {
        flush_save(settings, pending);
    }
}

fn flush_save(settings: &Arc<Mutex<Settings>>, pending: &mut Option<PendingSave>) {
    let Some(pending) = pending.take() else {
        return;
    };
    let mut settings = settings.lock().unwrap();
    if let Err(err) = settings.persist_volumes() {
        log::error!("failed to persist volumes: {err}");
    }
    if let Err(err) = settings.set_band_state(pending.band, &pending.band_memory) {
        log::error!("failed to persist band state: {err}");
    }
}

fn send_volume_i2c(_volume: u8) {}

fn set_ble(
    enabled: bool,
    settings: &Arc<Mutex<Settings>>,
    commands: &CmdSender,
    state: &SharedState,
    events: &SharedStateEvents,
) {
    if let Err(err) = settings.lock().unwrap().set_ble_enabled(enabled) {
        log::error!("failed to persist BLE setting: {err}");
        return;
    }

    let result = if enabled {
        ble::start(commands.clone(), state.clone(), events.clone())
    } else {
        ble::stop()
    };

    if let Err(err) = result {
        log::error!("BLE lifecycle error: {err}");
    }
}
