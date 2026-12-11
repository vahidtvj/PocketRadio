#[cfg(not(feature = "stub-radio"))]
mod si4732;
#[cfg(any(feature = "stub-radio", test))]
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
        coalesce_commands, should_poll_status, BandMemory, Cmd, CmdSender, RxConfig, SharedState,
        SharedStateEvents, BAND_COUNT, VOLUME_MAX,
    },
};
#[cfg(feature = "stub-radio")]
use stub::StubRadio;

#[cfg(all(not(feature = "stub-radio"), feature = "ssb-patch"))]
use esp_idf_svc::sys::{i2c_get_period, i2c_set_period};
#[cfg(not(feature = "stub-radio"))]
use esp_idf_svc::{
    hal::{
        gpio::{Input, Output, PinDriver},
        i2c::I2cDriver,
    },
    sys::{
        esp, gpio_hold_dis, gpio_hold_en, gpio_int_type_t_GPIO_INTR_NEGEDGE, gpio_intr_disable,
        gpio_intr_enable, gpio_isr_handler_add, gpio_set_intr_type, tskTaskControlBlock,
        ulTaskGenericNotifyTake, vPortYieldFromISR, vTaskGenericNotifyGiveFromISR,
        xTaskGetCurrentTaskHandle, EspError,
    },
};
#[cfg(not(feature = "stub-radio"))]
use si4732::{I2cBus, InterruptPin, ResetPin, Si4732, TraceBus};
#[cfg(not(feature = "stub-radio"))]
use std::ffi::c_void;

pub trait Radio {
    fn apply(&mut self, cmd: Cmd);
    fn seek_step(&mut self);
    fn poll_status(&mut self);
    fn radio_int(&mut self) {}
    fn event_pending(&self) -> bool {
        false
    }
}

#[cfg(not(feature = "stub-radio"))]
pub struct RadioI2c {
    driver: I2cDriver<'static>,
    #[cfg(feature = "ssb-patch")]
    normal_periods: Option<(i32, i32)>,
}

#[cfg(not(feature = "stub-radio"))]
impl RadioI2c {
    pub fn new(driver: I2cDriver<'static>) -> Self {
        Self {
            driver,
            #[cfg(feature = "ssb-patch")]
            normal_periods: None,
        }
    }
}

#[cfg(not(feature = "stub-radio"))]
pub struct Hardware {
    pub i2c: RadioI2c,
    pub reset: PinDriver<'static, Output>,
    pub interrupt: PinDriver<'static, Input>,
}

#[cfg(not(feature = "stub-radio"))]
impl I2cBus for RadioI2c {
    type Error = EspError;

    fn write(&mut self, bytes: &[u8]) -> Result<(), Self::Error> {
        self.driver
            .write(crate::pinout::RADIO_I2C_ADDRESS, bytes, 100)
    }

    fn read(&mut self, buffer: &mut [u8]) -> Result<(), Self::Error> {
        self.driver
            .read(crate::pinout::RADIO_I2C_ADDRESS, buffer, 100)
    }

    #[cfg(feature = "ssb-patch")]
    fn set_patch_speed(&mut self, fast: bool) -> Result<(), Self::Error> {
        if fast && self.normal_periods.is_none() {
            let mut high = 0;
            let mut low = 0;
            esp!(unsafe { i2c_get_period(0, &mut high, &mut low) })?;
            self.normal_periods = Some((high, low));
        }
        let Some((high, low)) = self.normal_periods else {
            return Ok(());
        };
        let (high, low) = if fast {
            ((high / 4).max(1), (low / 4).max(1))
        } else {
            (high, low)
        };
        esp!(unsafe { i2c_set_period(0, high, low) })
    }
}

#[cfg(not(feature = "stub-radio"))]
impl ResetPin for PinDriver<'static, Output> {
    type Error = EspError;

    fn set_low(&mut self) -> Result<(), Self::Error> {
        esp!(unsafe { gpio_hold_dis(crate::pinout::RADIO_RST as _) })?;
        PinDriver::set_low(self)?;
        esp!(unsafe { gpio_hold_en(crate::pinout::RADIO_RST as _) })
    }

    fn set_high(&mut self) -> Result<(), Self::Error> {
        esp!(unsafe { gpio_hold_dis(crate::pinout::RADIO_RST as _) })?;
        PinDriver::set_high(self)?;
        esp!(unsafe { gpio_hold_en(crate::pinout::RADIO_RST as _) })
    }
}

#[cfg(not(feature = "stub-radio"))]
struct RadioIsrContext {
    task: *mut tskTaskControlBlock,
}

#[cfg(not(feature = "stub-radio"))]
pub struct EspInterrupt {
    _pin: PinDriver<'static, Input>,
    _context: Box<RadioIsrContext>,
    _forwarder: thread::JoinHandle<()>,
}

#[cfg(not(feature = "stub-radio"))]
impl EspInterrupt {
    pub fn new(pin: PinDriver<'static, Input>, commands: CmdSender) -> std::io::Result<Self> {
        let (task_sender, task_receiver) = std::sync::mpsc::sync_channel(1);
        let forwarder = thread::Builder::new()
            .name("radio-int".into())
            .stack_size(3072)
            .spawn(move || {
                let task = unsafe { xTaskGetCurrentTaskHandle() } as usize;
                if task_sender.send(task).is_err() {
                    return;
                }
                loop {
                    unsafe { ulTaskGenericNotifyTake(0, 1, u32::MAX) };
                    if commands.send(Cmd::RadioInt).is_err() {
                        break;
                    }
                }
            })?;
        let task = task_receiver.recv().map_err(std::io::Error::other)? as *mut tskTaskControlBlock;
        let mut context = Box::new(RadioIsrContext { task });
        esp!(unsafe {
            gpio_isr_handler_add(
                crate::pinout::RADIO_INT as _,
                Some(radio_isr),
                (&mut *context as *mut RadioIsrContext).cast::<c_void>(),
            )
        })
        .map_err(std::io::Error::other)?;
        Ok(Self {
            _pin: pin,
            _context: context,
            _forwarder: forwarder,
        })
    }
}

#[cfg(not(feature = "stub-radio"))]
impl InterruptPin for EspInterrupt {
    fn arm(&mut self) {
        unsafe {
            if let Err(err) = esp!(gpio_hold_dis(crate::pinout::RADIO_INT as _)) {
                log::error!("radio INT unhold failed: {err}");
            }
            if let Err(err) = esp!(gpio_set_intr_type(
                crate::pinout::RADIO_INT as _,
                gpio_int_type_t_GPIO_INTR_NEGEDGE
            )) {
                log::error!("radio INT config failed: {err}");
            }
            if let Err(err) = esp!(gpio_intr_enable(crate::pinout::RADIO_INT as _)) {
                log::error!("radio INT arm failed: {err}");
            }
        }
    }

    fn disarm(&mut self) {
        if let Err(err) = esp!(unsafe { gpio_intr_disable(crate::pinout::RADIO_INT as _) }) {
            log::error!("radio INT disarm failed: {err}");
        }
    }

    fn after_wake(&mut self) {
        if let Err(err) = esp!(unsafe { gpio_hold_dis(crate::pinout::RADIO_INT as _) }) {
            log::error!("radio INT unhold failed: {err}");
        }
    }
}

#[cfg(not(feature = "stub-radio"))]
unsafe extern "C" fn radio_isr(argument: *mut c_void) {
    let context = unsafe { &*argument.cast::<RadioIsrContext>() };
    unsafe {
        gpio_intr_disable(crate::pinout::RADIO_INT as _);
        let mut higher_priority_task_woken = 0;
        vTaskGenericNotifyGiveFromISR(context.task, 0, &mut higher_priority_task_woken);
        if higher_priority_task_woken != 0 {
            vPortYieldFromISR();
        }
    }
}

pub const fn volume_to_chip(volume: u8) -> u8 {
    let volume = if volume > VOLUME_MAX {
        VOLUME_MAX
    } else {
        volume
    };
    ((volume as u16 * 63 + 50) / 100) as u8
}

pub fn spawn(
    command_sender: CmdSender,
    command_receiver: Receiver<Cmd>,
    state: SharedState,
    events: SharedStateEvents,
    settings: Arc<Mutex<Settings>>,
    headphones: bool,
    #[cfg(not(feature = "stub-radio"))] hardware: Hardware,
) -> std::io::Result<thread::JoinHandle<()>> {
    thread::Builder::new()
        .name("radio".into())
        .stack_size(6144)
        .spawn(move || {
            #[cfg(feature = "stub-radio")]
            let radio = StubRadio::new(state.clone(), events.clone());
            #[cfg(not(feature = "stub-radio"))]
            let radio = {
                let Hardware {
                    i2c,
                    reset,
                    interrupt,
                } = hardware;
                let interrupt = match EspInterrupt::new(interrupt, command_sender.clone()) {
                    Ok(interrupt) => interrupt,
                    Err(err) => {
                        log::error!("radio INT setup failed: {err}");
                        return;
                    }
                };
                Si4732::new(
                    TraceBus::new(i2c),
                    reset,
                    interrupt,
                    state.clone(),
                    events.clone(),
                )
            };
            run(
                command_sender,
                command_receiver,
                state,
                events,
                settings,
                headphones,
                radio,
            )
        })
}

const SAVE_DEBOUNCE: Duration = Duration::from_secs(10);
const STATUS_INTERVAL: Duration = Duration::from_secs(1);
const SEEK_INTERVAL: Duration = Duration::from_millis(100);

struct PendingSave {
    band: u8,
    band_memory: [Option<BandMemory>; BAND_COUNT],
    rx_config: RxConfig,
    changed_at: Instant,
}

fn run<R: Radio>(
    command_sender: CmdSender,
    command_receiver: Receiver<Cmd>,
    state: SharedState,
    events: SharedStateEvents,
    settings: Arc<Mutex<Settings>>,
    mut headphones: bool,
    mut radio: R,
) {
    let mut pending_save: Option<PendingSave> = None;
    let mut status_subscribed = false;

    loop {
        flush_due_save(&settings, &mut pending_save);
        let (power, seeking) = {
            let state = state.lock().unwrap();
            (state.power, state.seek != 0)
        };
        let mut timeout = if seeking || radio.event_pending() {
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
                        Cmd::RadioInt => {}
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
                        | Cmd::SetStep(_)
                        | Cmd::SetRxConfig(_)
                        | Cmd::SetBfo(_)) => {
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
                    radio.radio_int();
                }
            }
            Err(std::sync::mpsc::RecvTimeoutError::Timeout) => {
                if seeking {
                    radio.seek_step();
                } else if should_poll_status(state.lock().unwrap().power, status_subscribed) {
                    radio.poll_status();
                }
                radio.radio_int();
            }
            Err(std::sync::mpsc::RecvTimeoutError::Disconnected) => {
                flush_save(&settings, &mut pending_save);
                break;
            }
        }
        if seeking && state.lock().unwrap().seek == 0 {
            queue_save(&state, &settings, headphones, &mut pending_save);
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
        rx_config: state.rx_config,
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
    if let Err(err) = settings.set_rx_config(pending.rx_config) {
        log::error!("failed to persist rx_config: {err}");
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
