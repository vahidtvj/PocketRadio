mod button;
mod debounce;
mod encoder;

use std::time::Duration;

use crate::pinout::{
    ENCODER_PINA, ENCODER_PINB, ENCODER_SW, HEADPHONE_DETECT, HEADPHONE_DETECT_ACTIVE_LEVEL, MW_SW,
    MW_SW_ACTIVE_LEVEL, SW2, SW3,
};
use button::Button;
use debounce::Debounce;
use encoder::Encoder;

pub const MW_SW_DEBOUNCE_US: i64 = 40_000;
pub const HEADPHONE_DEBOUNCE_US: i64 = 60_000;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ButtonId {
    Sw2,
    Sw3,
    EncoderSw,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ButtonKind {
    Press,
    Release,
    Short,
    Long,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SwitchId {
    MwSw,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum InputEvent {
    Encoder(i32),
    Button { id: ButtonId, kind: ButtonKind },
    Switch { id: SwitchId, active: bool },
    Headphones(bool),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Schedule {
    Fast,
    Idle(Option<Duration>),
}

pub struct InputState {
    buttons: [Button; 3],
    mw_sw: Debounce,
    headphones: Debounce,
    encoder: Encoder,
}

impl InputState {
    pub fn new(levels: u32, now_us: i64) -> Self {
        Self {
            buttons: [
                Button::new(ButtonId::Sw2, active(levels, SW2, 0), now_us),
                Button::new(ButtonId::Sw3, active(levels, SW3, 0), now_us),
                Button::new(ButtonId::EncoderSw, active(levels, ENCODER_SW, 0), now_us),
            ],
            mw_sw: Debounce::new(
                active(levels, MW_SW, MW_SW_ACTIVE_LEVEL),
                (MW_SW_DEBOUNCE_US / 1_000) as u8,
            ),
            headphones: Debounce::new(
                active(levels, HEADPHONE_DETECT, HEADPHONE_DETECT_ACTIVE_LEVEL),
                (HEADPHONE_DEBOUNCE_US / 1_000) as u8,
            ),
            encoder: Encoder::new(encoder_levels(levels), true),
        }
    }

    pub fn update(&mut self, levels: u32, now_us: i64) -> Vec<InputEvent> {
        let mut events = Vec::new();
        self.buttons[0].update(active(levels, SW2, 0), now_us, &mut events);
        self.buttons[1].update(active(levels, SW3, 0), now_us, &mut events);
        self.buttons[2].update(active(levels, ENCODER_SW, 0), now_us, &mut events);

        if let Some(active) = self.mw_sw.update(active(levels, MW_SW, MW_SW_ACTIVE_LEVEL)) {
            events.push(InputEvent::Switch {
                id: SwitchId::MwSw,
                active,
            });
        }
        if let Some(detected) = self.headphones.update(active(
            levels,
            HEADPHONE_DETECT,
            HEADPHONE_DETECT_ACTIVE_LEVEL,
        )) {
            events.push(InputEvent::Headphones(detected));
        }

        let steps = self.encoder.update(encoder_levels(levels), now_us);
        if steps != 0 {
            events.push(InputEvent::Encoder(steps));
        }
        events
    }

    pub fn schedule(&self, now_us: i64) -> Schedule {
        if self.buttons.iter().any(|button| !button.is_settled())
            || !self.mw_sw.is_settled()
            || !self.headphones.is_settled()
            || !self.encoder.is_settled(now_us)
        {
            return Schedule::Fast;
        }

        let deadline = self
            .buttons
            .iter()
            .filter_map(|button| button.deadline(now_us))
            .min();
        Schedule::Idle(deadline)
    }

    pub const fn headphones_detected(&self) -> bool {
        self.headphones.stable()
    }

    pub const fn mw_active(&self) -> bool {
        self.mw_sw.stable()
    }

    pub fn arm_high(&self, pin: u8, raw_high: bool) -> bool {
        let stable_active = match pin {
            SW2 => self.buttons[0].pressed(),
            SW3 => self.buttons[1].pressed(),
            ENCODER_SW => self.buttons[2].pressed(),
            MW_SW => self.mw_sw.stable(),
            HEADPHONE_DETECT => self.headphones.stable(),
            _ => return !raw_high,
        };
        let active_level = match pin {
            MW_SW => MW_SW_ACTIVE_LEVEL,
            HEADPHONE_DETECT => HEADPHONE_DETECT_ACTIVE_LEVEL,
            _ => 0,
        };
        stable_active != (active_level != 0)
    }
}

const fn level(levels: u32, pin: u8) -> bool {
    levels & (1 << pin) != 0
}

const fn active(levels: u32, pin: u8, active_level: u8) -> bool {
    level(levels, pin) == (active_level != 0)
}

const fn encoder_levels(levels: u32) -> u8 {
    ((level(levels, ENCODER_PINA) as u8) << 1) | level(levels, ENCODER_PINB) as u8
}

#[cfg(target_os = "espidf")]
mod device {
    use std::{ffi::c_void, time::Duration};

    use esp_idf_svc::{
        hal::gpio::{AnyIOPin, Input, PinDriver, Pull},
        sys::{
            configTICK_RATE_HZ, esp, esp_pm_lock_acquire, esp_pm_lock_create, esp_pm_lock_handle_t,
            esp_pm_lock_release, esp_pm_lock_type_t_ESP_PM_NO_LIGHT_SLEEP, esp_timer_get_time,
            gpio_get_level, gpio_hold_dis, gpio_install_isr_service, gpio_intr_disable,
            gpio_intr_enable, gpio_isr_handler_add, tskTaskControlBlock, ulTaskGenericNotifyTake,
            vPortYieldFromISR, vTaskDelay, vTaskGenericNotifyGiveFromISR,
            xTaskGetCurrentTaskHandle, EspError,
        },
    };

    use super::{InputEvent, InputState, Schedule};
    use crate::{
        pinout::{InputPull, ENCODER_PINA, ENCODER_PINB, INPUT_PINS},
        power,
    };

    struct IsrContext {
        task: *mut tskTaskControlBlock,
        pin: u8,
    }

    pub struct Device {
        state: InputState,
        _pins: Vec<PinDriver<'static, Input>>,
        // Boxes keep the raw pointers passed to the GPIO ISR stable.
        #[allow(clippy::vec_box)]
        _isr_contexts: Vec<Box<IsrContext>>,
        no_light_sleep: esp_pm_lock_handle_t,
        armed: bool,
    }

    impl Device {
        pub fn new() -> Result<Self, EspError> {
            esp!(unsafe { gpio_install_isr_service(0) })?;
            power::configure_gpio_wakeup()?;

            let task = unsafe { xTaskGetCurrentTaskHandle() };
            let mut pins = Vec::with_capacity(INPUT_PINS.len());
            let mut isr_contexts = Vec::with_capacity(INPUT_PINS.len());
            for config in INPUT_PINS {
                let pull = match config.pull {
                    InputPull::Up => Pull::Up,
                    InputPull::Floating => Pull::Floating,
                };
                let pin = unsafe { AnyIOPin::steal(config.pin) };
                pins.push(PinDriver::input(pin, pull)?);

                let mut context = Box::new(IsrContext {
                    task,
                    pin: config.pin,
                });
                esp!(unsafe {
                    gpio_isr_handler_add(
                        config.pin as _,
                        Some(input_isr),
                        (&mut *context as *mut IsrContext).cast::<c_void>(),
                    )
                })?;
                isr_contexts.push(context);
            }

            let state = InputState::new(read_levels(), now_us());
            let mut no_light_sleep = std::ptr::null_mut();
            esp!(unsafe {
                esp_pm_lock_create(
                    esp_pm_lock_type_t_ESP_PM_NO_LIGHT_SLEEP,
                    0,
                    b"input\0".as_ptr().cast(),
                    &mut no_light_sleep,
                )
            })?;
            let mut device = Self {
                state,
                _pins: pins,
                _isr_contexts: isr_contexts,
                no_light_sleep,
                armed: false,
            };
            device.arm()?;
            Ok(device)
        }

        pub const fn headphones_detected(&self) -> bool {
            self.state.headphones_detected()
        }

        pub const fn mw_active(&self) -> bool {
            self.state.mw_active()
        }

        pub fn next_events(&mut self) -> Result<Vec<InputEvent>, EspError> {
            let current_us = now_us();
            match self.state.schedule(current_us) {
                Schedule::Fast => unsafe {
                    esp!(esp_pm_lock_acquire(self.no_light_sleep))?;
                    vTaskDelay(1);
                    esp!(esp_pm_lock_release(self.no_light_sleep))?;
                },
                Schedule::Idle(deadline) => unsafe {
                    ulTaskGenericNotifyTake(0, 1, timeout_ticks(deadline));
                },
            }
            self.disarm()?;

            let events = self.state.update(read_levels(), now_us());
            if matches!(self.state.schedule(now_us()), Schedule::Idle(_)) {
                self.arm()?;
            }
            Ok(events)
        }

        fn arm(&mut self) -> Result<(), EspError> {
            for config in INPUT_PINS {
                let raw_high = unsafe { gpio_get_level(config.pin as _) } != 0;
                let high = self.state.arm_high(config.pin, raw_high);
                // This also sets int_type to the same level in ESP-IDF v5.5.3.
                power::arm_gpio_wakeup(config.pin, high)?;
                esp!(unsafe { gpio_intr_enable(config.pin as _) })?;
            }
            self.armed = true;
            Ok(())
        }

        fn disarm(&mut self) -> Result<(), EspError> {
            if !self.armed {
                return Ok(());
            }
            for config in INPUT_PINS {
                if !matches!(config.pin, ENCODER_PINA | ENCODER_PINB) {
                    esp!(unsafe { gpio_intr_disable(config.pin as _) })?;
                    power::disarm_gpio_wakeup(config.pin)?;
                }
            }
            for config in INPUT_PINS {
                if config.pin <= 5 {
                    // Light sleep latches RTC wake pins; unlatch them before sampling or rearming.
                    esp!(unsafe { gpio_hold_dis(config.pin as _) })?;
                }
            }
            self.armed = false;
            Ok(())
        }
    }

    unsafe extern "C" fn input_isr(argument: *mut c_void) {
        let context = unsafe { &*argument.cast::<IsrContext>() };
        unsafe {
            gpio_intr_disable(context.pin as _);
            if matches!(context.pin, ENCODER_PINA | ENCODER_PINB) {
                for pin in [ENCODER_PINA, ENCODER_PINB] {
                    let raw_high = gpio_get_level(pin as _) != 0;
                    let _ = power::arm_gpio_wakeup(pin, !raw_high);
                }
                gpio_intr_enable(context.pin as _);
            }
            let mut higher_priority_task_woken = 0;
            vTaskGenericNotifyGiveFromISR(context.task, 0, &mut higher_priority_task_woken);
            if higher_priority_task_woken != 0 {
                vPortYieldFromISR();
            }
        }
    }

    fn read_levels() -> u32 {
        INPUT_PINS.iter().fold(0, |levels, config| {
            levels | ((unsafe { gpio_get_level(config.pin as _) } as u32) << config.pin)
        })
    }

    fn now_us() -> i64 {
        unsafe { esp_timer_get_time() }
    }

    fn timeout_ticks(deadline: Option<Duration>) -> u32 {
        let Some(deadline) = deadline else {
            return u32::MAX;
        };
        let ticks = (deadline.as_micros() * configTICK_RATE_HZ as u128).div_ceil(1_000_000);
        ticks.clamp(1, u32::MAX as u128 - 1) as u32
    }
}

#[cfg(target_os = "espidf")]
pub use device::Device;

#[cfg(test)]
mod tests {
    use std::time::Duration;

    use super::{
        button::LONG_PRESS_US, level, ButtonId, ButtonKind, InputEvent, InputState, Schedule,
    };
    use crate::pinout::{ENCODER_PINA, ENCODER_SW, SW2};

    const RELEASED: u32 = u32::MAX;

    fn pressed(pin: u8) -> u32 {
        RELEASED & !(1 << pin)
    }

    fn advance(state: &mut InputState, levels: u32, start_us: i64, samples: i64) {
        for index in 1..=samples {
            let _ = state.update(levels, start_us + index * 1_000);
        }
    }

    #[test]
    fn initial_levels_emit_nothing() {
        let mut state = InputState::new(pressed(SW2), 0);
        assert!(!state.mw_active());
        assert!(state.update(pressed(SW2), 1_000).is_empty());
        assert_eq!(
            state.schedule(1_000),
            Schedule::Idle(Some(Duration::from_micros(LONG_PRESS_US as u64 - 1_000)))
        );
        let mut released = InputState::new(RELEASED, 0);
        assert!(released.update(RELEASED, 1_000).is_empty());
        assert_eq!(released.schedule(1_000), Schedule::Idle(None));
    }

    #[test]
    fn distinguishes_short_and_long_presses() {
        let mut state = InputState::new(RELEASED, 0);
        let _ = state.update(pressed(SW2), 1_000);
        advance(&mut state, pressed(SW2), 1_000, 19);
        assert_eq!(
            state.schedule(20_000),
            Schedule::Idle(Some(Duration::from_micros(LONG_PRESS_US as u64)))
        );
        assert!(state.update(RELEASED, 30_000).is_empty());
        advance(&mut state, RELEASED, 30_000, 18);
        let events = state.update(RELEASED, 50_000);
        assert!(events.contains(&InputEvent::Button {
            id: ButtonId::Sw2,
            kind: ButtonKind::Short,
        }));

        let _ = state.update(pressed(ENCODER_SW), 60_000);
        advance(&mut state, pressed(ENCODER_SW), 60_000, 19);
        let deadline = 79_000 + LONG_PRESS_US;
        assert_eq!(
            state.schedule(deadline - 1),
            Schedule::Idle(Some(Duration::from_micros(1)))
        );
        let events = state.update(pressed(ENCODER_SW), deadline);
        assert!(events.contains(&InputEvent::Button {
            id: ButtonId::EncoderSw,
            kind: ButtonKind::Long,
        }));
        advance(&mut state, RELEASED, deadline, 20);
        let events = state.update(RELEASED, deadline + 21_000);
        assert!(!events.contains(&InputEvent::Button {
            id: ButtonId::EncoderSw,
            kind: ButtonKind::Short,
        }));
    }

    #[test]
    fn change_between_update_and_arm_produces_an_event() {
        let mut state = InputState::new(RELEASED, 0);
        assert!(state.update(RELEASED, 0).is_empty());
        assert!(!state.arm_high(ENCODER_PINA, true));
        assert!(state.arm_high(ENCODER_PINA, false));
        let wake_high = state.arm_high(SW2, true);

        let levels = pressed(SW2);
        assert_eq!(level(levels, SW2), wake_high);
        let _ = state.update(levels, 1_000);
        advance(&mut state, levels, 1_000, 18);
        let events = state.update(levels, 20_000);
        assert!(events.contains(&InputEvent::Button {
            id: ButtonId::Sw2,
            kind: ButtonKind::Press,
        }));
    }

    #[test]
    fn fast_sampling_ends_after_debounce() {
        let mut state = InputState::new(RELEASED, 0);
        let _ = state.update(pressed(SW2), 0);
        assert_eq!(state.schedule(0), Schedule::Fast);
        advance(&mut state, pressed(SW2), 0, 19);
        assert_eq!(
            state.schedule(19_000),
            Schedule::Idle(Some(Duration::from_micros(LONG_PRESS_US as u64)))
        );
    }
}
