use std::time::Duration;

use super::{debounce::Debounce, ButtonId, ButtonKind, InputEvent};

pub const BUTTON_DEBOUNCE_US: i64 = 20_000;
pub const LONG_PRESS_US: i64 = 700_000;

pub struct Button {
    id: ButtonId,
    debounce: Debounce,
    pressed_at_us: i64,
    long_sent: bool,
}

impl Button {
    pub const fn new(id: ButtonId, initially_pressed: bool, now_us: i64) -> Self {
        Self {
            id,
            debounce: Debounce::new(initially_pressed, (BUTTON_DEBOUNCE_US / 1_000) as u8),
            pressed_at_us: now_us,
            long_sent: false,
        }
    }

    pub fn update(&mut self, pressed: bool, now_us: i64, events: &mut Vec<InputEvent>) {
        if let Some(pressed) = self.debounce.update(pressed) {
            if pressed {
                self.pressed_at_us = now_us;
                self.long_sent = false;
                events.push(InputEvent::Button {
                    id: self.id,
                    kind: ButtonKind::Press,
                });
            } else {
                events.push(InputEvent::Button {
                    id: self.id,
                    kind: ButtonKind::Release,
                });
                if !self.long_sent {
                    events.push(InputEvent::Button {
                        id: self.id,
                        kind: ButtonKind::Short,
                    });
                }
            }
        }

        if self.pressed()
            && !self.long_sent
            && now_us.saturating_sub(self.pressed_at_us) >= LONG_PRESS_US
        {
            self.long_sent = true;
            events.push(InputEvent::Button {
                id: self.id,
                kind: ButtonKind::Long,
            });
        }
    }

    pub fn deadline(&self, now_us: i64) -> Option<Duration> {
        (self.pressed() && !self.long_sent).then(|| {
            let remaining = LONG_PRESS_US.saturating_sub(now_us.saturating_sub(self.pressed_at_us));
            Duration::from_micros(remaining.max(0) as u64)
        })
    }

    pub const fn is_settled(&self) -> bool {
        self.debounce.is_settled()
    }

    pub const fn pressed(&self) -> bool {
        self.debounce.stable()
    }
}
