pub const DETENT_DEBOUNCE_US: i64 = 3_000;
pub const ENCODER_SETTLE_US: i64 = 10_000;
pub const ACCELERATION_TABLE: [(i64, i32); 3] = [(15_000, 4), (40_000, 2), (i64::MAX, 1)];
pub const TRANSITIONS: [i8; 16] = [0, 1, -1, 0, -1, 0, 0, 1, 1, 0, 0, -1, 0, -1, 1, 0];

pub struct Encoder {
    previous: u8,
    transition_count: i8,
    detent_transitions: i8,
    last_detent_us: Option<i64>,
    last_change_us: Option<i64>,
}

impl Encoder {
    pub const fn new(previous: u8, half_step: bool) -> Self {
        Self {
            previous,
            transition_count: 0,
            detent_transitions: if half_step { 2 } else { 4 },
            last_detent_us: None,
            last_change_us: None,
        }
    }

    pub fn update(&mut self, current: u8, now_us: i64) -> i32 {
        // log::info!("encoder update");
        if current != self.previous {
            self.last_change_us = Some(now_us);
        }

        let transition = TRANSITIONS[((self.previous << 2) | current) as usize];
        if self.previous ^ current == 0b11 {
            self.transition_count = 0;
        } else {
            self.transition_count += transition;
        }
        self.previous = current;

        if self.transition_count.abs() < self.detent_transitions {
            return 0;
        }

        let direction = i32::from(self.transition_count.signum());
        self.transition_count = 0;
        let multiplier = match self.last_detent_us {
            Some(last_us) => {
                let elapsed_us = now_us.saturating_sub(last_us);
                if elapsed_us < DETENT_DEBOUNCE_US {
                    return 0;
                }
                acceleration(elapsed_us)
            }
            None => 1,
        };
        self.last_detent_us = Some(now_us);
        direction * multiplier
    }

    pub fn is_settled(&self, now_us: i64) -> bool {
        self.last_change_us
            .is_none_or(|last_us| now_us.saturating_sub(last_us) >= ENCODER_SETTLE_US)
    }
}

const fn acceleration(elapsed_us: i64) -> i32 {
    let mut index = 0;
    while index < ACCELERATION_TABLE.len() {
        let (threshold_us, multiplier) = ACCELERATION_TABLE[index];
        if elapsed_us < threshold_us {
            return multiplier;
        }
        index += 1;
    }
    1
}

#[cfg(test)]
mod tests {
    use super::{Encoder, DETENT_DEBOUNCE_US};

    fn turn(encoder: &mut Encoder, sequence: &[u8], start_us: i64, interval_us: i64) -> i32 {
        sequence
            .iter()
            .enumerate()
            .map(|(index, &state)| encoder.update(state, start_us + index as i64 * interval_us))
            .sum()
    }

    #[test]
    fn decodes_clockwise_and_counterclockwise() {
        let mut encoder = Encoder::new(0, false);
        assert_eq!(turn(&mut encoder, &[1, 3, 2, 0], 0, 4_000), 1);
        let mut encoder = Encoder::new(0, false);
        assert_eq!(turn(&mut encoder, &[2, 3, 1, 0], 20_000, 4_000), -1);
    }

    #[test]
    fn supports_half_step_detents() {
        let mut encoder = Encoder::new(0, true);
        assert_eq!(turn(&mut encoder, &[1], 0, 1_000), 0);
        assert_eq!(turn(&mut encoder, &[3], 1_000, 1_000), 1);
    }

    #[test]
    fn rejects_bounce_and_resynchronizes_invalid_transitions() {
        let mut encoder = Encoder::new(0, false);
        assert_eq!(turn(&mut encoder, &[1, 0, 1, 0, 1], 0, 1_000), 0);
        assert_eq!(encoder.update(2, 10_000), 0);
        assert_eq!(turn(&mut encoder, &[0], 20_000, 4_000), 0);
        assert_eq!(turn(&mut encoder, &[1, 3, 2, 0], 40_000, 4_000), 1);
    }

    #[test]
    fn debounces_detents_and_applies_acceleration() {
        let mut encoder = Encoder::new(0, false);
        assert_eq!(turn(&mut encoder, &[1, 3, 2, 0], 0, 1_000), 1);
        assert_eq!(
            turn(&mut encoder, &[1, 3, 2, 0], DETENT_DEBOUNCE_US - 1, 100),
            0
        );
        assert_eq!(turn(&mut encoder, &[1, 3, 2, 0], 20_000, 1_000), 2);
        assert_eq!(turn(&mut encoder, &[1, 3, 2, 0], 30_000, 1_000), 4);
    }
}
