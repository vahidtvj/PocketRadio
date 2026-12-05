#[derive(Clone, Copy)]
pub struct Debounce {
    stable: bool,
    candidate: bool,
    count: u8,
    required: u8,
}

impl Debounce {
    pub const fn new(initial: bool, required: u8) -> Self {
        Self {
            stable: initial,
            candidate: initial,
            count: 0,
            required,
        }
    }

    pub fn update(&mut self, sample: bool) -> Option<bool> {
        if sample == self.stable {
            self.candidate = sample;
            self.count = 0;
            return None;
        }

        if sample == self.candidate {
            self.count = self.count.saturating_add(1);
        } else {
            self.candidate = sample;
            self.count = 1;
        }

        if self.count < self.required {
            return None;
        }

        self.stable = self.candidate;
        self.count = 0;
        Some(self.stable)
    }

    pub const fn stable(&self) -> bool {
        self.stable
    }

    pub const fn is_settled(&self) -> bool {
        self.count == 0
    }
}

#[cfg(test)]
mod tests {
    use super::Debounce;

    #[test]
    fn rejects_bounce_and_accepts_stable_samples() {
        let mut debounce = Debounce::new(false, 3);
        assert_eq!(debounce.update(true), None);
        assert_eq!(debounce.update(false), None);
        assert_eq!(debounce.update(true), None);
        assert_eq!(debounce.update(true), None);
        assert!(!debounce.is_settled());
        assert_eq!(debounce.update(true), Some(true));
        assert!(debounce.is_settled());
        assert_eq!(debounce.update(false), None);
        assert_eq!(debounce.update(true), None);
        assert!(debounce.stable());
    }
}
