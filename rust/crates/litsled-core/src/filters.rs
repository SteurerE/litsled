//! Median and exponential moving average filters, ported from `src/logic/filters.h`.

pub const MEDIAN_WINDOW: usize = 5;

#[derive(Clone, Copy, Debug)]
pub struct MedianFilter {
    pub buffer: [f32; MEDIAN_WINDOW],
    pub index: usize,
}

impl Default for MedianFilter {
    fn default() -> Self {
        Self {
            buffer: [0.0; MEDIAN_WINDOW],
            index: 0,
        }
    }
}

impl MedianFilter {
    pub fn new() -> Self {
        Self::default()
    }

    /// Removes spike noise while preserving edges. Buffer is zero-initialized,
    /// matching the original startup behavior.
    pub fn update(&mut self, new_value: f32) -> f32 {
        self.buffer[self.index] = new_value;
        self.index = (self.index + 1) % MEDIAN_WINDOW;

        let mut sorted = self.buffer;
        for i in 0..MEDIAN_WINDOW - 1 {
            for j in (i + 1)..MEDIAN_WINDOW {
                if sorted[i] > sorted[j] {
                    sorted.swap(i, j);
                }
            }
        }
        sorted[MEDIAN_WINDOW / 2]
    }

    pub fn reset(&mut self) {
        self.buffer = [0.0; MEDIAN_WINDOW];
        self.index = 0;
    }
}

#[derive(Clone, Copy, Debug)]
pub struct EmaFilter {
    pub alpha: f32,
    pub value: f32,
    pub initialized: bool,
}

impl EmaFilter {
    pub const fn new(alpha: f32) -> Self {
        Self {
            alpha,
            value: 0.0,
            initialized: false,
        }
    }

    pub fn update(&mut self, new_value: f32) -> f32 {
        if !self.initialized {
            self.value = new_value;
            self.initialized = true;
            return new_value;
        }
        self.value = self.alpha * new_value + (1.0 - self.alpha) * self.value;
        self.value
    }

    pub fn reset(&mut self) {
        self.value = 0.0;
        self.initialized = false;
    }
}
