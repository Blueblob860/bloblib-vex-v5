use std::time::Instant;

#[derive(Debug, Default)]
pub struct EmaFilter {
    previous_val: f64 = 0.0,
    smoothing: f64 = 0.1,
    prev_update: Option<Instant> = None
}

impl EmaFilter {
    pub fn new(smoothing: f64) -> Self {
        Self { smoothing, .. }
    }

    pub fn update(&mut self, value: f64, current_time: Instant) -> f64 {
        if self.prev_update.is_none() {
            self.previous_val = value;
            self.prev_update = Some(current_time);
        } else {
            let dt = current_time.duration_since(self.prev_update.unwrap()).as_secs_f64() * 100.0;
            self.prev_update = Some(current_time);
            self.previous_val += (1.0 - (dt / self.smoothing)).exp() * (value - self.previous_val);
        }
        self.previous_val
    }

    pub fn update_dt(&mut self, value: f64, dt: f64) -> f64 {
        self.previous_val += (1.0 - (dt / self.smoothing)).exp() * (value - self.previous_val);
        self.previous_val
    }

    pub fn reset(&mut self, start: f64) {
        self.previous_val = start;
        self.prev_update = None;
    }

    pub(crate) fn ema(prev: f64, now: f64, smooth: f64, dt: f64) -> f64 {
        prev + (1.0 - (dt / smooth)).exp() * (now - prev)
    }
}

pub struct KalmanFilter {

}

pub trait CustomFilter {
    fn update(&mut self, position: f64, velocity: f64, dt: f64) -> (f64, f64);
    fn reset(&mut self);
}