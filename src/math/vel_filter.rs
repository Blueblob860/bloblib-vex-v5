use std::time::Instant;

/// An EMA (Exponential Moving Average) aka Low Pass filter, smooths out high-frequency noise
/// but also introduces a phase lag in low-frequencies based on how much smoothing is applied
/// Smoothing factor is based on a 10ms update interval, however is adjusted to match any update interval
#[derive(Debug, Default)]
pub struct EmaFilter {
    previous_val: f64 = 0.0,
    smoothing: f64 = 0.1,
    prev_update: Option<Instant> = None
}

impl EmaFilter {
    /// Create a new `EmaFilter` with the specified smoothing factor
    pub fn new(smoothing: f64) -> Self {
        Self { smoothing, .. }
    }

    /// Update the value of this `EmaFilter`, returning a smoothed value
    pub fn update(&mut self, value: f64) -> f64 {
        let current_time = Instant::now();
        if self.prev_update.is_none() {
            self.previous_val = value;
            self.prev_update = Some(current_time);
        } else {
            let dt = current_time.duration_since(self.prev_update.unwrap()).as_secs_f64();
            self.prev_update = Some(current_time);
            self.previous_val += (1.0 - (dt / self.smoothing)).exp().clamp(0.0, 1.0) * (value - self.previous_val);
        }
        self.previous_val
    }

    /// Update the value of this `EmaFilter`, but use a precomputed value for delta time
    pub fn update_dt(&mut self, value: f64, dt: f64) -> f64 {
        self.previous_val += (1.0 - (dt / self.smoothing)).exp().clamp(0.0, 1.0) * (value - self.previous_val);
        self.previous_val
    }

    /// Reset this `EmaFilter`
    pub fn reset(&mut self, start: f64) {
        self.previous_val = start;
        self.prev_update = None;
    }

    /// Standalone EMA Filter that doesn't require the creation of a wrapper struct
    pub fn ema(now: f64, prev: f64, smooth: f64, dt: f64) -> f64 {
        prev + (1.0 - (dt / smooth)).exp().clamp(0.0, 1.0) * (now - prev)
    }
}

/// To Be Implemented
#[cfg(feature = "vel_filtering")]
pub struct KalmanFilter {

}

/// A Custom Filter for [`crate::motor::FilterType`]
/// Used to hold a generic filter for motor velocity filters
#[cfg(feature = "vel_filtering")]
pub trait CustomFilter {
    /// Update the state of this `CustomFilter`, filtering position and/or velocity
    fn update(&mut self, position: f64, velocity: f64, dt: f64) -> (f64, f64);
    /// Reset the state of this `CustomFilter`
    fn reset(&mut self);
}