use std::time::{Duration, Instant};

use vexide::time::sleep;

/// A basic timer struct used for enforcing the timeout on motions
pub struct Timer {
    period: f64,
    elapsed: f64,
    last: Instant,
    paused: bool
}

impl Timer {
    /// Make a new timer that lasts for the specified time in milliseconds
    /// Starts automatically
    pub fn new(time: f64) -> Self {
        Self {
            period: time,
            elapsed: 0.0,
            last: Instant::now(),
            paused: false,
        }
    }

    /// Update the state of the timer
    fn update(&mut self) {
        if !self.paused {
            self.elapsed += self.last.elapsed().as_secs_f64() * 1000.0;
        }
        self.last = Instant::now();
    }

    /// Get the length of the timer
    pub fn get_time_set(&mut self) -> f64 {
        self.update();
        self.period
    }

    /// Get the time left before the timer ends
    pub fn get_time_left(&mut self) -> f64 {
        self.update();
        (self.period - self.elapsed).max(0.0)
    }

    /// Get how long the timer has been running for
    pub fn get_time_passed(&mut self) -> f64 {
        self.update();
        self.elapsed
    }

    /// Get if the timer has been running for longer than it's length
    pub fn is_done(&mut self) -> bool {
        self.update();
        (self.period - self.elapsed) <= 0.0
    }

    /// Get if the timer is paused
    pub fn is_paused(&mut self) -> bool {
        self.update();
        self.paused
    }

    /// Set the period of the timer, then reset
    pub fn set(&mut self, time: f64) {
        self.period = time;
        self.reset();
    }

    /// Reset the elapsed time of the timer, then set the last update to the current time
    pub fn reset(&mut self) {
        self.elapsed = 0.0;
        self.last = Instant::now();
    }

    /// Pause the timer
    pub fn pause(&mut self) {
        self.last = Instant::now();
        self.paused = true;
    }

    /// Resume the timer
    pub fn resume(&mut self) {
        self.last = Instant::now();
        self.paused = false;
    }

    /// Wait until the timer has fully ended, updated every 10ms
    #[must_use = "Sleep futures must be awaited to function"]
    pub async fn wait_until_done(&mut self) {
        loop {
            if self.is_done() { break; }
            sleep(Duration::from_millis(10)).await;
        }
    }
}