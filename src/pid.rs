use std::{rc::Rc, time::Instant};

use vexide::sync::RwLock;

use crate::math::vel_filter::EmaFilter;

/// Generalized Pid struct to handle Pid tasks, DC FF tasks,
/// store early exits, and slew state
/// Kp, Ki and Kd are for classical closed-loop only Pid control,
/// units are in percent, and max output is supposed to be 1.0
pub struct Pid {
    // Classical PID Constants in percent of max output (1.0)
    pub kp: f64 = 12.5, pub ki: f64 = 0.0, pub kd: f64 = 15.0,
    // Integral Error Optimizations
    // Windup range prevents the integral error from growing if the error is too high
    // Sign flip reset resets integral error if it flips signs
    // Integral range clamps the magnitude of the integral range
    pub windup_range: f64 = 4.0, pub sign_flip_reset: bool = true,
    pub int_range: f64 = 100.0,
    // Small and Large Early Exit Conditions
    pub small_exit: ExitCondition = ExitCondition::new(1.0, 1000.0),
    pub large_exit: ExitCondition = ExitCondition::new(5.0, 4000.0),
    // Slew rate of the PID, ie how much is the output allowed to increase
    // within 10ms, in percent of max output (1.0)
    pub slew: f64 = 0.100,

    // DC Motor feedforward constants
    // Ks is how much voltage you need to overcome friction
    // Kv is how much voltage you need to maintain a certain velocity
    // Ka is how much voltage you need to create some acceleration
    // All units in percent of max voltage, see fn update_dcff for more info
    pub ks: f64 = 0.0, pub kv: f64 = 0.0, pub ka: f64 = 0.0,
    // FB mask is the scale on the tanh mask on the PI controller should be for DCFF commands
    pub fb_mask: f64 = 0.0,

    // State variables
    prev_target: f64 = 0.0, accel: f64 = 0.0,
    prev_err: f64 = 0.0, prev_slew_err: f64 =  0.0, integral: f64 = 0.0,
    prev_pid_update: Instant, prev_slew_update: Instant, prev_target_update: Instant,
}

impl Default for Pid {
    fn default() -> Self {
        Self {
            prev_pid_update: Instant::now(),
            prev_slew_update: Instant::now(),
            prev_target_update: Instant::now(),
            ..
        }
    }
}

/// Convenience struct to specify all the Pid variables in one place
/// to easily create a new Pid instance
#[derive(Clone, Copy)]
pub struct PidBuilder {
    // See struct Pid for explanations
    pub kp: f64 = 10.0, pub ki: f64 = 0.0, pub kd: f64 = 3.0, pub slew: f64 = 0.8,
    pub windup_range: f64 = 4.0, pub sign_flip_reset: bool = false,
    pub int_range: f64 = 0.0,
    pub small_error: f64 = 1.0, pub small_error_timeout: f64 = 1000.0,
    pub large_error: f64 = 5.0, pub large_error_timeout: f64 = 4000.0,

    pub ks: f64 = 0.0866635800675, pub kv: f64 = 0.150553303677, pub ka: f64 = 0.00311258366289,
    pub fb_mask: f64 = 0.9,
}

impl From<PidBuilder> for Pid {
    /// Create a new Pid from a PidBuilder
    fn from(value: PidBuilder) -> Self {
        Self {
            kp: value.kp,
            ki: value.ki,
            kd: value.kd,
            slew: value.slew,
            windup_range: value.windup_range,
            sign_flip_reset: value.sign_flip_reset,
            int_range: value.int_range,
            small_exit: ExitCondition::new(value.small_error, value.small_error_timeout),
            large_exit: ExitCondition::new(value.large_error, value.large_error_timeout),
            prev_pid_update: Instant::now(),
            prev_slew_update: Instant::now(),
            ks: value.ks,
            kv: value.kv,
            ka: value.ka,
            fb_mask: value.fb_mask,
            prev_target_update: Instant::now(),
            ..
        }
    }
}

impl From<PidBuilder> for Rc<RwLock<Pid>> {
    /// Sugar to not have to specify the Rc<RwLock<T>> in Chassis init
    fn from(value: PidBuilder) -> Self {
        Rc::new(RwLock::new(value.into()))
    }
}

impl Pid {
    /// Update the value of a traditional closed-loop Pid controller
    /// Takes an error value and outputs a value from 0.0 -> 1.0
    /// as a percent of the maximum output.
    /// The function already scales integral and derivative error by delta-time
    pub fn update(&mut self, error: f64) -> f64 {
        // Get the time since the last update
        let now = Instant::now();
        let dt = self.prev_pid_update.elapsed().as_secs_f64() * 1000.0;
        self.prev_pid_update = now;
        // Integral error is the sum of all the previous errors multiplied by step size (dt in units of 10ms)
        self.integral += error * dt * 0.1;
        // Integral error optimizations
        //   - If we cross the target value, then we probably don't need integral error anymore and we can discard it
        //   - If we aren't close to the target value then integral error would unnecessarily increase,
        //   causing an overshoot so we can ignore it if we aren't within a certain range
        if (error.signum() != self.prev_err.signum() && self.sign_flip_reset)
            || (error.abs() > self.windup_range && self.windup_range != 0.0)
        {
            self.integral = 0.0;
        }
        self.integral = self.integral.clamp_magnitude(self.int_range);
        // Derivative error calculation, just a simple delta y / delta t
        let derivative = (error - self.prev_err) / dt * 10.0;
        self.prev_err = error;
        // Final Pid output, scale all the tuning constants down to 0.0-1.0 values, then multiply by respective errors
        // Think of each like a spring minimizing their respective errors to 0
        (self.kp * error / 100.0)
            + (self.ki * self.integral / 100.0)
            + (self.kd * derivative / 100.0)
    }

    /// Update the value of a closed-loop PI controller combined with a open-loop DC Feedforward controller
    /// Takes the current velocity, along with the velocity target
    /// Returns motor voltage between 0.0 -> 1.0 as a percent of maximum voltage
    pub fn update_dcff(&mut self, vel: f64, vel_target: f64) -> f64 {
        // Get the delta between this update and the last update to scale integral and acceleration terms
        let now = Instant::now();
        let dt = self.prev_pid_update.elapsed().as_secs_f64();
        self.prev_pid_update = now;

        // Get the error for the P term, and the accel for the A term
        // Acceleration isn't filtered yet
        let error = vel_target - vel;
        if vel_target != self.prev_target {
            self.accel = (vel_target - self.prev_target) / self.prev_target_update.elapsed().as_secs_f64();
            self.prev_target_update = Instant::now();
            self.prev_target = vel_target;
        }
        
        // Calculate the integral, uses the same optimizations as traditional PID control
        // It is recommended to not use sign_flip_reset and instead bound integral error more tightly
        self.integral += error * dt * 100.0;
        if (error.signum() != self.prev_err.signum() && self.sign_flip_reset)
          || (error.abs() > self.windup_range && self.windup_range != 0.0) {
            self.integral = 0.0;
        }
        self.integral = self.integral.clamp_magnitude(self.int_range);
        self.prev_err = error;
        
        // Only use feedback control when the motor has gotten up to speed
        // This can help reduce chatter in the geartrain
        // let fb_mask = (vel.abs() * self.fb_mask).tanh().abs();
        let fb_mask = 1.0;
        // if error.is_nan() && !vel_target.is_nan() { println!("uh oh"); }
        // Traditional PI loop
        // print!("({:.0},{:.2},{:.2}),", dt*10000.0, vel, vel_target);
        ((self.kp * error / 100.0)
            + (self.ki * self.integral / 100.0)) * fb_mask
            // Static friction coefficient, try and leave this a lil
            // lower than necessary to account for tolerances
            + (self.ks * vel_target.signum())
            // Velocity coefficent, how much voltage do you need to maintain x velocity units
            + (self.kv / 100.0 * vel_target)
            // Acceleration coefficent, how much voltage do you need to maintain an acceleration
            + (self.ka / 100.0 * self.accel * dt)
    }

    /// Reset this `Pid`, along with the associated slew state and [`ExitCondition`]s
    /// 
    /// Expect this function to be split in the future
    pub fn reset(&mut self) {
        self.prev_err = 0.0;
        self.integral = 0.0;
        self.prev_pid_update = Instant::now();
        self.prev_slew_err = 0.0;
        self.prev_slew_update = Instant::now();
        self.small_exit.reset();
        self.large_exit.reset();
    }

    /// Limit 
    pub fn slew(&mut self, target: f64) -> f64 {
        if self.slew == 0.0 {
            return target;
        }
        let now = Instant::now();
        let dt = self.prev_slew_update.elapsed().as_secs_f64() * 100.0;
        self.prev_slew_update = now;

        let mut corrected = target - self.prev_slew_err;
        if corrected.abs() > self.slew * dt {
            corrected = self.prev_slew_err + corrected.signum() * (self.slew / 100.0) * dt;
        } else {
            corrected = target;
        };
        self.prev_slew_err = corrected;
        corrected
    }

    pub fn update_last(&mut self, last_out: f64) {
        self.prev_slew_err = last_out;
    }
}

/// A simple wrapper struct to keep track of exit conditions, time is in milliseconds
pub struct ExitCondition {
    pub range: f64,
    pub time: f64,
    start: Option<Instant>,
    pub done: bool,
}

impl ExitCondition {
    /// Creates a new `ExitCondition` with a range and time
    pub const fn new(range: f64, time: f64) -> Self {
        Self {
            range,
            time,
            start: None,
            done: false,
        }
    }

    /// Alias for `self.done`, exists for parity with LemLib
    pub fn get_exit(&mut self) -> bool {
        self.done
    }

    /// Update the state of this `ExitCondition` based on an input, uses the same units as `self.range`
    pub fn update(&mut self, input: f64) -> bool {
        let now = Instant::now();
        if input.abs() > self.range {
            self.start = None;
        } else if self.start.is_none() {
            self.start = Some(now);
        } else if self.start.unwrap().elapsed().as_secs_f64() * 1000.0 > self.time {
            self.done = true
        };
        self.done
    }

    /// Reset this `ExitCondition`'s state
    pub fn reset(&mut self) {
        self.start = None;
        self.done = false;
    }
}
