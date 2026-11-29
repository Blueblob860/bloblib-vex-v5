#[cfg(feature = "vel_filtering")]
use std::time::Duration;
// #[cfg(feature = "vel_filtering")]
// #[cfg(not(target_os = "vexos"))]
// use std::time::Instant;

use vexide::smart::motor::Motor;
#[cfg(feature = "vel_filtering")]
use vexide::{math::{Angle, Direction}, smart::{PortError, SmartDevice, SmartPort, motor::{BrakeMode, Gearset, MotorControl}}, time::LowResolutionTime};

#[cfg(feature = "vel_filtering")]
use crate::{math::vel_filter::{CustomFilter, EmaFilter, KalmanFilter}, pid::Pid, tracking_wheel::{Encoder, EncoderType}};

/// Stores a filter to be used for FilteredMotors
/// 
/// Certain built-in filters will have their own enum type as
/// they use separate functions to allow them to be reused easily
#[cfg(feature = "vel_filtering")]
pub enum FilterType {
    EmaFilter(EmaFilter),
    KalmanFilter(KalmanFilter),
    CustomFilter(Box<dyn CustomFilter>)
}
#[cfg(not(feature = "vel_filtering"))]
pub type FilteredMotor = Motor;

/// Wrapper for the Vexide Motor struct that implements a velocity
/// filter and velocity controller to enable velocity-based motions
#[cfg(feature = "vel_filtering")]
pub struct FilteredMotor {
    // Main Motor Vars
    pub(crate) motor: Motor,
    pub(crate) vel_pid: Pid,
    pub(crate) filter: FilterType,

    // State Vars
    // #[cfg(target_os = "vexos")]
    pub(crate) last_update: LowResolutionTime,
    // #[cfg(not(target_os = "vexos"))]
    // pub(crate) last_update: Instant,
    pub(crate) velocity_target: Option<f64>,
    pub(crate) position: f64,
    pub(crate) velocity: f64,
    pub(crate) acceleration: f64,
}

#[cfg(feature = "vel_filtering")]
impl FilteredMotor {
    /// Create a new `FilteredMotor` using a 11W V5 Smart Motor
    /// 
    /// Use this to simplify code if you don't need a velocity filter or velocity controller
    /// as it just creates a new [`Motor`]
    pub fn new(port: SmartPort, gear: Gearset, dir: Direction) -> Self {
        Self {
            motor: Motor::new(port, gear, dir),
            vel_pid: Pid::default(),
            filter: FilterType::EmaFilter(EmaFilter::default()),

            // #[cfg(target_os = "vexos")]
            last_update: LowResolutionTime::EPOCH,
            // #[cfg(not(target_os = "vexos"))]
            // last_update: Instant::now(),
            velocity_target: None,
            position: 0.0,
            velocity: 0.0,
            acceleration: 0.0
        }
    }

    /// Create a new `FilteredMotor` using a 5.5W EXP Motor
    /// 
    /// Use this to simplify code if you don't need a velocity filter or velocity controller
    /// as it just creates a new [`Motor`]
    pub fn new_exp(port: SmartPort, dir: Direction) -> Self {
        Self {
            motor: Motor::new_exp(port, dir),
            vel_pid: Pid::default(),
            filter: FilterType::EmaFilter(EmaFilter::default()),

            // #[cfg(target_os = "vexos")]
            last_update: LowResolutionTime::EPOCH,
            // #[cfg(not(target_os = "vexos"))]
            // last_update: Instant::now(),
            velocity_target: None,
            position: 0.0,
            velocity: 0.0,
            acceleration: 0.0
        }
    }

    /// Create a new `FilteredMotor` from a new 11W V5 [`Motor`]
    /// 
    /// Takes in a [`Pid`] configured for DC Feed Forward and/or PI Feedback control
    /// and a velocity (and optionally position) filter
    /// 
    /// For drivetrains and similar, it is recommended to create a seperate set for
    /// 5.5W motors and 11W motors, and clone them into their respective places
    pub fn new_filtered(port: SmartPort, gear: Gearset, dir: Direction, pid: Pid, filter: FilterType) -> Self {
        Self {
            motor: Motor::new(port, gear, dir),
            vel_pid: pid,
            filter,

            // #[cfg(target_os = "vexos")]
            last_update: LowResolutionTime::EPOCH,
            // #[cfg(not(target_os = "vexos"))]
            // last_update: Instant::now(),
            velocity_target: None,
            position: 0.0,
            velocity: 0.0,
            acceleration: 0.0
        }
    }

    /// Create a new `FilteredMotor` from a new 5.5W EXP [`Motor`]
    /// 
    /// Takes in a [`Pid`] configured for DC Feed Forward and/or PI Feedback control
    /// and a velocity (and optionally position) filter
    /// 
    /// For drivetrains and similar, it is recommended to create a seperate set for
    /// 5.5W motors and 11W motors, and clone them into their respective places
    pub fn new_filtered_exp(port: SmartPort, dir: Direction, pid: Pid, filter: FilterType) -> Self {
        Self {
            motor: Motor::new_exp(port, dir),
            vel_pid: pid,
            filter,

            // #[cfg(target_os = "vexos")]
            last_update: LowResolutionTime::EPOCH,
            // #[cfg(not(target_os = "vexos"))]
            // last_update: Instant::now(),
            velocity_target: None,
            position: 0.0,
            velocity: 0.0,
            acceleration: 0.0
        }
    }

    /// Create a new `FilteredMotor` from an existing [`Motor`]
    /// 
    /// Takes in a [`Pid`] configured for DC Feed Forward and/or PI Feedback control
    /// and a velocity (and optionally position) filter
    /// 
    /// For drivetrains and similar, it is recommended to create a seperate set for
    /// 5.5W motors and 11W motors, and clone them into their respective places
    pub fn from_motor(motor: Motor, pid: Pid, filter: FilterType) -> Self {
        Self {
            motor,
            vel_pid: pid,
            filter,

            // #[cfg(target_os = "vexos")]
            last_update: LowResolutionTime::EPOCH,
            // #[cfg(not(target_os = "vexos"))]
            // last_update: Instant::now(),
            velocity_target: None,
            position: 0.0,
            velocity: 0.0,
            acceleration: 0.0
        }
    }

    /// Update the state of the `FilteredMotor`, required to be run at a regular interval of ~10ms to be accurate
    /// 
    /// This function will update the motor's position, velocity, acceleration, and optionally the currently
    /// set voltage based on the set velocity target
    pub fn update(&mut self) -> Result<(), PortError> {
        // Use the motor's internal timestamp to calculate ΔT since the times motors update data can vary
        // #[cfg(target_os = "vexos")]
        let now = self.motor.timestamp().unwrap_or(LowResolutionTime::EPOCH);
        // #[cfg(not(target_os = "vexos"))]
        // let now = Instant::now();
        // If we haven't updated the motor since reset, just set the current position and return
        // #[cfg(target_os = "vexos")]
        let mut position = self.motor.position()?.as_degrees();
        // #[cfg(not(target_os = "vexos"))]
        // let mut position = crate::opcontrol::DRIVE_POS.lock_blocking()[self.motor.port_number() as usize - 1];
        // #[cfg(target_os = "vexos")]
        if self.last_update == LowResolutionTime::EPOCH {
            self.last_update = now;
            self.position = position;
            return Ok(());
        }
        // If we have updated the motor before, then calculate ΔT from the motor timestamps, and if it's malformed,
        // return and wait for a new update
        let dt = now.checked_duration_since(self.last_update).unwrap_or(Duration::ZERO).as_secs_f64();
        if dt < 1E-6 { return Ok(()); }
        self.last_update = now;

        // Temporary variables for position and velocity
        // #[cfg(target_os = "vexos")] {
            position = self.motor.position().unwrap().as_degrees();
        // }
        let mut velocity = (position - self.position) / dt;
        
        // Apply the currently set filter to the motor's position, and if used, position to get a consistent
        // velocity reading
        match &mut self.filter {
            FilterType::EmaFilter(f) => {
                velocity = f.update_dt(velocity, dt);
            }
            FilterType::KalmanFilter(_) => {
                todo!("No Kalman Filters yet :( Sorryyyy");
            }
            FilterType::CustomFilter(f) => {
                (position, velocity) = f.update(position, velocity, dt);
            }
        }
        // print!("{velocity:.3},");

        // Set acceleration, velocity, and position
        // Acceleration isn't filtered as it isn't intended to be used for something other than debugging purposes
        self.acceleration = (velocity - self.velocity) / dt;
        self.velocity = velocity;
        self.position = position;

        // print!("({dt:.4},{velocity:.3}),");
        // If there's a velocity target, use the user-defined motor PI+FF controller to try and reach it
        if let Some(target) = self.velocity_target {
            let mut pid_out = self.vel_pid.update_dcff(velocity, target);
            // if pid_out.is_nan() && !target.is_nan() && !velocity.is_nan() {
            //    // println!("uh oh {target:.3}, {velocity:.3}");
            // }
            pid_out = pid_out.clamp_magnitude(1.0) * self.motor.max_voltage();
            // #[cfg(not(target_os = "vexos"))] {
            //     use crate::opcontrol::DRIVE_VOLTS;
            //     DRIVE_VOLTS.lock_blocking()[self.port_number() as usize - 1] = pid_out;
            // }
            // #[cfg(target_os = "vexos")]
            let _ = self.motor.set_voltage(pid_out);
        }
        Ok(())
    }

    /// Directly set the motor's voltage target, resetting the velocity target
    /// Takes in a percentage of max voltage, from -1.0 to 1.0, and handles multiplication by motor.max_voltage()
    pub fn set_voltage(&mut self, volts: f64) -> Result<(), PortError> {
        self.velocity_target = None;
        // #[cfg(not(target_os = "vexos"))] {
        //     use crate::opcontrol::DRIVE_VOLTS;
        //     DRIVE_VOLTS.lock_blocking()[self.port_number() as usize - 1] = volts;
        // }
        self.motor.set_voltage(volts)?;
        Ok(())
    }

    pub const fn max_voltage(&self) -> f64 {
        self.motor.max_voltage()
    }
    
    /// Get the current filtered velocity of the motor
    pub fn velocity(&mut self) -> Result<Angle, PortError> {
        self.update()?;
        Ok(Angle::from_degrees(self.velocity))
    }

    /// Set a target velocity for the motor to reach, takes a velocity in degrees/sec
    pub fn move_velocity(&mut self, velocity: f64) -> Result<(), PortError> {
        self.velocity_target = Some(velocity);
        self.motor.validate_port()?;
        Ok(())
    }

    /// Get the position of the motor from the most recent update
    pub fn position(&mut self) -> Result<Angle, PortError> {
        self.update()?;
        Ok(Angle::from_degrees(self.position))
    }

    /// Set the position of the motor
    pub fn set_position(&mut self, position: Angle) -> Result<(), PortError> {
        self.position = position.as_degrees();
        self.motor.set_position(position)
    }

    /// Reset the position of the motor to 0
    pub fn reset_position(&mut self) -> Result<(), PortError> {
        self.position = 0.0;
        // #[cfg(target_os = "vexos")]
        return self.motor.reset_position();
        // #[cfg(not(target_os = "vexos"))]
        // return {
        //     use crate::opcontrol::DRIVE_POS;
        //     if let Some(mut p) = DRIVE_POS.try_lock() {
        //         p[self.motor.port_number() as usize] = 0.0;
        //     }
        //     Ok(())
        // }
    }

    pub fn target(&self) -> MotorControl {
        self.motor.target()
    }

    /// Reset the position of the motor along with the velocity, velocity filter,
    /// velocity controller and acceleration
    /// 
    /// Recommended that you only run this when the motor is stable
    pub fn reset(&mut self) -> Result<(), PortError> {
        self.reset_position()?;
        self.velocity = 0.0;
        match &mut self.filter {
            FilterType::EmaFilter(ema_filter) => {
                ema_filter.reset(0.0);
            },
            FilterType::KalmanFilter(_) => {
                todo!("No Kalman Filters yet :( Sorryyyy")
            },
            FilterType::CustomFilter(custom_filter) => {
                custom_filter.reset();
            },
        }
        self.vel_pid.reset();
        self.acceleration = 0.0;
        Ok(())
    }

    /// Get a mutable reference to the [`Motor`] held by this `FilteredMotor`
    pub fn motor(&mut self) -> &mut Motor {
        &mut self.motor
    }

    /// Get a mutable reference to the [`Pid`] used for velocity control
    pub fn get_pid(&mut self) -> &mut Pid {
        &mut self.vel_pid
    }

    /// Set the [`Pid`] used for reaching a velocity target on the [`Motor`]
    pub fn set_pid(&mut self, pid: Pid) -> Result<(), PortError> {
        self.vel_pid = pid;
        self.reset()
    }

    /// Get a mutable reference to the [`FilterType`] used for filtering veloicty
    pub fn get_filter(&mut self) -> &mut FilterType {
        &mut self.filter
    }

    /// Set the [`FilterType`] used for filtering velocity (and optionally position)
    pub fn set_filter(&mut self, filter: FilterType) -> Result<(), PortError> {
        self.filter = filter;
        self.reset()
    }

    /// Set the [`BrakeMode`] of the motor, wrapper for [`Motor::brake`]
    pub fn brake(&mut self, mode: BrakeMode) -> Result<(), PortError> {
        self.motor.brake(mode)
    }

    pub fn port_number(&self) -> u8 {
        self.motor.port_number()
    }
}

#[cfg(feature = "vel_filtering")]
impl Encoder for FilteredMotor {
    type Error = PortError;

    fn position(&self) -> Result<Angle, Self::Error> {
        // #[cfg(target_os="vexos")] {
        self.motor.validate_port()?;
        return Ok(Angle::from_degrees(self.position));
        // }
        // #[cfg(not(target_os="vexos"))]
        // return Ok({
        //     use crate::opcontrol::DRIVE_POS;
        //     use vexide::smart::SmartDevice;
        // 
        //     Angle::from_degrees(DRIVE_POS.lock_blocking()[self.motor.port_number() as usize - 1])
        // });
    }

    fn encoder_type(&self) -> EncoderType {
        if let Ok(gear) = self.motor.gearset() {
            match gear {
                Gearset::Red   => EncoderType::RedMotor,
                Gearset::Green => EncoderType::GreenMotor,
                Gearset::Blue  => EncoderType::BlueMotor,
            }
        } else {
            EncoderType::BlueMotor
        }
    }

    fn reset(&mut self) -> Result<(), Self::Error> {
        // #[cfg(target_os="vexos")]
        self.reset_position()
        // #[cfg(not(target_os="vexos"))]
        // return {
        //     use crate::opcontrol::DRIVE_POS;
        //     use vexide::smart::SmartDevice;
        // 
        //     DRIVE_POS.lock_blocking()[self.motor.port_number() as usize - 1] = 0.0;
        //     Ok(())
        // };
    }
}