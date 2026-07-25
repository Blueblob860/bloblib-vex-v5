use std::time::Duration;

use vexide::{math::{Angle, Direction}, smart::{PortError, SmartDevice, SmartPort, motor::{BrakeMode, Gearset}}, time::LowResolutionTime};

use crate::{math::vel_filter::{CustomFilter, EmaFilter, KalmanFilter}, pid::Pid, tracking_wheel::{Encoder, EncoderType}};

pub enum FilterType {
    EmaFilter(EmaFilter),
    KalmanFilter(KalmanFilter),
    CustomFilter(Box<dyn CustomFilter>)
}

pub struct FilteredMotor {
    // Main Motor Vars
    pub(crate) motor: vexide::smart::motor::Motor,
    pub(crate) vel_pid: Pid,
    pub(crate) filter: FilterType,

    // State Vars
    pub(crate) last_update: LowResolutionTime,
    pub(crate) velocity_target: Option<f64>,
    pub(crate) position: f64,
    pub(crate) velocity: f64,
    pub(crate) acceleration: f64,
}

impl FilteredMotor {
    pub fn new(port: SmartPort, gear: Gearset, dir: Direction) -> Self {
        Self {
            motor: vexide::smart::motor::Motor::new(port, gear, dir),
            vel_pid: Pid::default(),
            filter: FilterType::EmaFilter(EmaFilter::default()),

            last_update: LowResolutionTime::EPOCH,
            velocity_target: None,
            position: 0.0,
            velocity: 0.0,
            acceleration: 0.0
        }
    }

    pub fn update(&mut self) {
        let now = self.motor.timestamp().unwrap_or(LowResolutionTime::EPOCH);
        if self.last_update == LowResolutionTime::EPOCH { self.last_update = now; return; }
        let dt = now.checked_duration_since(self.last_update).unwrap_or(Duration::ZERO).as_secs_f64();
        if dt < 1E-6 { return; }
        self.last_update = now;

        let mut position = self.motor.position().unwrap().as_degrees();
        let mut velocity = (position - self.position) / dt;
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

        self.acceleration = (velocity - self.velocity) / dt;
        self.velocity = velocity;
        self.position = position;

        if let Some(target) = self.velocity_target {
            let mut pid_out = self.vel_pid.update_dcff(velocity, target);
            pid_out = pid_out.clamp(-1.0, 1.0) * self.motor.max_voltage();
            let _ = self.motor.set_voltage(pid_out);
        }
    }

    pub fn set_voltage(&mut self, volts: f64) -> Result<(), PortError> {
        self.motor.set_voltage(volts * self.motor.max_voltage())?;
        self.velocity_target = None;
        Ok(())
    }
    
    pub fn velocity(&self) -> Angle {
        Angle::from_degrees(self.velocity)
    }

    pub fn move_velocity(&mut self, velocity: f64) -> Result<(), PortError> {
        self.motor.validate_port()?;
        self.vel_pid.reset();
        self.velocity_target = Some(velocity);
        Ok(())
    }

    pub fn position(&self) -> Angle {
        Angle::from_degrees(self.position)
    }

    pub fn set_position(&mut self, position: Angle) -> Result<(), PortError> {
        self.position = position.as_degrees();
        self.motor.set_position(position)
    }

    pub fn reset_position(&mut self) -> Result<(), PortError> {
        self.position = 0.0;
        self.motor.reset_position()
    }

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

    pub fn motor(&mut self) -> &mut vexide::smart::motor::Motor {
        &mut self.motor
    }

    pub fn get_pid(&mut self) -> &mut Pid {
        &mut self.vel_pid
    }

    pub fn set_pid(&mut self, pid: Pid) -> Result<(), PortError>{
        self.vel_pid = pid;
        self.reset()
    }

    pub fn get_filter(&mut self) -> &mut FilterType {
        &mut self.filter
    }

    pub fn set_filter(&mut self, filter: FilterType) -> Result<(), PortError> {
        self.filter = filter;
        self.reset()
    }

    pub fn set_filter_pid(&mut self, filter: FilterType, pid: Pid) -> Result<(), PortError> {
        self.filter = filter;
        self.vel_pid = pid;
        self.reset()
    }

    pub fn brake(&mut self, mode: BrakeMode) -> Result<(), PortError> {
        self.motor.brake(mode)
    }
}

impl Encoder for FilteredMotor {
    type Error = PortError;

    fn position(&self) -> Result<Angle, Self::Error> {
        #[cfg(target_os="vexos")]
        return Ok(FilteredMotor::position(self));
        #[cfg(not(target_os="vexos"))]
        return Ok({
            use crate::opcontrol::DRIVE_POS;
            use vexide::smart::SmartDevice;

            Angle::from_degrees(DRIVE_POS.lock_blocking()[self.motor.port_number() as usize - 1])
        });
    }

    fn encoder_type(&self) -> EncoderType {
        if let Ok(gear) = self.motor.gearset() {
            match gear {
                Gearset::Red   => EncoderType::RedMotor,
                Gearset::Green => EncoderType::GreenMotor,
                Gearset::Blue  => EncoderType::BlueMotor,
            }
        } else {
            EncoderType::GreenMotor
        }
    }

    fn reset(&mut self) -> Result<(), Self::Error> {
        #[cfg(target_os="vexos")]
        return self.reset_position();
        #[cfg(not(target_os="vexos"))]
        return {
            use crate::opcontrol::DRIVE_POS;
            use vexide::smart::SmartDevice;

            DRIVE_POS.lock_blocking()[self.motor.port_number() as usize - 1] = 0.0;
            Ok(())
        };
    }
}