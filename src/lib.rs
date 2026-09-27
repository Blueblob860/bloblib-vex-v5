#![feature(default_field_values)]
#![feature(clamp_magnitude)]

pub mod chassis;
pub mod math;
#[cfg(feature = "default_motions")]
pub mod motions;
pub mod motor;
#[cfg(feature = "motion_profiling")]
pub mod mp;
pub mod odom;
pub mod opcontrol;
pub mod pid;
pub mod pose;
pub mod timer;
pub mod tracking_wheel;
#[cfg(feature = "ui")]
pub mod ui;

pub mod prelude {
    pub use vexide::prelude::*;
    pub use crate::{
        chassis::{
            Chassis, ControllerCurve, Drivetrain, Sensors
        },
        motor::FilteredMotor as Motor,
        opcontrol,
        pid::{
            Pid, PidBuilder
        },
        tracking_wheel::TrackingWheel
    };

    #[cfg(feature = "default_motions")]
    pub use crate::{
        math::AngularDirection,
        motions::{
            DriveSide, MoveToPointParams, MoveToPoseParams,
            TurnToHeadingParams, TurnToPointParams
        }
    };

    #[cfg(feature = "motion_profiling")]
    pub use crate::{
        math::{
            curve::Curve,
            point::Point,
        },
        mp::trap_profile::TrapMotionProfile
    };

    #[cfg(feature = "ui")]
    pub use crate::ui;

    #[cfg(feature = "vel_filtering")]
    pub use crate::{
        math::vel_filter::{
            EmaFilter, KalmanFilter
        },
        motor::FilterType
    };
}