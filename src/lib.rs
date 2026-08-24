#![feature(default_field_values)]
#![feature(clamp_magnitude)]

pub mod chassis;
pub mod math;
pub mod motions;
pub mod motor;
pub mod mp;
pub mod odom;
pub mod opcontrol;
pub mod pid;
pub mod pose;
pub mod timer;
pub mod tracking_wheel;

pub mod prelude {
    pub use crate::{
        chassis::{
            Chassis, ControllerCurve, Drivetrain, Sensors
        },
        math::{
            curve::Curve,
            point::Point,
            vel_filter::{
                EmaFilter, KalmanFilter
            }
        },
        motions::{
            AngularDirection, DriveSide, MoveToPointParams, MoveToPoseParams,
            TurnToHeadingParams, TurnToPointParams
        },
        motor::{
            FilterType, FilteredMotor
        },
        mp::trap_profile::TrapMotionProfile,
        opcontrol,
        pid::{
            Pid, PidBuilder
        },
        tracking_wheel::{
            TrackingWheel
        }
    };
}