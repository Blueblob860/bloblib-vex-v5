#[cfg(feature = "motion_profiling")]
pub mod curve;
#[cfg(feature = "motion_profiling")]
pub mod point;
pub mod vel_filter;

use core::f64;

/// Ensures the angle is contained within 1 turn
pub fn sanitize_angle(angle: f64, radians: bool) -> f64 {
    if radians {
        angle.rem_euclid(f64::consts::TAU)
    } else {
        angle.rem_euclid(360.0)
    }
}

/// Either specifies a given rotational direction or has no preference for either
#[derive(Default, Debug, Clone, Copy, PartialEq, PartialOrd)]
pub enum AngularDirection {
    #[default]
    Auto,
    Clockwise,
    CounterClockwise
}

/// Get the error between two angles, optionally in a specific direction rather than the closest direction
/// Default direction is `AngularDirection::Auto`
pub fn angle_error(target: f64, position: f64, radians: bool, direction: AngularDirection) -> f64 {
    let target = sanitize_angle(target, radians);
    let position = sanitize_angle(position, radians);
    let max = if radians { f64::consts::TAU } else { 360.0 };
    let raw_error = target - position;
    match direction {
        AngularDirection::Auto => {
            let rem = raw_error.rem_euclid(max);
            if rem > max / 2.0 { rem - max } else { rem }
        },
        AngularDirection::Clockwise => if raw_error < 0.0 { raw_error + max } else { raw_error },
        AngularDirection::CounterClockwise => if raw_error > 0.0 { raw_error - max } else { raw_error }
    }
}

/// Average all the values in a vector
pub fn average(vals: Vec<f64>) -> f64 {
    vals.iter().sum::<f64>() / vals.len() as f64
}