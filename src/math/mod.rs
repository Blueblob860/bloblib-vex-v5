pub mod curve;
pub mod point;

use core::f64;

use crate::motions::turn_to_heading::AngularDirection;

pub fn sanitize_angle(angle: f64, radians: bool) -> f64 {
    if radians {
        angle.rem_euclid(f64::consts::TAU)
    } else {
        angle.rem_euclid(360.0)
    }
}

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

pub fn average(vals: Vec<f64>) -> f64 {
    vals.iter().sum::<f64>() / vals.len() as f64
}

pub fn ema(current: f64, previous: f64, smooth: f64) -> f64 {
    smooth * (current - previous) + previous
}