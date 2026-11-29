use core::f64;
use std::time::Duration;

use vexide::time::sleep;

use crate::{chassis::Chassis, math::{angle_error, point::Point}, mp::TrapMotionProfile, timer::Timer};

pub struct RamseteParams {
    pub asyn: bool = false,
    pub local: bool = false,
    pub reset_local: bool = false,
    pub b: f64 = 2.0,
    pub z: f64 = 0.5,
}

/// The control law for RAMSETE
/// 
/// Takes in the tuning parameters, b and zeta, the linear and angular velocities, and the
/// local xy and local heading errors to correct the linear and angular velocities
/// 
/// This should be used by a velocity-based motion
pub fn ramsete(b: f64, zeta: f64, linear: f64, angular: f64, err_xy: Point, err_theta: f64) -> (f64, f64) {
    let k = 2.0 * zeta * (angular * angular + b * linear * linear).sqrt();
    let adj_linear = linear * err_theta.cos() + k * err_xy.y;
    let adj_angular = angular + k * err_theta + if err_theta.abs() <= 1E-6 { 0.0 } else { -b * linear * err_theta.sin() * err_xy.x / err_theta };
    (adj_linear, adj_angular)
}

impl Chassis {
    pub async fn ramsete_follow(&mut self, mut profile: TrapMotionProfile, timeout: f64, params: RamseteParams) {
        // Queue/start the motion and exit if motions were cancelled
        if !self.start_motion(params.reset_local && params.local).await { return; };

        // If the motion is an async motion move this to a detached task
        if params.asyn {
            let mut clone = self.clone();
            vexide::prelude::spawn(async move {
                clone.ramsete_follow(profile, timeout, RamseteParams { asyn: false, ..params }).await;
            }).detach();
            // Free the motion mutex for the newly spawned async motion
            self.end_motion().await;
            return;
        }

        let mut timer = Timer::new(timeout);
        let mut pose = self.get_pose(params.local, true, false).await;
        let mut drive = self.drivetrain.write().await;
        let max_rpm = drive.left_motors.iter_mut().fold(0.0, 
            |v: f64, m| 
                v.max(m.motor().gearset().unwrap_or(vexide::smart::motor::Gearset::Blue).max_rpm())
            ) * drive.gear_ratio;
        let max_vel = max_rpm / 60.0 * drive.wheel_size * f64::consts::PI;
        let track_width = drive.track_width;
        drop(drive);

        while !timer.is_done() {
            pose = self.update_distance(pose, params.local, true, false).await;
            // print!("{:.3},{:.3},{:.3},", pose.x, pose.y, pose.theta);

            let sample = profile.sample_cache(timer.get_time_passed() / 1000.0);

            let motion_running = *self.motion_running.lock().await;
            if !motion_running.1 { timer.resume(); } else {
                self.tank(0.0, 0.0, true).await;
                timer.pause();
                sleep(Duration::from_millis(10)).await;
                continue;
            }
            if !motion_running.0 || sample.is_none() {
                break;
            }
            
            let sample = sample.unwrap();
            let e_pos = sample.0 - (pose.x, pose.y).into();
            let e_heading = angle_error(sample.1, pose.theta, true, crate::math::AngularDirection::Auto);
            let e_pos_t: Point = (e_pos.x * (-pose.theta).cos() + e_pos.y * (-pose.theta).sin(),
                -e_pos.x * (-pose.theta).sin() + e_pos.y * (-pose.theta).cos()).into();

            let (adj_linear, adj_angular) = ramsete(params.b, params.z, sample.2 * 2.15, sample.3 * 2.65, e_pos_t, e_heading);    
            //let (mut adj_linear, mut adj_angular) = (sample.2, sample.3);
            // adj_linear *= 2.15;
            // adj_angular *= 2.65;
            let mut left = adj_linear - (track_width * adj_angular) / 2.0;
            let mut right = adj_linear + (track_width * adj_angular) / 2.0;
            
            let scale = adj_linear.abs() + adj_angular.abs();
            if scale > max_vel {
                left *= max_vel / scale;
                right *= max_vel / scale;
            }
            left *= 60.0 / (3.25 * f64::consts::PI) * 48.0/36.0;
            right *= 60.0 / (3.25 * f64::consts::PI) * 48.0/36.0;
            // print!("{:.3},{:.3},{:.3},", left, right, timer.get_time_passed() / 1000.0);
            
            self.drivetrain.write().await.left_motors.iter_mut().for_each(|m| { let _ = m.move_velocity(left); });
            self.drivetrain.write().await.right_motors.iter_mut().for_each(|m| { let _ = m.move_velocity(right); });
            
            sleep(Duration::from_millis(10)).await;
        }

        self.end_motion().await;
    }
}