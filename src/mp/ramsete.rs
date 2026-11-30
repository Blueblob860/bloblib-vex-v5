use core::f64;
use std::time::Duration;

use vexide::time::sleep;

use crate::{chassis::Chassis, math::{angle_error, point::Point}, mp::TrapMotionProfile, timer::Timer};

pub struct RamseteParams {
    pub asyn: bool = false,
    pub local: bool = false,
    pub reset_local: bool = false,
    pub b: f64 = 2.0,
    pub z: f64 = 0.7,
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
    let adj_angular = angular + k * err_theta - b * linear * err_xy.x * if err_theta.abs() <= 1E-6 { 1.0 } else { err_theta.sin() / err_theta };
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

        // let (mut prev_lin, mut prev_ang) = (0.0, 0.0);

        while !timer.is_done() {
            pose = self.update_distance(pose, params.local, true, false).await;
            print!("{:.3},{:.3},{:.3},", pose.x, pose.y, pose.theta);
            
            let motion_running = *self.motion_running.lock().await;
            if !motion_running.1 { timer.resume(); } else {
                self.tank(0.0, 0.0, true).await;
                timer.pause();
                sleep(Duration::from_millis(10)).await;
                continue;
            }

            let sample = profile.sample_cache(timer.get_time_passed() / 1000.0);
            if !motion_running.0 || sample.is_none() {
                break;
            }
            
            let sample = sample.unwrap();
            let e_pos = sample.0 - (pose.x, pose.y).into();
            let e_pos_t: Point = (e_pos.x * (-pose.theta).cos() + e_pos.y * (-pose.theta).sin(),
                -e_pos.x * (-pose.theta).sin() + e_pos.y * (-pose.theta).cos()).into();
            let e_heading = -angle_error(sample.1, pose.theta, true, crate::math::AngularDirection::Auto);

            let (linear_out, angular_out) = ramsete(params.b, params.z, sample.2, sample.3, e_pos_t, e_heading);
            // let (linear_out, angular_out) = (sample.2, sample.3);
            // let local_speed = self.get_speed(true, true, false).await;
            // print!("({:.4},{:.3},{:.3}),", timer.get_time_passed(), local_speed.y, local_speed.theta);
            // (prev_lin, prev_ang) = (linear_out, angular_out);

            let mut left = linear_out - angular_out * track_width / 2.0;
            let mut right = linear_out + angular_out * track_width / 2.0;
            
            let scale = linear_out.abs() + angular_out.abs();
            if scale > max_vel {
                left *= max_vel / scale;
                right *= max_vel / scale;
            }

            left *= 600.0 / max_vel;
            right *= 600.0 / max_vel;

            print!("{:.3},{:.3},{:.3},", left, right, timer.get_time_passed() / 1000.0);
            
            self.drivetrain.write().await.left_motors.iter_mut().for_each(|m| { let _ = m.move_velocity(left); });
            self.drivetrain.write().await.right_motors.iter_mut().for_each(|m| { let _ = m.move_velocity(right); });
            
            sleep(Duration::from_millis(5)).await;
        }

        self.end_motion().await;
    }
}