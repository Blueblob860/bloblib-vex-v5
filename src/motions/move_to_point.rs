use core::f64;
use std::time::Duration;

use vexide::time::sleep;

use crate::{chassis::Chassis, math::angle_error, motions::turn_to_heading::AngularDirection, odom::Pose, timer::Timer};

/// Extra parameters for Move to Point
#[derive(Default, Debug, Clone, Copy)]
pub struct MoveToPointParams {
    /// Run this motion in another task
    pub asyn: bool = false,
    /// Make the robot go forwards to the target or backwards to it
    pub forwards: bool = true,
    /// Maximum speed the robot can go
    pub max_speed: f64 = 1.0,
    /// The range that the robot will start settling to the target point
    pub close_range: f64 = 1.5,
    /// The range at which the robot will prepare to start settling
    pub settling_range: f64 = 5.0,
    /// Max speed that the robot can go when settling
    pub max_settling_speed: f64 = 0.2,
    /// Minimum speed the robot can go, enables motion chaining if != 0
    pub min_speed: f64 = 0.0,
    /// Range to exit the motion early (in inches) when chaining motions
    pub early_exit_range: f64 = 0.0,
    /// Use a relative coordinate system rather than the normal one
    pub local: bool = false,
    /// Reset the local position variable at the start of the motion
    pub reset_local_pose: bool = true,
}

impl Chassis {
    /// Move to a given point on the field (in inches), and exits when done or reaches the timeout
    /// 
    /// Linear motion is scaled down by the cosine of the angular error to prioritize fixing angular errors
    /// Angular error correction is disabled 7.5 inches from the target
    pub async fn move_to_point(&mut self, x: f64, y: f64, timeout: f64, mut params: MoveToPointParams) {
        params.early_exit_range = params.early_exit_range.abs();

        // If the motion is an async motion move this to a detached task
        if params.asyn {
            let mut clone = self.clone();
            vexide::prelude::spawn(async move {
                clone.move_to_point(x, y, timeout, MoveToPointParams { asyn: false, ..params }).await;
            }).detach();
            return;
        }

        // Queue/start the motion and exit if motions were cancelled
        let mut self_clone = self.clone();
        let motion_start = self_clone.start_motion(params.reset_local_pose && params.local).await;
        if motion_start.is_none() { return; }

        // Reset PIDs and set initial state
        self.linear.write().await.reset();
        self.angular.write().await.reset();

        let start_max_speed = params.max_speed;
        let mut pose = self.get_pose(params.local, true, false).await;
        let mut timer = Timer::new(timeout);
        let mut close = false;
        let mut prev_linear_out: f64 = 0.0;
        let mut prev_side: Option<bool> = None;
        let mut target = Pose::new(x, y, 0.0);
        target.theta = pose.angle(target);

        loop {
            // Update distance completion var + get the current pose
            pose = self.update_distance(pose, params.local, true, false).await;
            
            // Get the PIDs
            let mut linear = self.linear.write().await;
            let mut angular = self.angular.write().await;

            // Exit if we meet exit conditions, exceed the timeout, or the motion was cancelled
            if (close && (linear.small_exit.get_exit() || linear.large_exit.get_exit())) ||
              timer.is_done() || !self.motion_running.lock().await.0 {
                drop(linear); drop(angular);
                break;
            }
            
            // Check if robot is close enough for settling
            let dist_target = pose.distance(target);
            if dist_target <= params.close_range && !close {
                close = true;
                params.max_speed = prev_linear_out.abs().min(params.max_settling_speed);
            } else if dist_target < (params.close_range + params.settling_range) && !close {
                params.max_speed =  ((dist_target - params.close_range) / params.settling_range) * 
                    (start_max_speed - params.max_settling_speed) + params.max_settling_speed;
            }

            // Check if the robot is on the same side of the point
            let side =
                (pose.y - target.y) * -target.theta.sin() <= (pose.x - target.x) * target.theta.cos() + params.early_exit_range;
            let same_side = side == prev_side.unwrap_or(side);
            // Exit if we cross the point and are close
            if !same_side && params.min_speed != 0.0 { drop(linear); drop(angular); break; }
            prev_side = Some(side);

            // Calculate the anglular error and cosine scaled linear error
            let adjusted_robot_theta = if params.forwards { pose.theta } else { pose.theta + f64::consts::PI };
            let angular_error = angle_error(pose.angle(target), adjusted_robot_theta, true, AngularDirection::Auto);
            let linear_error = dist_target * angle_error(pose.angle(target), pose.theta, true, AngularDirection::Auto).cos();

            // Update exit conditions
            linear.small_exit.update(linear_error);
            linear.large_exit.update(linear_error);
            
            // Get output from PIDs, ignore angular if settling
            let mut linear_out = linear.update(linear_error);
            let mut angular_out = if close { 0.0 } 
                else { angular.update(angular_error.to_degrees()) };
                
            // Apply restrictions on angular momentum
            angular_out = angular_out.clamp(-params.max_speed, params.max_speed);
            // Constrain angular output by max acceleration (slew)
            angular_out = angular.slew(angular_out);

            // Apply restrictions on linear momentum
            linear_out = linear_out.clamp(-params.max_speed, params.max_speed);
            // Constrain linear output by max acceleration (slew) but not for decelerating,
            // since that would interfere with settling
            if !close { linear_out = linear.slew(linear_out); }

            // Prevent moving in the wrong direction
            if params.forwards && !close { linear_out = linear_out.max(0.0); }
            else if !params.forwards && !close { linear_out = linear_out.min(0.0); }

            // Constrain linear output by the minimum speed
            if params.forwards && linear_out < params.min_speed.abs() && linear_out > 0.0 { linear_out = params.min_speed.abs(); }
            if !params.forwards && -linear_out < params.min_speed.abs() && linear_out < 0.0
                { linear_out = -params.min_speed.abs(); }

            // Update previous output
            prev_linear_out = linear_out;

            // Scales the speeds to avoid being clipped by max motor power
            let mut left_power = linear_out + angular_out;
            let mut right_power = linear_out - angular_out;
            let ratio = left_power.abs().max(right_power.abs()) / params.max_speed.min(1.0);
            if ratio > 1.0 {
                left_power /= ratio;
                right_power /= ratio;
            }

            // Move the drivetrain
            drop(linear); drop(angular);
            self.tank(left_power, right_power, true).await;
            
            sleep(Duration::from_millis(10)).await;
        }

        // Return the motion mutex to allow the next motion to start
        self.end_motion(motion_start).await;
    }
}