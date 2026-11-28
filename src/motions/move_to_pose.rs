use core::f64;
use std::time::Duration;

use vexide::time::sleep;

use crate::{chassis::Chassis, math::angle_error, math::AngularDirection, pose::Pose, timer::Timer};

/// Extra parameters for Move to Pose
#[derive(Debug, Default, Clone, Copy)]
pub struct MoveToPoseParams {
    /// Run this motion in another task
    pub asyn: bool = true,
    /// Move forwards towards the target point/heading
    pub forwards: bool = true,
    /// Custom override for `chassis.horizontal_drift`
    pub horizontal_drift: Option<f64> = None,
    /// Controls how aggressive the curve is based on distance to the carrot point
    pub d_lead: f64 = 0.6,
    /// Priority of linear movement; higher prioritizes linear
    pub turn_smoothness: f64 = 0.0,
    /// Targets a "ghost" point between the initial carrot and `d_lead` carrot to control the curve
    pub g_lead: f64 = 0.0,
    /// Maximum speed the robot will travel at
    pub max_speed: f64 = 1.0,
    pub coasting_min_speed: f64 = 0.0,
    /// The range that the robot will start settling to the target point
    pub stopping_range: f64 = 2.0,
    /// The range at which the robot will prepare to start settling
    pub settling_range: f64 = 7.5,
    /// Max speed that the robot can go when settling
    pub max_settling_speed: f64 = 0.47,
    /// Minimum speed the robot will travel at, enables motion chaining when != 0
    pub min_speed: f64 = 0.0,
    /// Range at which the boomerang controller should exit at when motion chaining, in inches
    pub early_exit_range: f64 = 0.0,
    /// Use a relative coordinate system rather than the global one
    pub local: bool = false,
    /// Reset the relative coordinate system at the end of the motion
    pub reset_local_pose: bool = true,
}

impl Chassis {
    /// Use a boomerang controller to move the robot to the specified pose
    /// where x and y are in inches and theta is in degrees
    /// 
    /// The robot will follow the curve of a quadratic bezier curve, and will only
    /// exit when both the linear and angular PIDs have settled or the timeout has
    /// expired.
    /// 
    /// The amount that the boomerang is curved can be controlled using the `d_lead`
    /// parameter in `params`, and the maximum speed while turning can be controlled
    /// with `horizontal_drift` in either the `Chassis` or an argument in `params`
    pub async fn move_to_pose(&mut self, x: f64, y: f64, theta: f64, timeout: f64, mut params: MoveToPoseParams) {
        // Queue/start the motion and exit if the motion has already been cancelled
        if !self.start_motion(params.reset_local_pose && params.local).await { return; };

        // If the motion is an async motion move this to a detached task
        if params.asyn {
            let mut clone = self.clone();
            vexide::prelude::spawn(async move {
                clone.move_to_pose(x, y, theta, timeout, MoveToPoseParams { asyn: false, ..params }).await;
            }).detach();
            self.end_motion().await;
            return;
        }

        // Reset linear and angular pids with their exit conditions
        self.linear.write().await.reset();
        self.angular.write().await.reset();

        // Calculate the target pose in Standard Form
        let mut target = Pose::new(x, y, f64::consts::TAU - theta.to_radians());
        if !params.forwards { target.theta = (target.theta + f64::consts::PI).rem_euclid(f64::consts::TAU); }

        // Use the horizontal drift specified in chassis if there is none in params
        params.horizontal_drift = Some(params.horizontal_drift.unwrap_or(self.drivetrain.read().await.horizontal_drift));

        // State variables
        let mut max_speed = params.max_speed;
        let mut min_speed = params.coasting_min_speed;
        let mut pose = self.get_pose(params.local, true, false).await;
        let mut timer = Timer::new(timeout);
        let mut stopping = false;
        let mut linear_settled = false;
        let mut prev_same_side = false;

        while !timer.is_done() {
            // Update distance completion variable and get the current pose
            pose = self.update_distance(pose, params.local, true, false).await;

            // Get a lock on the Linear and Angular PIDs
            let mut linear = self.linear.write().await;
            let mut angular = self.angular.write().await;
            
            // Exit if we satisfy the exit conditions, exceeded the time limit or
            // the motion has been canceled prematurely
            let motion_running = *self.motion_running.lock().await;
            if !motion_running.1 { timer.resume(); } else {
                drop(linear); drop(angular);
                self.tank(0.0, 0.0, true).await;
                timer.pause();
                sleep(Duration::from_millis(10)).await;
                continue;
            }
            if (stopping && linear_settled && (angular.small_exit.get_exit() || angular.large_exit.get_exit())) || !motion_running.0 {
                drop(linear); drop(angular);
                break;
            }
            
            // Calculate distance to the target point
            let dist_target = pose.distance(target);
            
            // Check if the robot is close enough to the target to start settling
            if dist_target <= params.stopping_range && !stopping {
                stopping = true;
                max_speed = params.max_settling_speed;
                min_speed = params.min_speed;
            } else if dist_target < params.settling_range {
                let to_stopping = (dist_target - params.stopping_range) / (params.settling_range - params.stopping_range);
                max_speed = max_speed.min(to_stopping * (params.max_speed - params.max_settling_speed) + params.max_settling_speed);
                min_speed = min_speed.min(to_stopping * to_stopping * (params.coasting_min_speed - params.min_speed) + params.min_speed);
            }
            
            // Check if the Linear PID has settled
            if linear.large_exit.get_exit() && linear.small_exit.get_exit() { linear_settled = true; }

            // Calculate the carrot point position
            let mut carrot = target;
            // If close, then go straight to the target and ignore distance and ghost leads
            if !stopping {
                carrot = carrot - Pose::new(target.theta.sin(), target.theta.cos(), 0.0) * params.d_lead * dist_target;
                // If we are settling then ignore ghost leads and just use distance
                let init_carrot = target - Pose::new(target.theta.sin(), target.theta.cos(), 0.0) * dist_target;
                let ghost_carrot = carrot - (carrot - init_carrot) * params.g_lead;
                if pose.distance(ghost_carrot) > pose.distance(carrot) {
                    carrot = ghost_carrot;
                }
            }

            // Check if the robot is on the same side as the carrot point
            let robot_side =
                (pose.y - target.y) * -target.theta.sin() <= (pose.x - target.x) * target.theta.cos() + params.early_exit_range;
            let carrot_side = (carrot.y - target.y) * -target.theta.sin() <=
                                    (carrot.x - target.x) * target.theta.cos() + params.early_exit_range;
            let same_side = robot_side == carrot_side;
            // Early exit if close and has crossed the carrot point and the motion is chained
            if !same_side && prev_same_side && stopping && params.min_speed != 0.0 { drop(linear); drop(angular); break; }
            prev_same_side = same_side;
        
            // Calculate error
            let adjusted_robot_theta = if params.forwards { pose.theta } else { pose.theta + f64::consts::PI };
            let mut angular_error = -angle_error(adjusted_robot_theta, pose.angle(carrot), true, AngularDirection::Auto);
            if stopping {
                let target_error = angle_error(adjusted_robot_theta, target.theta, true, AngularDirection::Auto);
                angular_error = (dist_target / params.stopping_range) * (angular_error + target_error) - target_error;
            }
            let mut linear_error = pose.distance(carrot);
            // Only cosine scale when settling, multiply by the sign of cosine
            // otherwise because max_slip_speed takes care of linear_out
            if stopping { linear_error *= angle_error(pose.theta, pose.angle(carrot), true, AngularDirection::Auto).cos(); }
                else { linear_error *= angle_error(pose.theta, pose.angle(carrot), true, AngularDirection::Auto).cos().signum(); }
            print!("{angular_error:.3},{linear_error:.2},");

            // Update exit conditions
            linear.small_exit.update(linear_error);
            linear.large_exit.update(linear_error);
            angular.small_exit.update(angular_error.to_degrees());
            angular.large_exit.update(angular_error.to_degrees());
        
            // Get output from PIDs
            let mut linear_out = linear.update(linear_error);
            let mut angular_out = angular.update(angular_error.to_degrees());
            
            // Apply restrictions on angular and linear speed
            angular_out = angular_out.clamp(-max_speed, max_speed);
            linear_out = linear_out.clamp(-max_speed, max_speed);
            
            // Constrain linear output by max acceleration (slew)
            if !stopping { linear_out = linear.slew(linear_out) };
            
            // Constrain linear output by the max speed it can travel at without slipping
            let radius = 1.0 / pose.curvature(carrot).abs();
            let max_slip_speed = (params.horizontal_drift.unwrap() * radius * 9.8).sqrt();
            linear_out = linear_out.clamp(-max_slip_speed, max_slip_speed);
            // Prioritize angular movement over linear movement
            let overturn = angular_out.abs() + linear_out.abs() - max_speed - max_speed * params.turn_smoothness;
            if overturn > 0.0 { linear_out -= if linear_out > 0.0 { overturn } else { -overturn }; }

            // Prevent moving in the wrong direction
            if params.forwards && !stopping { linear_out = linear_out.max(0.0); }
            else if !params.forwards && !stopping { linear_out = linear_out.min(0.0); }
        
            // Constrain linear output by the minimum speed
            if params.forwards && linear_out < min_speed.abs() && linear_out > 0.0 { linear_out = min_speed.abs() };
            if !params.forwards && -linear_out < min_speed.abs() && linear_out < 0.0
                { linear_out = -min_speed.abs(); }

            linear.update_last(linear_out);
        
            // Clamp the output to [0.0, 1.0] to prevent oversaturating the motors
            let mut left_power = linear_out + angular_out;
            let mut right_power = linear_out - angular_out;
            let ratio = left_power.abs().max(right_power.abs()) / max_speed.min(1.0);
            if ratio > 1.0 {
                left_power /= ratio;
                right_power /= ratio;
            }
        
            // Move the drivetrain
            drop(linear); drop(angular);
            self.tank(left_power.clamp_magnitude(1.0), right_power.clamp_magnitude(1.0), true).await;

            sleep(Duration::from_millis(10)).await;
        }

        // Return the motion mutex and exit
        self.end_motion().await;
    }
}