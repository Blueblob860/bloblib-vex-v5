use std::time::Duration;

use vexide::{smart::motor::{BrakeMode, MotorControl}, time::sleep};

use crate::{chassis::Chassis, math::angle_error, math::AngularDirection, pose::Pose, timer::Timer};

/// Left or right side of the drive
#[derive(Debug, PartialEq, Eq)]
pub enum DriveSide {
    Left,
    Right
}

/// Extra parameters for turn to heading that didn't fit in the main function
#[derive(Debug, Default, Clone, Copy)]
pub struct TurnToHeadingParams {
    pub asyn: bool = true,
    /// Direction to turn in
    pub direction: AngularDirection = AngularDirection::Auto,
    /// Maximum speed to turn at
    pub max_speed: f64 = 1.0,
    /// Minimum speed to turn at, enables motion chaining when != 0
    pub min_speed: f64 = 0.0,
    /// Acceptible error to exti early at when motion chaining
    pub early_exit_range: f64 = 1.0,
    /// Use a relative coordinate system rather than the global one
    pub local: bool = false,
    /// Reset the relative coordinate system's origin to the robot
    pub reset_local_pose: bool = true,
}

/// State struct for all turning based algorithms
#[derive(Default, Debug)]
pub(crate) struct TurnToHeading {
    pub params: TurnToHeadingParams,
    pub prev_power: f64, pub prev_raw_delta: Option<f64>, 
    pub prev_delta: Option<f64>, pub settling: bool
}

impl TurnToHeading {
    /// Calculate motor power for turning based on the current pose and a given target angle
    pub(crate) async fn tick(&mut self, theta: f64, pose: Pose, chassis: &mut Chassis) -> Option<f64> {
        // Get the angular PID from the chassis
        let mut angular = chassis.angular.write().await;

        // Get how far we are from our target angle (ignoring direction),
        // if we switch sides of the target we should start settling
        let raw_delta = angle_error(pose.theta, theta, false, AngularDirection::Auto);
        if raw_delta.signum() != self.prev_raw_delta.unwrap_or(raw_delta).signum() { self.settling = true };
        self.prev_raw_delta = Some(raw_delta);

        // Angular error used by the PID, if we are settling ignore direction
        // If we are settling only use the preferred direction
        let delta = if self.settling { raw_delta }
            else { angle_error(pose.theta, theta, false, self.params.direction) };

        // If the motion is chained and we are within our early exit range or swap sides
        // of the target angle, then we can exit early
        if self.params.min_speed != 0.0 && (delta.abs() < self.params.early_exit_range 
            || delta.signum() != self.prev_delta.unwrap_or(delta).signum()) {
            drop(angular);
            return None;
        }
        self.prev_delta = Some(delta);

        // Get the motor power and update exit conditions
        let mut motor_power = angular.update(delta);
        angular.large_exit.update(delta); angular.small_exit.update(delta);
        // Clamp the motor power to our maximum speed
        if motor_power > self.params.max_speed { motor_power = self.params.max_speed; }
        else if motor_power < -self.params.max_speed { motor_power = -self.params.max_speed; }
        // If we are far from the target also limit aceleration
        if delta.abs() > 20.0 { motor_power = angular.slew(motor_power); }
        // Make sure we are at least going at the minimum speed for chaining
        if motor_power < 0.0 && motor_power > -self.params.min_speed { motor_power = -self.params.min_speed; }
        else if motor_power > 0.0 && motor_power < self.params.min_speed { motor_power = self.params.min_speed; }
        self.prev_power = motor_power;

        // Return the angular PID and return the motor power
        drop(angular);
        Some(motor_power)
    }
}

impl Chassis {
    /// Turn to the specified heading, and optionally from a certain direction
    /// specified in `params`
    pub async fn turn_to_heading(&mut self, theta: f64, timeout: f64, params: TurnToHeadingParams) {
        // Queue/start the motion and exit if motions were cancelled
        if !self.start_motion(params.reset_local_pose && params.local).await { return; };

        // If the motion is an async motion move this to a detached task
        if params.asyn {
            let mut clone = self.clone();
            vexide::prelude::spawn(async move {
                clone.turn_to_heading(theta, timeout, TurnToHeadingParams { asyn: false, ..params }).await;
            }).detach();
            // Free the motion mutex for the newly spawned async motion
            self.end_motion().await;
            return;
        }

        // Reset the angular PID
        self.angular.write().await.reset();
        // Set our state variables
        let mut pose = self.get_pose(params.local, false, false).await;
        let mut timer = Timer::new(timeout);
        let mut turn_state = TurnToHeading { params, ..Default::default() };

        while !timer.is_done() {
            // Update our current pose and the distance completion variable
            // This shouldn't change at all since we are just turning
            pose = self.update_distance(pose, params.local, false, false).await;

            // Check if the angular PID settled
            let mut angular = self.angular.write().await;
            let angular_settled = angular.small_exit.get_exit() && angular.large_exit.get_exit();
            drop(angular);
            // If the angular PID settled, we've run out of time or the motion was cancelled
            // then we can end the motion
            let motion_running = *self.motion_running.lock().await;
            if !motion_running.1 { timer.resume(); } else {
                self.tank(0.0, 0.0, true).await;
                timer.pause();
                sleep(Duration::from_millis(10)).await;
                continue;
            }
            if !motion_running.0 || angular_settled {
                break;
            }

            // Calculate the power needed for turning and set the motor voltage to that
            let motor_power = turn_state.tick(theta, pose, self).await;
            if motor_power.is_none() { break; }
            let motor_power = motor_power.unwrap();
            self.tank(-motor_power, motor_power, true).await;

            sleep(Duration::from_millis(10)).await;
        }

        // Return the motion mutex
        self.end_motion().await;
    }

    /// Turn to the specific heading but also lock one side of the drivetrain
    /// Same params as normal turn to heading
    pub async fn swing_to_heading(&mut self, theta: f64, locked_side: DriveSide, timeout: f64, params: TurnToHeadingParams) {
        // Queue/start the motion and exit if motions were cancelled
        if !self.start_motion(params.reset_local_pose && params.local).await { return; };

        // If the motion is an async motion move this to a detached task
        if params.asyn {
            let mut clone = self.clone();
            vexide::prelude::spawn(async move {
                clone.swing_to_heading(theta, locked_side, timeout, TurnToHeadingParams { asyn: false, ..params }).await;
            }).detach();
            // Free the motion mutex for the newly spawned async motion
            self.end_motion().await;
            return;
        }

        // Reset the angular PID
        self.angular.write().await.reset();
        
        // Store the current brake mode of the side to lock
        let mut dt = self.drivetrain.write().await;
        let motor_target = if locked_side == DriveSide::Left { dt.left_motors[0].target() }
            else { dt.right_motors[0].target() };
        let brake_mode = match motor_target {
            MotorControl::Brake(brake) => brake,
            _ => BrakeMode::Coast,
        };
        // And lock that side by setting it's break mode to hold
        if locked_side == DriveSide::Left { dt.left_motors.iter_mut().for_each(|m| { m.brake(BrakeMode::Hold).ok(); }); }
            else { dt.right_motors.iter_mut().for_each(|m| { m.brake(BrakeMode::Hold).ok(); } ); };
        drop(dt);
        
        // Set our state variables
        let mut pose = self.get_pose(params.local, false, false).await;
        let mut timer = Timer::new(timeout);
        let mut turn_state = TurnToHeading { params, ..Default::default() };

        loop {
            // Update the distance completion variable
            pose = self.update_distance(pose, params.local, false, false).await;

            // Check if the angular PID has settled
            let mut angular = self.angular.write().await;
            let angular_settled = angular.small_exit.get_exit() && angular.large_exit.get_exit();
            drop(angular);
            // And exit if it's settled, we've run out of time, or the motion was cancelled
            let motion_running = *self.motion_running.lock().await;
            if !motion_running.1 { timer.resume(); } else {
                self.tank(0.0, 0.0, true).await;
                timer.pause();
                sleep(Duration::from_millis(10)).await;
                continue;
            }
            if !motion_running.0 || angular_settled {
                break;
            }

            // Get the motor power needed to complete the swing turn
            // and exit if we don't get any
            pose.theta = pose.theta.rem_euclid(360.0);
            let motor_power = turn_state.tick(theta, pose, self).await;
            if motor_power.is_none() { break; }
            let motor_power = motor_power.unwrap();

            // Now only drive the unlocked side of the drive, holding the locked one
            if locked_side == DriveSide::Left {
                self.tank(0.0, motor_power, true).await;
                let mut dt = self.drivetrain.write().await;
                dt.left_motors.iter_mut().for_each(|m| { m.brake(BrakeMode::Hold).ok(); });
                drop(dt);
            } else {
                self.tank(-motor_power, 0.0, true).await;
                let mut dt = self.drivetrain.write().await;
                dt.right_motors.iter_mut().for_each(|m| { m.brake(BrakeMode::Hold).ok(); });
                drop(dt);
            }
            
            sleep(Duration::from_millis(10)).await;
        }

        // Reset the brake mode and return the motion mutex
        self.set_brake_mode(brake_mode).await;
        self.end_motion().await;
    }
}