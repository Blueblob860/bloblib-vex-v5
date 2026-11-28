use core::f64;
use std::{rc::Rc, time::{Duration, Instant}};

use vexide::{prelude::{Controller, InertialSensor}, smart::motor::BrakeMode, sync::{Mutex, RwLock}, task::Task, time::sleep};

use crate::{motor::FilteredMotor, odom::OdomLoop, pid::Pid, pose::Pose, tracking_wheel::{Encoder, TrackingWheel}};

/// A Differential Drivetrain with an arbitrary amount of motors on either side
/// Has a vector of [`FilteredMotor`]s for each side of the drivetrain
/// the track width of the drive, the wheel size and gear ratio, along with
/// the horizontal traction of the drivetrain for calculating maximum turning speed in motions
pub struct Drivetrain {
    pub left_motors: Vec<FilteredMotor>,
    pub right_motors: Vec<FilteredMotor>,
    pub track_width: f64,
    pub wheel_size: f64,
    pub gear_ratio: f64,
    pub horizontal_drift: f64,
}

impl Drivetrain {
    /// Create a new drivetrain
    pub fn new(left_motors: Vec<FilteredMotor>, right_motors: Vec<FilteredMotor>, track_width: f64, wheel_size: f64, gear_ratio: f64, horizontal_drift: f64) -> Self {
        Self { left_motors, right_motors, track_width, wheel_size, gear_ratio, horizontal_drift }
    }
}

/// Sensors for odometry, can have up to 2 vertical/horizontal tracking wheels,
/// an inertial sensor (highly recommended), along with a scale factor for correcting
/// some inertial sensor drift
#[derive(Default)]
pub struct Sensors {
    pub vertical_1: Option<TrackingWheel>,
    pub vertical_2: Option<TrackingWheel>,
    pub horizontal_1: Option<TrackingWheel>,
    pub horizontal_2: Option<TrackingWheel>,
    pub imu: Option<InertialSensor>,
    pub imu_scaler: f64 = 1.0,
    pub imu_calibrated: bool = false,
}

impl Sensors {
    /// Creates a new instance of this struct, alias for `Sensors::default`
    pub fn new() -> Self {
        Self::default()
    }
}

/// Controller drive curve, has an inner deadband (range at which the joystick can stick to its position),
/// minimum output (minimum voltage from 0.0 -> 1.0 at which motors move) and gain (amount of curve towards)
/// lower output values
#[derive(Clone)]
pub struct ControllerCurve {
    deadband: f64,
    min_output: f64,
    gain: f64
}

impl ControllerCurve {
    /// Create a new `ControllerCurve`
    pub const fn new(deadband: f64, min_output: f64, gain: f64) -> Self {
        Self { deadband, min_output, gain }
    }

    /// Transform an input voltage based on the configuration of this `ControllerCurve`
    pub fn curve(&self, input: f64) -> f64 {
        if input.abs() < self.deadband { return 0.0; }
        let g = input.abs() - self.deadband;
        let gs: f64 = 1.0 - self.deadband;
        let i = self.gain.powf(g - 1.0) * g * input.signum();
        let is: f64 = self.gain.powf(gs - 1.0) * gs;
        (1.0 - self.min_output) * (i * 1.0 / is) + self.min_output * input.signum()
    }
}

impl Default for ControllerCurve {
    fn default() -> Self {
        Self {
            deadband: 0.0,
            min_output: 0.0,
            gain: 1.0,
        }
    }
}

/// Chassis struct that holds the state of the drivetrain + some optional stuff used for info display
/// 
/// Holds the
///  - Drivetrain
///  - Linear + Angular PIDs
///  - Throttle + Steer Drive Curves
///  - Odom loop / sensors,
///  - Controller (for IMU calibration debug)
///  - Distance travelled (for wait_distance)
///  - Motion mutexes
#[derive(Clone)]
pub struct Chassis {
    pub drivetrain: Rc<RwLock<Drivetrain>>,
    pub linear: Rc<RwLock<Pid>>,
    pub angular: Rc<RwLock<Pid>>,
    pub sensors: Rc<RwLock<Sensors>>,
    pub throttle: ControllerCurve,
    pub steer: ControllerCurve,
    pub odom: Rc<RwLock<OdomLoop>>,
    pub controller: Rc<RwLock<Controller>>,
    pub dist_travelled: Rc<RwLock<f64>>,
    pub motion_running: Rc<Mutex<(bool, bool)>>,
    pub motion_queued: Rc<Mutex<bool>>,
    pub motion_start: Rc<Mutex<Instant>>,
}

impl Chassis {
    /// Creates a new Chassis, automatically wraps the input arguments in Rc<RwLock<T>> for convenience
    pub fn new(drivetrain: Drivetrain, sensors: Sensors, controller: Controller) -> Self {
        let drivetrain = Rc::new(RwLock::new(drivetrain));
        let sensors = Rc::new(RwLock::new(sensors));
        let odom = Rc::new(RwLock::new(OdomLoop::new(drivetrain.clone(), sensors.clone())));
        Self {
            drivetrain,
            linear: Rc::new(RwLock::new(Pid::default())),
            angular: Rc::new(RwLock::new(Pid::default())),
            sensors,
            throttle: ControllerCurve::default(),
            steer: ControllerCurve::default(),
            odom,
            controller: Rc::new(RwLock::new(controller)),
            dist_travelled: Rc::new(RwLock::new(0.0)),
            motion_running: Rc::new(Mutex::new((false, false))),
            motion_queued: Rc::new(Mutex::new(false)),
            motion_start: Rc::new(Mutex::new(Instant::now()))
        }
    }

    /// Calibrate the IMU, optionally printing debug information to the controller
    pub async fn calibrate_imu(&mut self) -> bool {
        let mut sensors = self.sensors.write().await;
        if sensors.imu.is_none() { return false; }
        let mut controller = self.controller.write().await;
        
        println!("Calibrating IMU");
        controller.try_set_text("Calibrating...", 3, 1).ok();

        let calibration_start = Instant::now();
        if let Err(e) = sensors.imu.as_mut().unwrap().calibrate().await {
            eprintln!("Calibration Failed with Error: {e} in");
            controller.try_set_text("Calibration Failed!", 3, 1).ok();
            sensors.imu_calibrated = false;
            drop(sensors);
            drop(controller);
            return false;
        }
        let time = calibration_start.elapsed().as_secs_f64();
        sensors.imu_calibrated = true;
        println!("Calibration Succeeded in {time:.2} Seconds!");
        controller.try_set_text(format!("Calibrated in {time:.2}"), 3, 1).ok();
        
        drop(sensors);
        drop(controller);
        true
    }

    /// Calibrate the chassis by attempting to calibrate the IMU 5 times, and then initializing and running
    /// the Odom task, returning it as a `Task<()>`
    /// 
    /// It's recommended to store the task handle in a variable until the program ends so that the odom loop
    /// doesn't end
    pub async fn calibrate(&mut self, calibrate_imu: bool) -> Task<()> {
        if calibrate_imu {
            for _ in 0..5 {
                if self.calibrate_imu().await {
                    break;
                };
            }
            if !self.sensors.read().await.imu_calibrated {
                self.controller.write().await.try_rumble("...").ok();
            }
        }

        let mut drive  = self.drivetrain.write().await;
        drive.left_motors.reset().ok();
        drive.right_motors.reset().ok();
        drop(drive);

        let mut sensors = self.sensors.write().await;
        if let Some(v1) = &mut sensors.vertical_1 { v1.reset().ok(); };
        if let Some(v2) = &mut sensors.vertical_2 { v2.reset().ok(); };
        if let Some(h1) = &mut sensors.horizontal_1 { h1.reset().ok(); };
        if let Some(h2) = &mut sensors.horizontal_2 { h2.reset().ok(); };
        drop(sensors);

        OdomLoop::odom_loop(self.odom.clone()).await
    }

    /// Set the current pose of the robot, takes in a [`Pose`],
    /// if the pose is used for local motions (default false),
    /// if the heading of the pose is in radians (default false),
    /// and if the heading is in standard position (default false)
    pub async fn set_pose(&mut self, pose: Pose, local: bool, radians: bool, standard_pos: bool) {
        self.odom.write().await.set_pose(pose, local, radians, standard_pos);
    }

    /// Gets the current pose of the robot, returning a [`Pose`]
    /// 
    /// Optional Args:
    /// 
    /// local: Get the pose used for local motions (false)
    /// 
    /// radians: Return the heading in radians (false)
    /// 
    /// standard_pos: Return the heading in standard position (false)
    pub async fn get_pose(&self, local: bool, radians: bool, standard_pos: bool) -> Pose {
        self.odom.read().await.get_pose(local, radians, standard_pos)
    }

    /// Gets the current velocity of the robot, returning a [`Pose`]
    /// 
    /// Optional Args:
    /// 
    /// local: Get the local velocity (false)
    /// 
    /// radians: Return the heading velocity in radians (false)
    /// 
    /// standard_pos: Return the heading velocity in standard position (false)
    pub async fn get_speed(&self, local: bool, radians: bool, standard_pos: bool) -> Pose {
        self.odom.read().await.get_speed(local, radians, standard_pos)
    }

    /// Estimates the pose of the robot after a certain period of time
    /// 
    /// Optional Args:
    /// 
    /// radians: Return the heading in radians (false)
    pub async fn estimate_pose(&self, time: f64, radians: bool) -> Pose {
        self.odom.read().await.estimate_pose(time, radians)
    }

    /// Wait until the robot has travelled a certain distance or the current motion has ended
    pub async fn wait_until_distance(&self, distance: f64) {
        loop {
            let dist_travelled = *self.dist_travelled.read().await;
            if dist_travelled > distance || dist_travelled == -1.0 { return; }
            vexide::prelude::sleep(Duration::from_millis(10)).await;
        }
    }

    /// Wait until the robot has turned a certain angle or the current motion has ended
    pub async fn wait_until_angle(&self, angle: f64, local: bool, radians: bool, standard_pos: bool) {
        loop {
            if (self.get_pose(local, radians, standard_pos).await.theta - angle).abs() < 0.2
              || *self.dist_travelled.read().await == -1.0 {
                return;
            }
            vexide::prelude::sleep(Duration::from_millis(10)).await;
        }
    }

    /// Wait until the current motion ends
    pub async fn wait_until_done(&self) {
        loop {
            if *self.dist_travelled.read().await == -1.0 { return; }
            vexide::prelude::sleep(Duration::from_millis(5)).await;
        }
    }

    /// Start a new motion, returning a handle to the motion start mutex (containing the motion start time)
    /// 
    /// If a motion is running this function will wait until the current motion is done
    /// 
    /// When the motion starts, this function will check to see if the motion is still running, and if not,
    /// return no mutex, but if it is still running, it will set the distance completion variable to 0.0,
    /// (optionally) reset the local coordinate system, and then return the motion mutex
    pub async fn start_motion(&mut self, local_reset: bool) -> bool {
        loop {
            if !*self.motion_queued.lock().await { break; }
            vexide::prelude::sleep(Duration::from_millis(10)).await;
        }
        *self.motion_queued.lock().await = true;

        loop {
            if !self.motion_running.lock().await.0  { break; }
            vexide::prelude::sleep(Duration::from_millis(10)).await;
        }
        if *self.motion_queued.lock().await {
            *self.motion_queued.lock().await = false;
            self.motion_running.lock().await.0 = true;

            *self.dist_travelled.write().await = 0.0;
            if local_reset { self.set_pose(Pose::default(), true, true, false).await; }
            true
        } else {
            false
        }
    }

    /// Updates the distance completion variable, this is a wrapper around [`Chassis::get_pose`] that also
    /// takes in the previous pose to update the currently travelled distance
    /// 
    /// This function also returns the current pose, and can be used as a direct replacement for [`Chassis::get_pose`]
    /// in motions
    pub async fn update_distance(&mut self, last_pose: Pose, local: bool, radians: bool, standard_pos: bool) -> Pose {
        let pose = self.get_pose(local, radians, standard_pos).await;
        *self.dist_travelled.write().await += pose.distance(last_pose);
        pose
    }

    /// Ends this motion, stopping the drivetrain, resetting the distance travelled status,
    /// advancing the queue, and discarding the lock on the motion mutex
    pub async fn end_motion(&mut self) {
        self.tank(0.0, 0.0, true).await;
        *self.dist_travelled.write().await = -1.0;
        let mut running_motion = self.motion_running.lock().await;
        *running_motion = (false, false);
    }

    pub async fn pause_motion(&mut self) {
        self.motion_running.lock().await.1 = true;
    }

    pub async fn unpause_motion(&mut self) {
        self.motion_running.lock().await.1 = false;
    }

    /// Cancels the execution of the current motion
    pub async fn cancel_motion(&mut self) {
        let mut lock = self.motion_running.lock().await;
        lock.0 = false;
        lock.1 = false;
        drop(lock);
        sleep(Duration::from_millis(10)).await;
    }

    /// Cancels the execution of all running and queued motions
    pub async fn cancel_all_motions(&mut self) {
        let mut lock = self.motion_running.lock().await;
        lock.0 = false;
        lock.1 = false;
        drop(lock);
        *self.motion_queued.lock().await = false;
        sleep(Duration::from_millis(10)).await;
    }

    /// Set the brake mode of all motors in the drivetrain
    pub async fn set_brake_mode(&mut self, mode: BrakeMode) {
        let mut drive = self.drivetrain.write().await;
        drive.left_motors.iter_mut().for_each(|m| { let _ = m.brake(mode); });
        drive.right_motors.iter_mut().for_each(|m| { let _ = m.brake(mode); });
        drop(drive);
    }
}