use core::f64;
use std::{ops::Mul, rc::Rc, time::{Duration, Instant}};

use vexide::{math::Angle, sync::RwLock, task::Task, time::{sleep, sleep_until}};

use crate::{chassis::{Drivetrain, Sensors}, tracking_wheel::Encoder, math::vel_filter::EmaFilter, pose::Pose};

/// The Odometry loop as a separate struct to contain it's state and organize things a little better
pub struct OdomLoop {
    /// A reference to the `Drivetrain`
    pub drivetrain: Rc<RwLock<Drivetrain>>,
    /// A reference to the Odometry `Sensors`
    pub sensors: Rc<RwLock<Sensors>>,
    /// The current field-centric `Pose`
    pub(crate) pose: Pose,
    /// The current robot-centric `Pose`
    pub(crate) local_pose: Pose,
    /// The current field-centric velocity of the robot
    pub(crate) speed: Pose,
    /// The current robot-centric velocity of the robot
    pub(crate) local_speed: Pose,
    /// The previous state of the sensors
    prev_left_drive: f64,
    prev_right_drive: f64,
    prev_vertical1: f64,
    prev_vertical2: f64,
    prev_horizontal1: f64,
    prev_horizontal2: f64,
    prev_imu: f64,
    /// Previous update time
    prev_update: Instant,
    /// If the odom loop is running
    running: bool,
}

impl OdomLoop {
    /// Create a new `OdomLoop` from the `Drivetrain` and odometry `Sensors`
    pub(crate) fn new(drivetrain: Rc<RwLock<Drivetrain>>, sensors: Rc<RwLock<Sensors>>) -> Self {
        Self {
            drivetrain,
            sensors,
            pose: Pose::new(0.0, 0.0, 0.0),
            local_pose: Pose::new(0.0, 0.0, 0.0),
            speed: Pose::new(0.0, 0.0, 0.0),
            local_speed: Pose::new(0.0, 0.0, 0.0),
            prev_left_drive: 0.0,
            prev_right_drive: 0.0,
            prev_vertical1: 0.0,
            prev_vertical2: 0.0,
            prev_horizontal1: 0.0,
            prev_horizontal2: 0.0,
            prev_imu: 0.0,
            prev_update: Instant::now(),
            running: false,
        }
    }

    /// See [`crate::chassis::Chassis::get_pose`]
    pub(crate) fn get_pose(&self, local: bool, radians: bool, standard_pos: bool) -> Pose {
        let mut pose = if local { self.local_pose } else { self.pose };
        if standard_pos { pose.theta = f64::consts::TAU - pose.theta; }
        if !radians { pose.theta = pose.theta.to_degrees(); }
        pose
    }

    /// See [`crate::chassis::Chassis::set_pose`]
    pub(crate) fn set_pose(&mut self, pose: Pose, local: bool, radians: bool, standard_pos: bool) {
        let mut new_pose = pose;
        if standard_pos { new_pose.theta = -(f64::consts::TAU - new_pose.theta); }
        if !radians { new_pose.theta = new_pose.theta.to_degrees(); }
        if local { self.local_pose = new_pose; } else { self.pose = new_pose; }
    }

    /// See [`crate::chassis::Chassis::get_speed`]
    pub(crate) fn get_speed(&self, local: bool, radians: bool, standard_pos: bool) -> Pose {
        let mut speed = if local { self.local_speed } else { self.speed };
        if standard_pos { speed.theta = f64::consts::TAU - speed.theta; }
        if !radians { speed.theta = speed.theta.to_degrees(); }
        speed
    }

    /// See [`crate::chassis::Chassis::estimate_pose`]
    pub(crate) fn estimate_pose(&self, time: f64, radians: bool) -> Pose {
        let current_pose = self.pose;
        let current_speed = self.local_speed;
        let delta_local = current_speed * time;

        let avg_heading = current_pose.theta + delta_local.theta * 0.5;
        let future_pose = current_pose + Pose {
            x: delta_local.x * -avg_heading.cos() + delta_local.y * avg_heading.sin(),
            y: delta_local.x * avg_heading.sin() + delta_local.y * avg_heading.cos(),
            theta: delta_local.theta
        };
        if radians { future_pose }
        else { Pose::new(future_pose.x, future_pose.y, future_pose.theta.to_degrees()) }
    }

    /// Update the current position of the robot through Odometry
    pub async fn update(&mut self) {
        // Update the current state of all sensors
        let sensors = self.sensors.read().await;
        let mut drive = self.drivetrain.write().await;

        #[cfg(feature = "vel_filtering")] {
            drive.left_motors.iter_mut().for_each(|m| { let _ = m.update(); });
            drive.right_motors.iter_mut().for_each(|m| { let _ = m.update(); });
        }

        let ld = drive.left_motors.position().unwrap_or(Angle::ZERO).as_radians() * drive.gear_ratio * drive.wheel_size / 2.0;
        let rd = drive.right_motors.position().unwrap_or(Angle::ZERO).as_radians() * drive.gear_ratio * drive.wheel_size / 2.0;
        drop(drive);

        let v1 = if let Some(v1) = &sensors.vertical_1 { v1.get_distance_traveled().unwrap_or(0.0) } else { 0.0 };
        let v2 = if let Some(v2) = &sensors.vertical_2 { v2.get_distance_traveled().unwrap_or(0.0) } else { 0.0 };
        let h1 = if let Some(h1) = &sensors.horizontal_1 { h1.get_distance_traveled().unwrap_or(0.0) } else { 0.0 };
        let h2 = if let Some(h2) = &sensors.horizontal_2 { h2.get_distance_traveled().unwrap_or(0.0) } else { 0.0 };
        let imu = if let Some(imu) = &sensors.imu { if let Ok(heading) = imu.rotation() { heading.as_radians().mul(sensors.imu_scaler) } else { 0.0 } } else { 0.0 };

        // Calculate the change in sensor outputs
        let delta_ld = ld - self.prev_left_drive;
        let delta_rd = rd - self.prev_right_drive;
        let delta_v1 = v1 - self.prev_vertical1;
        let delta_v2 = v2 - self.prev_vertical2;
        let delta_h1 = h1 - self.prev_horizontal1;
        let delta_h2 = h2 - self.prev_horizontal2;
        let delta_imu = imu - self.prev_imu;

        // Update previous values
        self.prev_left_drive = ld;
        self.prev_right_drive = rd;
        self.prev_vertical1 = v1;
        self.prev_vertical2 = v2;
        self.prev_horizontal1 = h1;
        self.prev_horizontal2 = h2;
        self.prev_imu = imu;

        // Calculate the heading
        // Priority:
        // - Dual Horizontals
        // - Dual Verticals
        // - IMU
        // - Drivetrain Motors
        let mut heading = self.pose.theta;
        // Try with the two horizontal sensors first
        if let Some(h1) = &sensors.horizontal_1
           && let Some(h2) = &sensors.horizontal_2 {
            heading -= (delta_h1 - delta_h2) / (h1.get_offset() - h2.get_offset());
        }
        // Next try with two vertical sensors
        else if let Some(v1) = &sensors.vertical_1
           && let Some(v2) = &sensors.vertical_2 {
            heading -= (delta_v1 - delta_v2) / (v1.get_offset() - v2.get_offset());
        }
        // Now try the IMU
        else if sensors.imu_calibrated {
            heading += delta_imu;
        }
        // Fall back to the drive if there aren't any options left
        else  {
            heading += (delta_ld - delta_rd) / self.drivetrain.read().await.track_width;
        }
        let delta_heading = heading - self.pose.theta;
        let avg_heading = self.pose.theta + delta_heading / 2.0;
        let avg_local_heading = self.local_pose.theta + delta_heading / 2.0;

        // Calculate change in X and Y
        #[allow(unused_assignments)]
        let (mut delta_h, mut delta_v) = (0.0, 0.0);
        let (mut h_offset, mut v_offset) = (0.0, 0.0);
        if let Some(h1) = &sensors.horizontal_1 {
            delta_h = delta_h1;
            h_offset = h1.get_offset();
            if let Some(h2) = &sensors.horizontal_2 {
                h_offset = (h_offset + h2.get_offset()) / 2.0;
                delta_h = (delta_h + delta_h2) / 2.0;
            }
        }
        if let Some(v1) = &sensors.vertical_1 {
            delta_v = delta_v1;
            v_offset = v1.get_offset();
            if let Some(v2) = &sensors.vertical_2 {
                v_offset = (v_offset + v2.get_offset()) / 2.0;
                delta_v = (delta_v + delta_v2) / 2.0;
            }
        } else {
            let drive = self.drivetrain.read().await;
            delta_v = (delta_ld + delta_rd) / 2.0;
            drop(drive);
        }

        // Calculate Local X and Y deltas
        let (delta_lx, delta_ly) = if delta_heading == 0.0 {
            (delta_h, delta_v)
        } else {
            ( 2.0 * (delta_heading / 2.0).sin() * delta_h / (delta_heading + h_offset),
              2.0 * (delta_heading / 2.0).sin() * delta_v / (delta_heading + v_offset) )
        };

        // Update pose and local (last reset) pose
        let prev_pose = self.pose;
        self.pose = self.pose + Pose {
            x: delta_lx * -avg_heading.cos() + delta_ly * avg_heading.sin(),
            y: delta_lx * avg_heading.sin() + delta_ly * avg_heading.cos(),
            theta: 0.0
        };
        self.pose.theta = heading;
        self.local_pose = self.local_pose + Pose {
            x: delta_lx * -avg_local_heading.cos() + delta_ly * avg_local_heading.sin(),
            y: delta_lx * avg_local_heading.sin() + delta_ly * avg_local_heading.cos(),
            theta: 0.0
        };
        self.local_pose.theta += delta_heading;
        
        let now = Instant::now();
        let dt = self.prev_update.elapsed().as_secs_f64();
        self.prev_update = now;

        // Update the speed and local speed of the robot, filtered through an EMA filter
        self.speed.x = EmaFilter::ema((self.pose.x - prev_pose.x) / dt, self.speed.x, 0.005, dt);
        self.speed.y = EmaFilter::ema((self.pose.y - prev_pose.y) / dt, self.speed.y, 0.005, dt);
        self.speed.theta = EmaFilter::ema((self.pose.theta - prev_pose.theta) / dt, self.speed.theta, 0.005, dt);

        self.local_speed.x = EmaFilter::ema(delta_lx / dt, self.local_speed.x, 0.95, 1000.0 * dt);
        self.local_speed.y = EmaFilter::ema(delta_ly / dt, self.local_speed.y, 0.95, 1000.0 * dt);
        self.local_speed.theta = EmaFilter::ema(delta_heading / dt, self.local_speed.theta, 0.95, 1000.0 * dt);
        // print!("({:.4},{:.3},{:.3}),", dt, self.local_speed.y, self.local_speed.theta);
    }

    pub(crate) async fn odom_loop(odom_task: Rc<RwLock<OdomLoop>>) -> Task<()> {
        if odom_task.read().await.running { return vexide::prelude::spawn( async move {} ); }
        odom_task.write().await.running = true;

        let odom_task_2 = odom_task.clone();

        #[cfg(not(target_os = "vexos"))]
        vexide::prelude::spawn(async move {
            let mut last_physics_update = Instant::now();
            let mass = 6.5;
            let wheel_dia = (2.75 * 2.54) / 100.0;
            let n_wheel = 9.81 * mass / 4.0;
            let inertia_side = 0.00001180375;
            let coeff_rolling_res = 0.0098;
            let coeff_visc_frict = 0.025;
            loop {
                let update = Instant::now();
                let dt = update.duration_since(last_physics_update).as_secs_f64();
                last_physics_update = update;

                use crate::opcontrol::{DRIVE_POS, DRIVE_VEL, DRIVE_VOLTS};
                use vexide::smart::SmartDevice;

                let odom = odom_task_2.read().await;
                let mut drive = odom.drivetrain.write().await;
                let volts = DRIVE_VOLTS.lock().await;
                let mut vel = DRIVE_VEL.lock().await;
                let mut pos = DRIVE_POS.lock().await;

                let (mut left_torque, mut left_velocity) = drive.left_motors.iter().fold((0.0, 0.0), |j, m| {
                    let port = m.motor.port_number() as usize - 1;
                    let rpm = vel[port] / (wheel_dia * f64::consts::PI) * 60.0;
                    let torque = match m.motor.motor_type() {
                        vexide::smart::motor::MotorType::Exp => {
                            let back_emf = (f64::consts::TAU * rpm) / (60. * 4.0);
                            let current = ((volts[port] - back_emf) / 2.4).clamp_magnitude(2.5);
                            0.18 * current
                        },
                        vexide::smart::motor::MotorType::V5 => {
                            let back_emf = (f64::consts::TAU * rpm) / (60. * 6.);
                            let current = ((volts[port] - back_emf) / 3.).clamp_magnitude(2.5);
                            0.14 * current
                        },
                    };
                    (j.0 + torque, j.1 + vel[port])
                });
                left_velocity /= drive.left_motors.len() as f64;
                let left_rolling_res = left_velocity.signum() * 
                    if left_velocity.abs() < 1E-5 {
                        left_torque.abs().min(coeff_rolling_res * n_wheel)
                    } else {
                        let ang_mom = inertia_side * left_velocity / wheel_dia;
                        (ang_mom.abs() + left_torque.abs() * dt).min(coeff_rolling_res * n_wheel * dt) / dt
                    };
                left_torque -= left_rolling_res + coeff_visc_frict * left_velocity;

                let (mut right_torque, mut right_velocity) = drive.right_motors.iter().fold((0.0, 0.0), |j, m| {
                    let port = m.motor.port_number() as usize - 1;
                    let rpm = vel[port] / (wheel_dia * f64::consts::PI) * 60.0;
                    let torque = match m.motor.motor_type() {
                        vexide::smart::motor::MotorType::Exp => {
                            let back_emf = (f64::consts::TAU * rpm) / (60. * 4.0);
                            let current = ((volts[port] - back_emf) / 2.4).clamp_magnitude(2.5);
                            0.18 * current
                        },
                        vexide::smart::motor::MotorType::V5 => {
                            let back_emf = (f64::consts::TAU * rpm) / (60. * 6.);
                            let current = ((volts[port] - back_emf) / 3.).clamp_magnitude(2.5);
                            //print!("{:.2}, {:.2}, {:.2}; ", volts[port], back_emf, current);
                            0.14 * current
                        },
                    };
                    (j.0 + torque, j.1 + vel[port])
                });
                // println!();
                right_velocity /= drive.right_motors.len() as f64;
                let right_rolling_res = right_velocity.signum() * 
                    if right_velocity.abs() < 1E-5 {
                        right_torque.abs().min(coeff_rolling_res * n_wheel)
                    } else {
                        let ang_mom = inertia_side * right_velocity / wheel_dia;
                        (ang_mom.abs() + right_torque.abs() * dt).min(coeff_rolling_res * n_wheel * dt) / dt
                    };
                right_torque -= right_rolling_res + coeff_visc_frict * right_velocity;

                let left_momentum = 0.007179212477616782 * left_velocity + 0.0039061578348832176 * right_velocity + left_torque * dt;
                let right_momentum = 0.0039061578348832176 * left_velocity + 0.007179212477616782 * right_velocity + right_torque * dt;

                left_velocity = 197.8669892961124 * left_momentum - 107.65800467857663 * right_momentum;
                right_velocity = -107.65800467857663 * left_momentum + 197.8669892961124 * right_momentum;
                // print!("({left_velocity:.2},{right_velocity:.2}),");

                drive.left_motors.iter_mut().for_each(|m| {
                    let port = m.motor.port_number() as usize - 1;
                    pos[port] += vel[port] / (wheel_dia * f64::consts::PI) * 360.0 * dt;
                    vel[port] = left_velocity;
                });

                drive.right_motors.iter_mut().for_each(|m| {
                    let port = m.motor.port_number() as usize - 1;
                    pos[port] += vel[port] / (wheel_dia * f64::consts::PI) * 360.0 * dt;
                    vel[port] = right_velocity;
                    // print!("{:.0}, {:.2}; ", pos[port], vel[port] / (wheel_dia * f64::consts::PI) * 60.0);
                });
                // println!("{:.2} {:.2}", left_velocity / (wheel_dia * f64::consts::PI) * 60.0, right_velocity / (wheel_dia * f64::consts::PI) * 60.0);
                // println!("{:.2} {:.2}", pos[2], pos[7]);
                sleep_until(last_physics_update + Duration::from_millis(1)).await;
            }
        }).detach();

        vexide::prelude::spawn(async move {
            let mut last;
            loop {
                last = Instant::now();
                odom_task.write().await.update().await;
                sleep_until(last + Duration::from_millis(10)).await;
            }
        })
    }
}