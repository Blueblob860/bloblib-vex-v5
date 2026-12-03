#![feature(default_field_values)]

use std::time::{Duration};

use bloblib::{mp::ramsete::RamseteParams, prelude::*};

struct Robot {
    chassis: Chassis,
    display: Display
}

impl Compete for Robot {
    async fn autonomous(&mut self) {
        println!("Autonomous!");

        let mut profile = TrapMotionProfile::new(vec![
            Curve::new((0.0, 0.0), (0.0, 12.0), (12.0, 0.0), (12.0, 12.0)),
            Curve::new((12.0, 12.0), (12.0, 18.0), (18.0, 18.0), (18.0, 12.0)),
        ], 49.7387108135, 74.6080662203, 49.7387108135);
        profile.build_cache_async(10.625, 0.5 * 6.5).await;
        self.chassis.ramsete_follow(profile, 14000.0, RamseteParams { .. }).await;
        // self.chassis.tank(1.0/12.0, 1.0/12.0, true).await;
        // self.chassis.drivetrain.write().await.left_motors.iter_mut().for_each(|m| { let _ = m.move_velocity(600.0); });
        // self.chassis.drivetrain.write().await.right_motors.iter_mut().for_each(|m| { let _ = m.move_velocity(600.0); });
        // sleep(Duration::from_millis(1000)).await;
        //let mut timer = Instant::now();
        //self.chassis.move_to_pose(12.0, 12.0, 0.0, 5000.0, MoveToPoseParams { asyn: false, .. }).await;
        //self.chassis.wait_until_distance(5.0).await;
        //self.chassis.pause_motion().await;
        //sleep(Duration::from_millis(500)).await;
        //self.chassis.unpause_motion().await;
        //self.chassis.wait_until_done().await;
        // println!("{:?}", self.chassis.get_pose(false, false, false).await);
        // println!("Done!");
        //self.chassis.move_to_pose(0.0, 0.0, 0.0, 5000.0, MoveToPoseParams { forwards: false, .. }).await;
        // println!("Move to Pose roundtrip completed in {}s", timer.elapsed().as_secs_f64());
        
        //sleep(Duration::from_secs(3)).await;
        
        //timer = Instant::now();
        // self.chassis.move_to_point(12.0, 12.0, 1000.0, MoveToPointParams { asyn: false, .. }).await;
        //self.chassis.move_to_point(0.0, 0.0, 5000.0, MoveToPointParams { local: true, forwards: false, .. }).await;
        // println!("Move to Point roundtrip completed in {}s", timer.elapsed().as_secs_f64());
        
        //sleep(Duration::from_secs(3)).await;
        
        //timer = Instant::now();
        // self.chassis.turn_to_heading(90.0, 5000.0, TurnToHeadingParams { .. }).await;
        //self.chassis.turn_to_heading(0.0, 5000.0, TurnToHeadingParams { .. }).await;
        //println!("Turn to Heading roundtrip completed in {}s", timer.elapsed().as_secs_f64());

        //sleep(Duration::from_secs(3)).await;

        //timer = Instant::now();
        //self.chassis.turn_to_point(0.0, 10.0, 5000.0, TurnToPointParams { .. }).await;
        //self.chassis.turn_to_point(0.0, 0.0, 5000.0, TurnToPointParams { .. }).await;
        //println!("Turn to Point roundtrip completed in {}s", timer.elapsed().as_secs_f64());
    }

    async fn driver(&mut self) {
        println!("Driver!");
        self.display.set_render_mode(vexide::display::RenderMode::DoubleBuffered);
        loop {
            let controller_state = self.chassis.controller.write().await.state();
            if controller_state.is_err() {
                sleep(Duration::from_millis(25)).await;
                continue;
            }
            let controller_state = controller_state.unwrap();
            let left_y = controller_state.left_stick.y();
            let right_x = controller_state.right_stick.x();
            self.chassis.arcade(left_y, right_x, false, 0.5).await;
            sleep(Controller::UPDATE_INTERVAL).await;
        }
    }

    async fn disabled(&mut self) {
        self.chassis.cancel_all_motions().await;
    }
}

#[vexide::main]
async fn main(peripherals: Peripherals) {
    let motor_pid = PidBuilder { kp: 0.0855354524389, ki: 4.13478752702, .. };
    // Drivetrain struct
    let drive = Drivetrain::new(
        // Left Side Motors
        vec![
            Motor::new_filtered(peripherals.port_4, Gearset::Blue, Direction::Forward, motor_pid.into(), FilterType::EmaFilter(EmaFilter::default())),
            Motor::new_filtered(peripherals.port_3, Gearset::Blue, Direction::Reverse, motor_pid.into(), FilterType::EmaFilter(EmaFilter::default())),
            Motor::new_filtered(peripherals.port_11, Gearset::Blue, Direction::Reverse, motor_pid.into(), FilterType::EmaFilter(EmaFilter::default()))
        ],
        // Right Side Motors
        vec![
            Motor::new_filtered(peripherals.port_8, Gearset::Blue, Direction::Forward, motor_pid.into(), FilterType::EmaFilter(EmaFilter::default())),
            Motor::new_filtered(peripherals.port_9, Gearset::Blue, Direction::Forward, motor_pid.into(), FilterType::EmaFilter(EmaFilter::default())),
            Motor::new_filtered(peripherals.port_20, Gearset::Blue, Direction::Reverse, motor_pid.into(), FilterType::EmaFilter(EmaFilter::default()))
        ],
        10.625, // Track Width
        3.25, // Wheel Size
        36.0/48.0, // Gear Ratio (600 -> 360)
        1.0 // Horizontal Drift, 8.0 for tractions, 2.0 for omnis
    );
    
    // Odom Sensors, no tracking wheels yet :(
    let sensors = Sensors {
        imu: Some(InertialSensor::new(peripherals.port_18)), // Inertial Sensor
        ..Default::default()
    };

    // Main Chassis object, start it off with drivetrain, sensors and controller from earlier
    let mut chassis = Chassis::new(drive, sensors, peripherals.primary_controller);
    
    // Set linear PID
    chassis.linear = PidBuilder { kp: 10.0, kd: 3.0, slew: 1.0, .. }.into();
    // Set angular PID constants
    chassis.angular = PidBuilder { kp: 2.0, kd: 10.0, slew: 1.0, .. }.into();

    let mut robot = Robot { chassis, display: peripherals.display };

    // Calibrate the drive and spawn the odom loop, then start the competition loop
    let _odom_loop = spawn(robot.chassis.calibrate(true).await);
    //robot.compete().await;
    robot.autonomous().await;
}
