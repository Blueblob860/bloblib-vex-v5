# Bloblib

Hello there! Bloblib is an open source motion control library for the Vex V5 platform, written in Rust with Vexide. Bloblib aims to be a Rust library similar in structure and usage to the PROS library [LemLib](https://github.com/LemLib/LemLib/), but with extra features and some QOL changes.

> [!Warning]
> Bloblib was created as a for fun project, with little to no testing, so expect a lot of bugs
> Proceed with caution before committing to using Bloblib please, and expect to have to
> make some major changes if you update to certain commits (I'll try and label them), thanks :D

## Features
Note that this feature list is currently unfinished and also incomplete please

- [x] Pid Control
- [x] Odometry (Tracking wheels optional)
- [x] Turn/Swing to Face Heading
- [x] Turn/Swing to Face Point
- [x] Boomerang Move to Pose
- [ ] Path Following via Stanley
- [x] All Driver Control Functions from Lemlib
- [ ] Support for Motion Profiling via RAMSETE

## Getting Started
First off, if you don't already have [Rust](rust-lang.org) and [vexide](vexide.dev) setup, start off with the [vexide getting started guide](vexide.dev/docs)

After getting Rust and vexide setup (I will assume that you read the vexide docs up to section 3), lets add Bloblib to the project. The following command will add the latest version of Bloblib to your project:
```bash
cargo add --git "https://github.com/Blueblob860/bloblib-vex-v5.git"
```
> [!Important]
> Since this dependency is based on the master branch, its a good idea to pin it to a certain commit in case someone else builds it on their device or you need to refresh dependencies  
> You can do this by appending `--rev <commit-hash>` to the end of the command, replacing `<commit-hash>` with the commit you are using

Now that Bloblib has been added to our project, we can set up a chassis. Lets start off with the drivetrain. First, off create the motors as a vector of our left and right side motors:
```rust
use bloblib::prelude::*;

async fn main(peripherals: Peripherals) {
    let left_motors: Vec<Motor> = vec![
        FilteredMotor::new(peripherals.port_1, Gearset::Blue, Direction::Forward)
        FilteredMotor::new(peripherals.port_2, Gearset::Blue, Direction::Forward)
        FilteredMotor::new(peripherals.port_3, Gearset::Blue, Direction::Forward)
    ];
    let right_motors: Vec<Motor> = vec![
        FilteredMotor::new(peripherals.port_4, Gearset::Blue, Direction::Reverse)
        FilteredMotor::new(peripherals.port_5, Gearset::Blue, Direction::Reverse)
        FilteredMotor::new(peripherals.port_6, Gearset::Blue, Direction::Reverse)
    ];
}
```
Now we can create our Drivetrain like so:
```rust
let drivetrain: Drivetrain = Drivetrain::new(
    left_motors, right_motors, // Our left and right drive motors
    10.6, // Track Width, or the distance between the middle of our left and right wheels
    2.75, // The diameter of our wheels
    36.0/45.0, // Gear ratio from the motors to the wheels
    2.0 // Horizontal drift
);
```

Here, we can define the sensors we are using for odometry:

```rust
let sensors: Sensors = Sensors {
    imu: Some(InertialSensor::new(peripherals.port_7)),
    ..Default::default()
};
```

> [!Tip]
> Enabling the `default-field-values` feature allows you to omit the `Default::default()` at the end and makes the code look a little nicer

If you have any dedicated tracking wheels, in this struct would be the place to put them, tracking wheels are defined using an `Encoder`, a wheel diameter, offset from the center of rotation, and gear ratio like this:
```rust
let mut rotation_sensor = RotationSensor::new(peripherals.port_8, Direction::Forwards);
// Rotation Sensors have a default poll rate of 20ms for some reason, so this makes sure we always have the most recent information
rotation_sensor.set_data_interval(Duration::from_millis(RotationSensor::MIN_DATA_INTERVAL));
TrackingWheel::new(Box::new(rotation_sensor), 2.0, 0.0, 1.0 /* 1.0 is just no gear ratio */);
```

Finally, we can create the chassis (PIDs come after this don't worry):

```rust
let mut chassis: Chassis = Chassis::new(
    drivetrain,
    sensors,
    controller // Bloblib uses the controller for showing IMU calibration metrics
);
```

After we've created our chassis, we can create our PIDs using `PidBuilder`, once again using `..Default::default()` to make our lives a little easier:

```rust
chassis.linear = PidBuilder {
    kp: 4.0, ki: 0.0, kd: 20.0
    ..Default::default()
}.into();
chassis.angular = PidBuilder {
    kp: 4.0, ki: 0.0, kd: 20.0
    ..Default::default()
}.into();
```

Now that we have our configured chassis we can finally run the odometry loop (make sure to put the chassis in your robot struct!) To start the odom loop and calibrate our imu we can do the following:
```rust
let _odom_loop = chassis.calibrate(true).await;
```
The return value from the function is the task handle from the odom loop so that it doesn't prematurely drop or if you need to use it. Final thing for setup, don't forget to start the competition loop:
```rust
robot.compete().await;
```
Now in `fn driver` we can set up our driver control code, starting with our main loop, which will run our code every 25ms (the controller update interval):

```rust
loop {
    // We passed our controller to the chassis to get debug info, so we can retrieve it again from there
    let controller = self.chassis.controller.write().await;

    // Rest of our update loop here

    // Wait until the controller has updated
    sleep(Controller::UPDATE_INTERVAL).await;
}
```

Now, to use something like tank drive, we can get the controller joystick positions and tell the chassis to run the drive like this:
```rust
let controller_state = controller_state.unwrap();
let left_y = controller_state.left_stick.y();
let right_y = controller_state.right_stick.y();

self.chassis.tank(left_y, right_y, false).await;
```

That `false` in `chassis.tank` tells the chassis to use our defined drive curves, or the defaults since we haven't set any. If we want custom curves, we can set them back in `fn main` after we set our pids like this:
```rust
chassis.throttle = ControllerCurve::new(/* Your settings here */);
chassis.steer = ControllerCurve::new(/* Your settings here */);
```

This (hopefully) should've covered everything you need to get started with Bloblib. If you feel this section should've been expanded or you need help with something, feel free to make an issue here on GitHub, or ping me on discord