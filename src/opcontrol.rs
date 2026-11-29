#[cfg(not(target_os="vexos"))]
use vexide::sync::Mutex;

use crate::chassis::Chassis;

// Used to be for testing purposes, working on a simulator using RoboScope
// and vex-sdk-desktop to replace this and add proper physics support
// #[cfg(not(target_os="vexos"))]
// pub(crate) static DRIVE_POS: Mutex<[f64; 21]> = Mutex::new([0.0; 21]);
// #[cfg(not(target_os="vexos"))]
// pub(crate) static DRIVE_VEL: Mutex<[f64; 21]> = Mutex::new([0.0; 21]);
// #[cfg(not(target_os="vexos"))]
// pub(crate) static DRIVE_VOLTS: Mutex<[f64; 21]> = Mutex::new([0.0; 21]);

impl Chassis {
    //#[cfg(target_os="vexos")]
    /// Tank drive control, sends a voltage to the left and right sides of the drivetrain
    /// Can optionally curve the input based on a predefined curve in the [`Chassis`]
    pub async fn tank(&mut self, left: f64, right: f64, disable_drive_curve: bool) {
        if disable_drive_curve {
            self.drivetrain.write().await.left_motors.iter_mut().for_each(|m| { let _ = m.set_voltage(left * m.max_voltage()); });
            self.drivetrain.write().await.right_motors.iter_mut().for_each(|m| { let _ = m.set_voltage(right * m.max_voltage()); });
        } else {
            self.drivetrain.write().await.left_motors.iter_mut().for_each(|m| { let _ = m.set_voltage(self.throttle.curve(left * m.max_voltage())); });
            self.drivetrain.write().await.right_motors.iter_mut().for_each(|m| { let _ = m.set_voltage(self.throttle.curve(right * m.max_voltage())); });
        }
    }

    // #[cfg(not(target_os="vexos"))]
    // #[cfg(not(feature = "vel_filtering"))]
    // pub async fn tank(&mut self, left: f64, right: f64, disable_drive_curve: bool) {
    //     use vexide::smart::SmartDevice;
    //     let mut volts = DRIVE_VOLTS.lock().await;
    //     if disable_drive_curve {
    //         self.drivetrain.write().await.left_motors.iter_mut().for_each(|m| { volts[m.port_number() as usize - 1] = left * m.max_voltage(); });
    //         self.drivetrain.write().await.right_motors.iter_mut().for_each(|m| { volts[m.port_number() as usize - 1] = right * m.max_voltage(); });
    //     } else {
    //         self.drivetrain.write().await.left_motors.iter_mut().for_each(|m| { volts[m.port_number() as usize - 1] = self.throttle.curve(left) * m.max_voltage(); });
    //         self.drivetrain.write().await.right_motors.iter_mut().for_each(|m| { volts[m.port_number() as usize - 1] = self.throttle.curve(right) * m.max_voltage(); });
    //     }
    // }

    /// Arcade control, takes a target voltage for linear motion, one for anglular motion and combines them together
    /// When the resulting voltages add up to >100% max voltage, they are desaturated to fit the range, with
    /// desaturation_bias controlling which voltage gets priority (0.5 default)
    /// The input voltages are scaled by the throttle and steer curves in [`Chassis`] and can optionally be disabled
    pub async fn arcade(&mut self, throttle: f64, turn: f64, disable_drive_curve: bool, desaturation_bias: f64) {
        let mut throttle = if disable_drive_curve { throttle } else { self.throttle.curve(throttle) };
        let mut turn = if disable_drive_curve { turn } else { self.steer.curve(turn) };

        if throttle.abs() + turn.abs() > 1.0 {
            let old_throttle = throttle;
            let old_turn = turn;
            throttle = 1.0 - desaturation_bias * old_throttle.abs();
            turn = 1.0 - (1.0 - desaturation_bias) * old_turn.abs();
        }

        let left_power = throttle + turn;
        let right_power = throttle - turn;
        self.tank(left_power, right_power, true).await;
    }

    // ill be real idk how this works this is ported from LemLib for compatibility purposes
    pub async fn curvature(&mut self, throttle: f64, turn: f64, disable_drive_curve: bool) {
        if throttle == 0.0 {
            self.arcade(throttle, turn, disable_drive_curve, 0.5).await;
            return;
        }

        let throttle = if disable_drive_curve { throttle } else { self.throttle.curve(throttle) };
        let turn = if disable_drive_curve { turn } else { self.throttle.curve(turn) };

        let mut left_power = throttle + throttle.abs() * turn;
        let mut right_power = throttle - throttle.abs() * turn;
        let max = left_power.abs().max(right_power.abs());
        if max > 1.0 {
            left_power /= max;
            right_power /= max;
        }

        self.tank(left_power, right_power, true).await;
    }
}