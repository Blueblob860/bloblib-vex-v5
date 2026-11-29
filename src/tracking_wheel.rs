use core::f64;

use vexide::{math::Angle, prelude::{AdiEncoder, Motor, RotationSensor}, smart::{PortError, motor::Gearset}};

/// The type of the encoder, useful for handling motors of
/// different gearings in the same list
pub enum EncoderType {
    AdiEncoder,
    BlueMotor,
    GreenMotor,
    RedMotor,
    RotationSensor,
}

/// Wrapper for a device that can return the rotation of an axle it's connected to
pub trait Encoder {
    type Error;

    /// Get the position of the `Encoder`, returned as an [`Angle`]
    fn position(&self) -> Result<Angle, Self::Error>;

    /// Get the type of this `Encoder`, see [`EncoderType`]
    fn encoder_type(&self) -> EncoderType;

    /// Reset the position of this `Encoder` to 0
    fn reset(&mut self) -> Result<(), Self::Error>;
}

impl Encoder for RotationSensor {
    type Error = PortError;

    fn position(&self) -> Result<Angle, Self::Error> {
        self.position()
    }

    fn encoder_type(&self) -> EncoderType {
        EncoderType::RotationSensor
    }

    fn reset(&mut self) -> Result<(), Self::Error> {
        self.reset_position()
    }
}

impl Encoder for Motor {
    type Error = PortError;

    fn position(&self) -> Result<Angle, Self::Error> {
        // #[cfg(target_os="vexos")]
        return self.position();

        // #[cfg(not(target_os="vexos"))]
        // return Ok({
        //     use crate::opcontrol::DRIVE_POS;
        //     use vexide::smart::SmartDevice;
        // 
        //     Angle::from_degrees(DRIVE_POS.lock_blocking()[self.port_number() as usize - 1])
        // });
    }

    fn encoder_type(&self) -> EncoderType {
        if let Ok(gear) = self.gearset() {
            match gear {
                Gearset::Red   => EncoderType::RedMotor,
                Gearset::Green => EncoderType::GreenMotor,
                Gearset::Blue  => EncoderType::BlueMotor,
            }
        } else {
            EncoderType::GreenMotor
        }
    }

    fn reset(&mut self) -> Result<(), Self::Error> {
        // #[cfg(target_os="vexos")]
        return self.reset_position();

        // #[cfg(not(target_os="vexos"))]
        // return {
        //     use crate::opcontrol::DRIVE_POS;
        //     use vexide::smart::SmartDevice;
        // 
        //     DRIVE_POS.lock_blocking()[self.port_number() as usize - 1] = 0.0;
        //     Ok(())
        // };
    }
}

impl<const TICKS: u32> Encoder for AdiEncoder<TICKS> {
    type Error = PortError;

    fn position(&self) -> Result<Angle, Self::Error> {
        self.position()
    }

    fn encoder_type(&self) -> EncoderType {
        EncoderType::AdiEncoder
    }

    fn reset(&mut self) -> Result<(), Self::Error> {
        self.reset_position()
    }
}

impl<T: Encoder<Error = PortError>> Encoder for Vec<T> {
    type Error = PortError;

    fn position(&self) -> Result<Angle, Self::Error> {
        let mut n_encoders: usize = 0;
        let mut total_val = Angle::ZERO;
        // Scale to normalize motors to the same gear ratio, starts at the highest possible cartrige ratio
        let mut scale: usize = 6;
        let mut last_err = None;

        // Loop through all the encoders and add all their positions together
        for encoder in self {
            let val = encoder.position();
            match val {
                Ok(v) => {
                    // Chaining a red/green motor with a blue motor on the same gear train can have different
                    // ranges for rotations on each motor, so we can scale them to roughly be in the same range
                    let enc_scale: usize = match encoder.encoder_type() {
                        EncoderType::RedMotor => 6,
                        EncoderType::GreenMotor => 3,
                        _ => 1
                    };
                    total_val += v * enc_scale as f64;
                    // Make sure that we normalize to the fastest gear ratio on the train, but no faster
                    scale = scale.min(enc_scale);
                    n_encoders += enc_scale;
                }
                Err(e) => {
                    last_err = Some(e);
                }
            };
        };

        // If no encoders reported a value then return the error reported
        if n_encoders == 0 && let Some(err) = last_err {
            return Err(err);
        }

        // Otherwise average together the ones that had a return value
        total_val = total_val * scale as f64 / n_encoders as f64;
        Ok(total_val)
    }

    fn encoder_type(&self) -> EncoderType {
        // Returns the encoder type of the first encoder in the list, since motors are probably in order
        // of cartridge anyway
        if self.is_empty() { EncoderType::BlueMotor } else { self.first().unwrap().encoder_type() }
    }

    fn reset(&mut self) -> Result<(), Self::Error> {
        // Store the last returned error so that we can return it later
        let mut last_err: Option<Self::Error> = None;
        if self.is_empty() { return Ok(()) }
        // Loop through all the encoders, and reset them
        // If there's an error set `last_error`
        for i in 0..(self.len()-1) {
            last_err = match self[i].reset() {
                Ok(_) => last_err,
                Err(e) => Some(e),
            };
        };
        if let Some(err) = last_err {
            Err(err)
        } else {
            Ok(())
        }
    }
}

/// A tracking wheel on the robot, with an associated [`Encoder`], diameter, offset and gear ratio
pub struct TrackingWheel {
    encoder: Box<dyn Encoder<Error = PortError>>,
    pub diameter: f64,
    pub offset: f64,
    pub gear_ratio: f64,
}

impl TrackingWheel {
    /// Create a new `TrackingWheel`
    /// This function will consume the [`Encoder`] associated with it
    pub fn new(encoder: Box<dyn Encoder<Error = PortError>>, diameter: f64, offset: f64, gear_ratio: f64) -> Self {
        Self {
            encoder, diameter, offset, gear_ratio
        }
    }

    /// Reset the internal [`Encoder`]
    /// 
    /// Wrapper for [`Encoder::reset()`]
    pub fn reset(&mut self) -> Result<(), PortError> {
        self.encoder.reset()
    }

    /// Get the distance that the [`Encoder`] has travelled since the last reset
    pub fn get_distance_traveled(&self) -> Result<f64, PortError> {
        Ok(self.encoder.position()?.as_radians() * self.diameter / self.gear_ratio)
    }

    /// Get the offset of this `TrackingWheel`
    pub fn get_offset(&self) -> f64 {
        self.offset
    }

    /// Get the type of the associated [`Encoder`]
    /// 
    /// Wrapper for [`Encoder::encoder_type()`]
    pub fn get_type(&self) -> EncoderType {
        self.encoder.encoder_type()
    }
}