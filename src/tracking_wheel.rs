use core::f64;

use vexide::{math::Angle, prelude::{AdiEncoder, Motor, RotationSensor}, smart::{PortError, motor::Gearset}};

pub enum EncoderType {
    AdiEncoder,
    BlueMotor,
    GreenMotor,
    RedMotor,
    RotationSensor,
}

pub trait Encoder {
    type Error;

    fn position(&self) -> Result<Angle, Self::Error>;
    fn encoder_type(&self) -> EncoderType;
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
        #[cfg(target_os="vexos")]
        return self.position();
        #[cfg(not(target_os="vexos"))]
        return Ok({
            use crate::opcontrol::DRIVE_POS;
            use vexide::smart::SmartDevice;

            Angle::from_degrees(DRIVE_POS.lock_blocking()[self.port_number() as usize - 1])
        });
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
        #[cfg(target_os="vexos")]
        return self.reset_position();
        #[cfg(not(target_os="vexos"))]
        return {
            use crate::opcontrol::DRIVE_POS;
            use vexide::smart::SmartDevice;

            DRIVE_POS.lock_blocking()[self.port_number() as usize - 1] = 0.0;
            Ok(())
        };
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
        let mut scale: usize = 6;
        let mut total_val = Angle::ZERO;
        let mut last_err = None;

        for encoder in self {
            let val = encoder.position();
            match val {
                Ok(v) => {
                    total_val += v;
                    let enc_scale: usize = match encoder.encoder_type() {
                        EncoderType::RedMotor => 6,
                        EncoderType::GreenMotor => 3,
                        _ => 1
                    };
                    scale = scale.min(enc_scale);
                    n_encoders += enc_scale;
                }
                Err(e) => {
                    last_err = Some(e);
                }
            };
        };

        if n_encoders == 0 && let Some(err) = last_err {
            return Err(err);
        }

        total_val = total_val * scale as f64 / n_encoders as f64;
        Ok(total_val)
    }

    fn encoder_type(&self) -> EncoderType {
        if self.is_empty() { EncoderType::GreenMotor } else { self.first().unwrap().encoder_type() }
    }

    fn reset(&mut self) -> Result<(), Self::Error> {
        let mut last_err: Option<Self::Error> = None;
        if self.is_empty() { return Ok(()) }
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

pub struct TrackingWheel {
    encoder: Box<dyn Encoder<Error = PortError>>,
    diameter: f64,
    offset: f64,
    gear_ratio: f64,
}

impl TrackingWheel {
    pub fn new(encoder: Box<dyn Encoder<Error = PortError>>, diameter: f64, offset: f64, gear_ratio: f64) -> Self {
        Self {
            encoder, diameter, offset, gear_ratio
        }
    }

    pub fn reset(&mut self) -> Result<(), PortError> {
        self.encoder.reset()
    }

    pub fn get_distance_traveled(&self) -> Result<f64, PortError> {
        Ok(self.encoder.position()?.as_radians() * self.diameter / self.gear_ratio)
    }

    pub fn get_offset(&self) -> f64 {
        self.offset
    }

    pub fn get_type(&self) -> EncoderType {
        self.encoder.encoder_type()
    }
}