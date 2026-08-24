use std::ops::{Add, Div, Mul, Sub};

/// The robot's pose, analagous to a tuple of (f64, f64, f64)
#[derive(Debug, Default, Clone, Copy, PartialEq, PartialOrd)]
pub struct Pose {
    pub x: f64 = 0.0,
    pub y: f64 = 0.0,
    pub theta: f64 = 0.0,
}

impl From<(f64, f64)> for Pose {
    fn from(value: (f64, f64)) -> Self {
        Self { x: value.0, y: value.1, theta: 0.0 }
    }
}

impl From<(f64, f64, f64)> for Pose {
    fn from(value: (f64, f64, f64)) -> Self {
        Self { x: value.0, y: value.1, theta: value.2 }
    }
}

impl Add for Pose {
    type Output = Pose;

    fn add(self, rhs: Self) -> Self::Output {
        Self::Output {
            x: self.x + rhs.x,
            y: self.y + rhs.y,
            theta: self.theta
        }
    }
}

impl Sub for Pose {
    type Output = Pose;

    fn sub(self, rhs: Self) -> Self::Output {
        Self::Output {
            x: self.x - rhs.x,
            y: self.y - rhs.y,
            theta: self.theta
        }
    }
}

impl Mul for Pose {
    type Output = f64;

    // 2D dot product
    fn mul(self, rhs: Pose) -> Self::Output {
        self.x * rhs.x + self.y * rhs.y
    }
}

impl Mul<f64> for Pose {
    type Output = Pose;

    fn mul(self, rhs: f64) -> Self::Output {
        Self::Output {
            x: self.x * rhs,
            y: self.y * rhs,
            theta: self.theta
        }
    }
}

impl Div<f64> for Pose {
    type Output = Pose;

    fn div(self, rhs: f64) -> Self::Output {
        Self::Output {
            x: self.x / rhs,
            y: self.y / rhs,
            theta: self.theta
        }
    }
}

impl Pose {
    /// Create a new `Pose` from an x, y, and theta value in radians
    pub fn new(x: f64, y: f64, theta: f64) -> Self {
        Self { x, y, theta }
    }

    /// Linearly interpolate between the position of this `Pose` and another
    pub fn lerp(&self, other: Pose, t: f64) -> Pose {
        Pose {
            x: t * (other.x - self.x) + self.x,
            y: t * (other.y - self.y) + self.y,
            theta: self.theta
        }
    }

    /// Get the distance between this `Pose` and another
    pub fn distance(&self, other: Pose) -> f64 {
        (self.x - other.x).hypot(self.y - other.y)
    }

    /// Get the angle from this `Pose` and antoher
    pub fn angle(&self, other: Pose) -> f64 {
        (other.x - self.x).atan2(other.y - self.y)
    }

    /// Rotate this `Pose` by theta radians
    pub fn rotate(&self, theta: f64) -> Pose {
        Pose {
            x: self.x * theta.cos() - self.y * theta.sin(),
            y: self.x * theta.sin() + self.y * theta.cos(),
            theta: self.theta
        }
    }

    /// Get the curvature between this `Pose` and another
    pub fn curvature(&self, other: Pose) -> f64 {
        let side = (self.theta.sin() * (other.x - self.x) - self.theta.cos() * (other.y - self.y)).signum();
        let a = self.theta.tan();
        let c = a * self.x - self.y;
        let x = (-a * other.x + other.y + c) / ((a * a) + 1.0).sqrt();
        let d = self.distance(other).max(1E-6);
        side * ((2.0 * x) / (d * d))
    }
}