use crate::math::point::Point;

/// Cubic Bezier Curve for Motion Profiling
#[derive(Debug, Default, Clone, Copy)]
pub struct Curve {
    pub a: Point,
    pub b: Point,
    pub c: Point,
    pub d: Point,
    t3c: Point,
    t2c: Point,
    t1c: Point,
    pub length: f64 = 0.0
}

static INTEGRAL_SAMPLES_24: [(f64, f64); 24] = [(0.12793819534675216,-0.06405689286260563),(0.12793819534675216,0.06405689286260563),(0.1258374563468283,-0.1911188674736163),(0.1258374563468283,0.1911188674736163),(0.12167047292780339,-0.3150426796961634),(0.12167047292780339,0.3150426796961634),(0.1155056680537256,-0.4337935076260451),(0.1155056680537256,0.4337935076260451),(0.10744427011596563,-0.5454214713888396),(0.10744427011596563,0.5454214713888396),(0.09761865210411388,-0.6480936519369755),(0.09761865210411388,0.6480936519369755),(0.08619016153195327,-0.7401241915785544),(0.08619016153195327,0.7401241915785544),(0.0733464814110803,-0.820001985973903),(0.0733464814110803,0.820001985973903),(0.05929858491543678,-0.8864155270044011),(0.05929858491543678,0.8864155270044011),(0.04427743881741981,-0.9382745520027328),(0.04427743881741981,0.9382745520027328),(0.028531388628933663,-0.9747285559713095),(0.028531388628933663,0.9747285559713095),(0.0123412297999872,-0.9951872199970213),(0.0123412297999872,0.9951872199970213)];
static INTEGRAL_SAMPLES_8: [(f64, f64); 8] = [(0.362683783378362,-0.1834346424956498),(0.362683783378362,0.1834346424956498),(0.3137066458778873,-0.525532409916329),(0.3137066458778873,0.525532409916329),(0.2223810344533745,-0.7966664774136267),(0.2223810344533745,0.7966664774136267),(0.1012285362903763,-0.9602898564975363),(0.1012285362903763,0.9602898564975363)];

impl Curve {
    /// Create a new `Curve` from 4 control points
    /// This function will precompute the polynomial coefficients and length of the bezier
    pub fn new<T: Into<Point>>(a: T, b: T, c: T, d: T) -> Curve {
        let mut out = Curve { a: a.into(), b: b.into(), c: c.into(), d: d.into(), ..Default::default() };
        out.t3c = out.d - 3.0 * out.c + 3.0 * out.b - out.a;
        out.t2c = 3.0 * (out.c - 2.0 * out.b + out.a);
        out.t1c = 3.0 * (out.b - out.a);
        out.recalculate_length();
        out
    }

    /// Calculate the t value to have travelled x arclength along the bezier using 2 iterations of Newton-Raphson
    pub fn tdist(&self, dist: f64) -> f64 {
        let mut t = dist / self.length;
        let mut i = 0_u8;
        while i < 2 {
            t -= (self.arclen(t) - dist) / self.sample_d1(t).len();
            i += 1;
        }
        t
    }

    /// Same as [`Curve::tdist`] but with a variable iteration count
    pub(crate) fn tdist_c(&self, dist: f64, start: f64, iter: u8) -> f64 {
        let mut t = start;
        let mut i = 0_u8;
        while i < iter {
            t -= (self.arclen(t) - dist) / self.sample_d1(t).len();
            i += 1;
        }
        t
    }

    /// Calculate the arclength of this bezier from the 0 point to a certain t value using Legendre-Gauss Integration
    pub fn arclen(&self, t: f64) -> f64 {
        let mut sum = 0.0;
        for (lgqc, lgqt) in INTEGRAL_SAMPLES_8 {
            sum += lgqc * self.sample_d1(0.5 * t * lgqt + 0.5 * t).len()
        }
        sum * 0.5 * t
    }

    /// Sample the position of this bezier at the t value
    pub fn sample(&self, t: f64) -> Point {
        ((self.t3c * t + self.t2c) * t + self.t1c) * t + self.a
    }

    /// Sample the velocity of this bezier at the t value
    pub fn sample_d1(&self, t: f64) -> Point {
        (3.0 * self.t3c * t + 2.0 * self.t2c) * t + self.t1c
    }

    /// Sample the accelration of this bezier at the t value
    pub fn sample_d2(&self, t: f64) -> Point {
        6.0 * self.t3c * t + 2.0 * self.t2c
    }

    /// Sample the curvature of this bezier at the t value
    pub fn sample_curvature(&self, t: f64) -> f64 {
        let d1 = self.sample_d1(t);
        let d2 = self.sample_d2(t);
        let d1_sd = d1 * d1;
        (d1.x * d2.y - d2.x * d1.y) / (d1_sd * d1_sd * d1_sd).sqrt().max(1E-6)
    }

    /// Recalculate the total length of the bezier using Legendre-Gauss Integration
    pub fn recalculate_length(&mut self) {
        let mut sum = 0.0;
        for (c, t) in INTEGRAL_SAMPLES_24 {
            sum += c * self.sample_d1(0.5 * t + 0.5).len();
        }
        self.length = sum * 0.5;
    }
}