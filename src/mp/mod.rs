pub mod ramsete;

use std::time::Duration;

use crate::math::{curve::Curve, point::Point};

/// A standard trapezoidal motion profile, accounts for if the robot 
/// cannot accelerate to the max velocity in time for deceleration
/// 
/// This also holds a readable cache of the motion profile
#[derive(Debug, Default)]
pub struct TrapMotionProfile {
    pub max_accel: f64 = 0.1,
    pub max_vel: f64 = 1.0,
    pub max_decel: f64 = 0.1,
    pub sample_dist: f64 = 0.025,
    pub curves: Vec<Curve>,
    curve_len: f64,
    actual_max_vel: f64 = 0.0,
    daccel: f64 = 0.0,
    dcoast: f64 = 0.0,
    ddecel: f64 = 0.0,
    pub cache: Vec<(f64, Point, f64, (f64, f64, f64))> = vec![],
    last_sample: usize = 0
}

impl TrapMotionProfile {
    /// Creates a new Trapezoidal Motion Profile, taking in the maximum accel, decel, and velocity
    /// 
    /// Requires a curve to calculate the distance for accel, decel and coasting, along with the sample distance
    /// and actual maximum velocity
    pub fn new(curves: Vec<Curve>, max_accel: f64, max_vel: f64, max_decel: f64) -> Self {
        let mut out = Self { max_accel, max_vel, max_decel, curves, ..Default::default() };
        out.apply_to_curves();
        out
    }

    /// Applies the held curve to the motion profile
    pub(crate) fn apply_to_curves(&mut self) {
        self.curve_len = self.curves.iter().map(|c| c.length).sum();
        self.actual_max_vel = self.max_vel
            .min(((2.0*self.max_accel*self.max_decel*self.curve_len) / (self.max_accel+self.max_decel)).sqrt());
        self.sample_dist = self.sample_dist.min(self.curve_len / 250.0);
        let mv2 = self.actual_max_vel * self.actual_max_vel;
        self.daccel = mv2 / (2.0 * self.max_accel);
        self.ddecel = mv2 / (2.0 * self.max_decel);
        self.dcoast = self.curve_len - self.daccel - self.ddecel;
    }

    /// Gets the velocity specified by the trapezoidal motion profile without any constraints
    pub fn get_raw_max_vel(&self, dist: f64) -> f64 {
        if dist < 0.0 || dist > self.curve_len {
            0.0
        } else if dist < self.daccel {
            (2.0 * dist * self.max_accel).sqrt()
        } else if dist < self.daccel + self.dcoast {
            self.actual_max_vel
        } else {
            (2.0 * (self.curve_len - dist) * self.max_decel).sqrt()
        }
    }

    /// Gets the constrained linear and angular velocity of the trapezoidal motion profile
    /// 
    /// Constrained by the maximum linear velocity while turning and the maximum speed while turning
    /// 
    /// Takes both a distance and t value to reduce redundant computation
    pub fn get_max_vels(&self, dist: f64, t: f64, track_width: f64, horizontal_drift: f64) -> (f64, f64, f64) {
        let max_vel = self.get_raw_max_vel(dist);
        let curvature = self.curves[(t.floor() as usize).min(self.curves.len() - 1)].sample_curvature(t.rem_euclid(1.0));
        let cv_abs = curvature.abs();
        let linear = ((2.0 * max_vel) / (2.0 + track_width * cv_abs).max(1E-6))
            .min((9.81 * horizontal_drift / cv_abs.max(1E-6)).sqrt());
        let angular = curvature * linear;
        // print!("({dist:.3},{angular:.3}),");
        (linear, angular, curvature)
    }

    fn sample(&self, dist: f64, prev_time: f64) -> f64 {
        if dist > self.curve_len { self.curves.len() as f64 }
        else if dist < 0.0 { 0.0 }
        else {
            let mut len = 0.0;
            for (i, c) in self.curves.iter().enumerate() {
                if len + c.length > dist {
                    return c.tdist_c(dist - len, prev_time.rem_euclid(1.0), 1) + i as f64;
                }
                len += c.length;
            }
            self.curves.len() as f64
        }
    }

    /// Builds a time-parameterized cache of this motion profile based on a track width and horizontal drift
    /// 
    /// WARNING: THIS FUNCTION IS BLOCKING, AND WILL BE A PAIN IF IT DOESN'T FINISH QUICKLY
    pub fn build_cache(&mut self, track_width: f64, horizontal_drift: f64) {
        let mut time = 0.0;
        let mut dist = 0.0;
        let mut last_vel = self.get_max_vels(dist, 0.0, track_width, horizontal_drift);
        let mut d1 = self.curves[0].sample_d1(0.0);
        let mut prev_t = 0.0;
        self.cache.push((time, self.curves[0].a, d1.x.atan2(d1.y), last_vel));
        while dist < self.curve_len {
            let sample_dist = self.sample_dist.min(self.curve_len - dist);
            dist += sample_dist;
            prev_t = self.sample(dist, prev_t);
            let vel = self.get_max_vels(dist, prev_t, track_width, horizontal_drift);
            time += sample_dist / (0.5 * (vel.0 + last_vel.0)).max(1E-6);
            last_vel = vel;
            d1 = self.curves[(prev_t.floor() as usize).min(self.curves.len() - 1)].sample_d1(prev_t.rem_euclid(1.0));
            self.cache.push((time, self.curves[(prev_t.floor() as usize).min(self.curves.len() - 1)].sample(prev_t.rem_euclid(1.0)), d1.x.atan2(d1.y), vel));
        }
    }

    /// Builds a time-parameterized cache of this motion profile based on a track width and horizontal drift
    /// 
    /// This function is async, and is meant to be run during the motion's initialization
    /// in the motion queue or during the auto's intialization before any motions
    pub async fn build_cache_async(&mut self, track_width: f64, horizontal_drift: f64) {
        let mut time = 0.0;
        let mut dist = 0.0;
        let mut last_vel = self.get_max_vels(dist, 0.0, track_width, horizontal_drift);
        let mut d1 = self.curves[0].sample_d1(0.0);
        let mut prev_t = 0.0;
        self.cache.push((time, self.curves[0].a, d1.x.atan2(d1.y), last_vel));
        while dist < self.curve_len {
            let sample_dist = self.sample_dist.min(self.curve_len - dist);
            dist += sample_dist;
            let new_t = self.sample(dist, prev_t);
            let new_t_floor = new_t.floor();
            if new_t_floor > prev_t.floor() { vexide::prelude::sleep(Duration::from_millis(0)).await; }
            prev_t = new_t;
            let vel = self.get_max_vels(dist, prev_t, track_width, horizontal_drift);
            time += sample_dist / (0.5 * (vel.0 + last_vel.0)).max(1E-6);
            last_vel = vel;
            let curve_ind = (new_t_floor as usize).min(self.curves.len() - 1);
            d1 = self.curves[curve_ind].sample_d1(prev_t - new_t_floor);
            self.cache.push((time, self.curves[curve_ind].sample(prev_t - new_t_floor), d1.x.atan2(d1.y), vel));
            // print!("{time:.3},{:.3},{:.3},{:.3},{:.3},{:.3},",self.curves[curve_ind].sample(prev_t - new_t_floor).x, self.curves[curve_ind].sample(prev_t - new_t_floor).y,d1.x.atan2(d1.y),vel.0,vel.1);
        }
    }

    /// Sample the cache at a specified time in seconds
    /// 
    /// If the time is out of bounds then this will return None
    /// 
    /// Output is of the format Pos, Heading, Linear Vel, Angular Vel
    pub fn sample_cache(&mut self, t: f64) -> Option<(Point, f64, f64, f64, f64)> {
        if t >= self.cache.last()?.0 || t < 0.0 { return None; }
        let mut sample_pos = self.last_sample;
        while self.cache[sample_pos + 1].0 < t { sample_pos += 1; }
        let cache_lower = self.cache[sample_pos];
        let cache_upper = self.cache[sample_pos + 1];
        let sample_t = (t - cache_lower.0) / (cache_lower.0 - cache_upper.0);
        let sample_pos = cache_lower.1 + sample_t * (cache_upper.1 - cache_lower.1);
        let sample_heading = cache_lower.2 + sample_t * (cache_upper.2 - cache_lower.2);
        let sample_linear = cache_lower.3.0 + sample_t * (cache_upper.3.0 - cache_lower.3.0);
        let sample_angular = cache_lower.3.1 + sample_t * (cache_upper.3.1 - cache_lower.3.1);
        let sample_curvature = cache_lower.3.2 + sample_t * (cache_upper.3.2 - cache_lower.3.2);
        Some((sample_pos, sample_heading, sample_linear, sample_angular, sample_curvature))
    }
}

// #[vexide::test]
// async fn cache_bench(_peripherals: vexide::prelude::Peripherals) {
//     let mut curve_init_time = 0.0;
//     let mut profile_init_time = 0.0;
//     let mut cache_build_time = 0.0;
//     let mut start: std::time::Instant;
//     let mut time: std::time::Duration;
//     for _ in 0..100 {
//         start = std::time::Instant::now();
//         let curve = Curve::new((0.0, 0.0), (0.0, 128.0), (128.0, 128.0), (128.0, 0.0));
//         time = start.elapsed();
//         curve_init_time += time.as_secs_f64() * 1000.0;
//         start = std::time::Instant::now();
//         let mut profile = TrapMotionProfile::new(vec![curve], 0.05, 1.0, 0.05);
//         time = start.elapsed();
//         profile_init_time += time.as_secs_f64() * 1000.0;
//         start = std::time::Instant::now();
//         profile.build_cache_async(10.6, 2.0).await;
//         time = start.elapsed();
//         cache_build_time += time.as_secs_f64() * 1000.0;
//     }
//     println!("curve: {}, profile: {}, cache: {}", curve_init_time / 100.0, profile_init_time / 100.0, cache_build_time / 100.0);
//     println!("total: {}", curve_init_time+profile_init_time+cache_build_time);
//     assert!(curve_init_time+profile_init_time+cache_build_time < 4000.0);
// }

// #[vexide::test]
// async fn test_cache_out(_peripherals: vexide::prelude::Peripherals) {
//     let curve = Curve::new((0.0, 0.0), (0.0, 12.0), (12.0, 0.0), (12.0, 12.0));
//     let mut profile = TrapMotionProfile::new(curve, 1.0, 2.75, 0.3);
//     profile.build_cache(10.6, 2.0);
//     print!("\\left[");
//     for i in profile.cache {
//         print!("({:.3},{:.3}),", i.0, i.3.1);
//     }
//     println!("\\right]");
// }