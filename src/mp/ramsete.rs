use crate::math::point::Point;

pub fn ramsete(b: f64, zeta: f64, linear: f64, angular: f64, err_xy: Point, err_theta: f64) -> (f64, f64) {
    let k = 2.0 * zeta * (angular * angular + b * linear * linear).sqrt();
    let adj_linear = linear * err_theta.cos() + k * err_xy.y;
    let adj_angular = angular + k * err_theta + if err_theta.abs() >= 1E-6 { -b * linear.sin() * err_xy.x / err_theta } else { 0.0 };
    (adj_linear, adj_angular)
}