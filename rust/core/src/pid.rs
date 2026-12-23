//! PID controller and numeric helpers, ported from `mfs_pilot/ctrl/pid.py`.

pub fn clamp(x: f64, lo: f64, hi: f64) -> f64 {
    let (lo, hi) = if lo > hi { (hi, lo) } else { (lo, hi) };
    x.max(lo).min(hi)
}

/// Move `prev` toward `target` by at most `max_rate * dt`.
pub fn slew(prev: f64, target: f64, max_rate: f64, dt: f64) -> f64 {
    let step = max_rate.abs() * dt.max(0.0);
    prev + (target - prev).max(-step).min(step)
}

/// Piecewise-linear interpolation, clamped at both ends. `table` is ascending in x.
pub fn lerp_table(x: f64, table: &[(f64, f64)]) -> Option<f64> {
    let (first, last) = (table.first()?, table.last()?);
    if x <= first.0 {
        return Some(first.1);
    }
    for w in table.windows(2) {
        let ((x0, y0), (x1, y1)) = (w[0], w[1]);
        if x <= x1 {
            return Some(if x1 == x0 { y1 } else { y0 + (y1 - y0) * (x - x0) / (x1 - x0) });
        }
    }
    Some(last.1)
}

pub struct Pid {
    pub kp: f64,
    pub ki: f64,
    pub kd: f64,
    out_min: f64,
    out_max: f64,
    i_limit: f64,
    i: f64,
    prev_meas: Option<f64>,
    prev_err: Option<f64>,
    pub last_output: f64,
    pub last_error: f64,
}

impl Pid {
    pub fn new(kp: f64, ki: f64, kd: f64, out_min: f64, out_max: f64) -> Self {
        let i_limit = out_min.abs().max(out_max.abs());
        Pid { kp, ki, kd, out_min, out_max, i_limit, i: 0.0, prev_meas: None, prev_err: None, last_output: 0.0, last_error: 0.0 }
    }

    /// Bound the integral contribution (Python's `i_limit` argument).
    pub fn with_i_limit(mut self, i_limit: f64) -> Self {
        self.i_limit = i_limit;
        self
    }

    /// The integral contribution (already multiplied by ki).
    pub fn integral(&self) -> f64 {
        self.i
    }

    /// Clear state; `integral` pre-loads the integral contribution (bumpless transfer).
    pub fn reset(&mut self, integral: f64) {
        self.i = clamp(integral, -self.i_limit, self.i_limit);
        self.prev_meas = None;
        self.prev_err = None;
        self.last_output = 0.0;
        self.last_error = 0.0;
    }

    /// Derivative on the measurement, so a setpoint step never kicks the output.
    pub fn update(&mut self, setpoint: f64, measurement: f64, dt: f64) -> f64 {
        if !(dt > 0.0) || !dt.is_finite() {
            return self.last_output;
        }
        let rate = self.prev_meas.map(|p| -(measurement - p) / dt);
        self.prev_meas = Some(measurement);
        self.step(setpoint - measurement, dt, rate)
    }

    pub fn update_error(&mut self, error: f64, dt: f64, rate: Option<f64>) -> f64 {
        if !(dt > 0.0) || !dt.is_finite() {
            return self.last_output;
        }
        let rate = rate.or_else(|| self.prev_err.map(|p| (error - p) / dt));
        self.prev_err = Some(error);
        self.step(error, dt, rate)
    }

    fn step(&mut self, err: f64, dt: f64, rate: Option<f64>) -> f64 {
        let p = self.kp * err;
        let d = rate.map_or(0.0, |r| self.kd * r);
        let unsat = p + self.i + d;
        if !((unsat >= self.out_max && err > 0.0) || (unsat <= self.out_min && err < 0.0)) {
            self.i = clamp(self.i + self.ki * err * dt, -self.i_limit, self.i_limit);
        }
        let out = clamp(p + self.i + d, self.out_min, self.out_max);
        self.last_output = out;
        self.last_error = err;
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn holds_limits_and_interpolates() {
        let mut pid = Pid::new(1.0, 1.0, 0.0, -1.0, 1.0);
        for _ in 0..100 {
            assert!(pid.update(10.0, 0.0, 0.1) <= 1.0);
        }
        assert!(pid.update(0.0, 0.5, 0.1) < 1.0); // no wind-up
        assert_eq!(slew(0.0, 1.0, 2.0, 0.1), 0.2);
        assert_eq!(lerp_table(5.0, &[(0.0, 0.0), (10.0, 1.0)]), Some(0.5));
    }
}
