//! Textbook PID controller acting on the pole angle.
//!
//! u(t) = Kp*e(t) + Ki * integral(e) + Kd * de/dt,   e(t) = theta(t) - 0
//!
//! Sign convention: theta > 0 means the pole leans right, and pushing the
//! cart right (F > 0) catches it. So positive gains stabilize directly and
//! no sign flip is needed.
//!
//! Note the limitation on purpose: this PID only sees the pole angle, so it
//! stabilizes theta but lets the cart drift. That is exactly the gap LQR
//! closes by penalizing the full state (see README).

pub struct Pid {
    pub kp: f64,
    pub ki: f64,
    pub kd: f64,
    integral: f64,
    prev_error: Option<f64>,
}

impl Pid {
    pub fn new(kp: f64, ki: f64, kd: f64) -> Self {
        Pid { kp, ki, kd, integral: 0.0, prev_error: None }
    }

    /// Compute the control force for the current angle error. dt is the
    /// controller period; the integral uses rectangle rule, the derivative
    /// a backward difference (standard discrete PID).
    pub fn control(&mut self, error: f64, dt: f64) -> f64 {
        self.integral += error * dt;
        let derivative = match self.prev_error {
            Some(prev) => (error - prev) / dt,
            None => 0.0, // first sample: no history yet
        };
        self.prev_error = Some(error);
        self.kp * error + self.ki * self.integral + self.kd * derivative
    }
}
