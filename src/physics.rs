//! Cart-pole (inverted pendulum on a cart) physics.
//!
//! State vector: [x, x_dot, theta, theta_dot]
//!   x         cart position (m), positive right
//!   x_dot     cart velocity (m/s)
//!   theta     pole angle from upright (rad), positive when leaning right
//!   theta_dot pole angular velocity (rad/s)
//!
//! Input: F, horizontal force on the cart (N), positive right.
//!
//! Equations of motion (frictionless, pole as uniform rod of length 2*l,
//! standard derivation via Lagrange, same form as Barto/Sutton cart-pole):
//!
//!   theta_ddot = ( g*sin(th) + cos(th) * ( -F - m_p*l*th_dot^2*sin(th) ) / (m_c + m_p) )
//!                / ( l * ( 4/3 - m_p*cos(th)^2 / (m_c + m_p) ) )
//!
//!   x_ddot     = ( F + m_p*l*( th_dot^2*sin(th) - theta_ddot*cos(th) ) ) / (m_c + m_p)
//!
//! Integration: classic 4th-order Runge-Kutta (RK4). RK4 keeps the energy
//! drift small at reasonable step sizes, unlike forward Euler.

/// Physical parameters of the cart-pole.
#[derive(Clone, Copy)]
pub struct CartPole {
    pub m_cart: f64, // cart mass (kg)
    pub m_pole: f64, // pole mass (kg)
    pub l: f64,      // half-length of the pole (m), i.e. pivot to center of mass
    pub g: f64,      // gravity (m/s^2)
}

impl Default for CartPole {
    fn default() -> Self {
        CartPole { m_cart: 1.0, m_pole: 0.1, l: 0.5, g: 9.81 }
    }
}

pub type State = [f64; 4]; // [x, x_dot, theta, theta_dot]

impl CartPole {
    /// Time derivative of the state: dx/dt = f(x, u).
    /// This is the nonlinear model; no small-angle approximation here.
    pub fn dynamics(&self, s: &State, force: f64) -> State {
        let (th, th_dot) = (s[2], s[3]);
        let (sin_th, cos_th) = (th.sin(), th.cos());
        let total_m = self.m_cart + self.m_pole;

        // Angular acceleration (see module docs for the derivation).
        let temp = (-force - self.m_pole * self.l * th_dot * th_dot * sin_th) / total_m;
        let th_ddot = (self.g * sin_th + cos_th * temp)
            / (self.l * (4.0 / 3.0 - self.m_pole * cos_th * cos_th / total_m));

        // Cart acceleration follows from Newton's second law on the cart,
        // with the pole's reaction force substituted in.
        let x_ddot = (force
            + self.m_pole * self.l * (th_dot * th_dot * sin_th - th_ddot * cos_th))
            / total_m;

        [s[1], x_ddot, s[3], th_ddot]
    }

    /// One RK4 step of size dt with the control input held constant
    /// over the step (zero-order hold, which matches a digital controller).
    pub fn step_rk4(&self, s: &State, force: f64, dt: f64) -> State {
        let k1 = self.dynamics(s, force);
        let k2 = self.dynamics(&add(s, &scale(&k1, dt / 2.0)), force);
        let k3 = self.dynamics(&add(s, &scale(&k2, dt / 2.0)), force);
        let k4 = self.dynamics(&add(s, &scale(&k3, dt)), force);
        let mut out = *s;
        for i in 0..4 {
            out[i] += dt / 6.0 * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
        }
        out
    }

    /// Linearize dx/dt = f(x, u) about the upright equilibrium (x = 0, u = 0)
    /// using central finite differences. Returns (A, B) with
    /// dx/dt ~= A x + B u near the equilibrium. Used by LQR.
    pub fn linearize(&self) -> ([[f64; 4]; 4], [f64; 4]) {
        let eps = 1e-6;
        let eq: State = [0.0; 4];
        let mut a = [[0.0; 4]; 4];
        // Column j of A: d f / d x_j, estimated by perturbing state component j.
        for j in 0..4 {
            let mut sp = eq;
            let mut sm = eq;
            sp[j] += eps;
            sm[j] -= eps;
            let fp = self.dynamics(&sp, 0.0);
            let fm = self.dynamics(&sm, 0.0);
            for i in 0..4 {
                a[i][j] = (fp[i] - fm[i]) / (2.0 * eps);
            }
        }
        // B: d f / d u, estimated by perturbing the input.
        let fp = self.dynamics(&eq, eps);
        let fm = self.dynamics(&eq, -eps);
        let mut b = [0.0; 4];
        for i in 0..4 {
            b[i] = (fp[i] - fm[i]) / (2.0 * eps);
        }
        (a, b)
    }
}

fn add(a: &State, b: &State) -> State {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2], a[3] + b[3]]
}

fn scale(a: &State, k: f64) -> State {
    [a[0] * k, a[1] * k, a[2] * k, a[3] * k]
}
