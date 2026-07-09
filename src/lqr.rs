//! Discrete-time LQR for the linearized cart-pole.
//!
//! Pipeline:
//!   1. Linearize the nonlinear dynamics about upright: dx/dt = A x + B u.
//!   2. Discretize with the controller period dt (forward Euler is fine for
//!      small dt): Ad = I + A*dt, Bd = B*dt.
//!   3. Solve the discrete algebraic Riccati equation (DARE) by fixed-point
//!      iteration, which is just value iteration on the LQR cost:
//!
//!        P <- Q + Ad' P Ad - Ad' P Bd (R + Bd' P Bd)^-1 Bd' P Ad
//!
//!      Iterate until P stops changing. Because there is a single input,
//!      (R + Bd' P Bd) is a scalar, so no matrix inversion is needed.
//!   4. The optimal gain is K = (R + Bd' P Bd)^-1 Bd' P Ad, and the control
//!      law is u = -K x.
//!
//! Q is a diagonal state penalty [x, x_dot, theta, theta_dot]; R is the
//! (scalar) input penalty. Bigger Q entries mean "regulate this state
//! harder"; bigger R means "use less actuator effort".

type Mat4 = [[f64; 4]; 4];
type Vec4 = [f64; 4];

pub struct Lqr {
    pub k: Vec4, // feedback gain row vector, u = -k . x
}

impl Lqr {
    /// Design the gain from continuous (A, B), diagonal Q, scalar R,
    /// and the controller period dt.
    pub fn design(a: Mat4, b: Vec4, q_diag: Vec4, r: f64, dt: f64) -> Self {
        // Discretize: Ad = I + A dt, Bd = B dt.
        let mut ad = [[0.0; 4]; 4];
        for i in 0..4 {
            for j in 0..4 {
                ad[i][j] = a[i][j] * dt + if i == j { 1.0 } else { 0.0 };
            }
        }
        let bd = [b[0] * dt, b[1] * dt, b[2] * dt, b[3] * dt];

        // Q as a full matrix (diagonal).
        let mut q = [[0.0; 4]; 4];
        for i in 0..4 {
            q[i][i] = q_diag[i];
        }

        // Riccati fixed-point iteration, starting from P = Q.
        let mut p = q;
        for _ in 0..100_000 {
            // s = R + Bd' P Bd (scalar since we have one input)
            let pbd = mat_vec(&p, &bd);
            let s = r + dot(&bd, &pbd);
            // k_row = (1/s) * Bd' P Ad
            let bt_p_ad = vec_mat(&pbd, &ad); // (P Bd)' Ad = Bd' P Ad (P symmetric)
            // P_next = Q + Ad' P Ad - (Ad' P Bd)(Bd' P Ad)/s
            let ad_t_p = mat_mul(&transpose(&ad), &p);
            let ad_t_p_ad = mat_mul(&ad_t_p, &ad);
            let ad_t_p_bd = mat_vec(&transpose(&ad), &pbd); // Ad' (P Bd)
            let mut raw = [[0.0; 4]; 4];
            for i in 0..4 {
                for j in 0..4 {
                    raw[i][j] =
                        q[i][j] + ad_t_p_ad[i][j] - ad_t_p_bd[i] * bt_p_ad[j] / s;
                }
            }
            // Re-symmetrize. P is symmetric in exact arithmetic, but
            // floating point rounding introduces a tiny asymmetry each
            // update, and this iteration amplifies asymmetric error
            // exponentially until P diverges. Averaging with the
            // transpose removes the drift. Standard practice in
            // Riccati solvers.
            let mut p_next = [[0.0; 4]; 4];
            let mut diff: f64 = 0.0;
            for i in 0..4 {
                for j in 0..4 {
                    p_next[i][j] = 0.5 * (raw[i][j] + raw[j][i]);
                    diff = diff.max((p_next[i][j] - p[i][j]).abs());
                }
            }
            p = p_next;
            if diff < 1e-10 {
                break;
            }
        }

        // K = (R + Bd' P Bd)^-1 Bd' P Ad with the converged P.
        let pbd = mat_vec(&p, &bd);
        let s = r + dot(&bd, &pbd);
        let mut k = vec_mat(&pbd, &ad);
        for v in k.iter_mut() {
            *v /= s;
        }
        Lqr { k }
    }

    /// Full-state feedback: u = -K x.
    pub fn control(&self, state: &Vec4) -> f64 {
        -dot(&self.k, state)
    }
}

// ---- tiny fixed-size linear algebra helpers (no external crate needed) ----

fn dot(a: &Vec4, b: &Vec4) -> f64 {
    a.iter().zip(b).map(|(x, y)| x * y).sum()
}

fn mat_vec(m: &Mat4, v: &Vec4) -> Vec4 {
    let mut out = [0.0; 4];
    for i in 0..4 {
        out[i] = dot(&m[i], v);
    }
    out
}

/// Row vector times matrix: (v' M) as a Vec4.
fn vec_mat(v: &Vec4, m: &Mat4) -> Vec4 {
    let mut out = [0.0; 4];
    for j in 0..4 {
        for i in 0..4 {
            out[j] += v[i] * m[i][j];
        }
    }
    out
}

fn mat_mul(a: &Mat4, b: &Mat4) -> Mat4 {
    let mut out = [[0.0; 4]; 4];
    for i in 0..4 {
        for j in 0..4 {
            for k in 0..4 {
                out[i][j] += a[i][k] * b[k][j];
            }
        }
    }
    out
}

fn transpose(m: &Mat4) -> Mat4 {
    let mut out = [[0.0; 4]; 4];
    for i in 0..4 {
        for j in 0..4 {
            out[i][j] = m[j][i];
        }
    }
    out
}
