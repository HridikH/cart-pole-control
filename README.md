# cart-pole-control

A Rust CLI that balances an inverted pendulum on a cart. It simulates the full nonlinear physics and stabilizes it with either a PID or an LQR controller. Output is a PNG plot of pole angle, cart position, and control force over time.

What this demonstrates: state-space modeling, RK4 integration, classical and optimal control, controller tuning tradeoffs, and a working Riccati solver written from scratch. No external math libraries. The only dependency is `plotters` for the PNG output.

## Quick start

```
cargo run --release -- --controller pid --preset underdamped
cargo run --release -- --controller lqr --preset balanced
./generate_plots.sh   # renders all six preset plots into plots/
```

Custom gains:

```
cargo run --release -- --controller pid --kp 120 --ki 5 --kd 12
cargo run --release -- --controller lqr --q 10,1,100,1 --r 0.1
```

Run `--help` for all flags (initial angle, sim length, force limit, output path).

## The model

Cart of mass 1.0 kg, pole of mass 0.1 kg and half-length 0.5 m, frictionless. State is [x, x_dot, theta, theta_dot]. Input is a horizontal force on the cart, saturated at 25 N. The nonlinear equations of motion are derived via Lagrange and commented in `src/physics.rs`. Integration is RK4 at 1 kHz with zero-order hold on the control, which matches how a real digital controller runs.

Every run starts with the pole tipped 0.15 rad (about 8.6 degrees) and must bring it back upright.

## PID vs LQR

The PID loop only measures pole angle. The LQR measures the full state. That single difference shows up clearly in the plots.

LQR design pipeline (in `src/lqr.rs`): linearize the dynamics about upright with a numerical Jacobian, discretize, then solve the discrete algebraic Riccati equation by fixed-point iteration. With one input the Riccati update needs no matrix inversion, so the whole solver is about 40 lines.

## Preset comparison

All numbers from an actual 8 s run at theta0 = 0.15 rad.

| Preset | Gains | Settling | Overshoot | Peak force | Final cart pos |
|---|---|---|---|---|---|
| pid underdamped | Kp 25, Ki 0, Kd 1 | 5.1 s | 60% | 3.8 N | 1.02 m |
| pid overdamped | Kp 30, Ki 0, Kd 15 | 2.9 s | 0% | 4.5 N | 8.49 m |
| pid aggressive | Kp 120, Ki 5, Kd 12 | 0.5 s | 5% | 18.0 N | 1.23 m |
| lqr gentle | Q diag(1,1,10,1), R 1 | 5.5 s | 33% | 4.8 N | 0.00 m |
| lqr balanced | Q diag(10,1,100,1), R 0.1 | 3.2 s | 40% | 11.7 N | 0.00 m |
| lqr aggressive | Q diag(100,10,1000,10), R 0.01 | 2.8 s | 30% | 25.0 N | 0.00 m |

What the presets show:

Underdamped PID has almost no derivative gain. The pole oscillates through several swings before settling. Cheap on force, slow to converge.

Overdamped PID has heavy derivative gain. Zero overshoot and a clean angle response, but look at the cart: it drifts 8.5 m because nothing in the controller penalizes cart motion. This is the core PID limitation here, not a tuning problem.

Aggressive PID is ten times stiffer. It snaps the pole upright in half a second at the cost of a 18 N spike. Faster always costs actuator effort.

The LQR rows tell the other half of the story. Every LQR preset brings the cart back to exactly zero, because cart position is in the cost function. The gentle preset (large R) treats force as expensive and recovers slowly. The aggressive preset (small R) treats force as free and hits the 25 N saturation limit. Q and R are knobs on the same tradeoff the PID presets show, but applied to the whole state at once.

## Layout

```
src/physics.rs   nonlinear cart-pole dynamics, RK4, numerical linearization
src/pid.rs       discrete PID on pole angle
src/lqr.rs       Riccati iteration and full-state feedback gain
src/main.rs      CLI, sim loop, metrics, plotting
```
