//! cartpole-control: simulate an inverted pendulum on a cart.
mod physics;

fn main() {
    let plant = physics::CartPole::default();
    let s = plant.step_rk4(&[0.0, 0.0, 0.15, 0.0], 0.0, 0.001);
    println!("one RK4 step from theta = 0.15 rad: {:?}", s);
}
