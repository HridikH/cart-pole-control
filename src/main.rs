//! cartpole-control: simulate an inverted pendulum on a cart under
//! PID or LQR control and plot the response to a PNG.
//!
//! Examples:
//!   cargo run --release -- --controller pid --preset underdamped
//!   cargo run --release -- --controller pid --kp 120 --ki 5 --kd 12
//!   cargo run --release -- --controller lqr --preset aggressive
//!   cargo run --release -- --controller lqr --q 10,1,100,1 --r 0.1
//!
//! Run with --help for all flags.

mod lqr;
mod physics;
mod pid;

use physics::{CartPole, State};
use plotters::prelude::*;

/// Everything configurable from the command line.
struct Config {
    controller: String, // "pid" or "lqr"
    kp: f64,
    ki: f64,
    kd: f64,
    q: [f64; 4], // diagonal of Q: [x, x_dot, theta, theta_dot]
    r: f64,
    theta0: f64,   // initial pole angle (rad)
    x0: f64,       // initial cart position (m)
    duration: f64, // sim length (s)
    dt: f64,       // physics + control step (s)
    f_max: f64,    // actuator saturation (N)
    out: String,   // output PNG path
    label: String, // label used in the plot title
}

impl Default for Config {
    fn default() -> Self {
        Config {
            controller: "pid".into(),
            kp: 40.0,
            ki: 0.0,
            kd: 8.0,
            q: [10.0, 1.0, 100.0, 1.0],
            r: 0.1,
            theta0: 0.15, // about 8.6 degrees
            x0: 0.0,
            duration: 8.0,
            dt: 0.001,
            f_max: 25.0,
            out: "response.png".into(),
            label: String::new(),
        }
    }
}

/// Named gain presets. Three PID presets show classic tuning tradeoffs,
/// three LQR presets show the effect of the Q/R ratio.
fn apply_preset(cfg: &mut Config, name: &str) -> Result<(), String> {
    match (cfg.controller.as_str(), name) {
        // Low derivative gain: little damping, visible oscillation.
        ("pid", "underdamped") => { cfg.kp = 25.0; cfg.ki = 0.0; cfg.kd = 1.0; }
        // Heavy derivative gain: no overshoot but a slow crawl to zero.
        ("pid", "overdamped") => { cfg.kp = 30.0; cfg.ki = 0.0; cfg.kd = 15.0; }
        // High proportional gain with matched damping: fast, costs force.
        ("pid", "aggressive") => { cfg.kp = 120.0; cfg.ki = 5.0; cfg.kd = 12.0; }
        // Expensive control (big R): gentle forces, slow recovery.
        ("lqr", "gentle") => { cfg.q = [1.0, 1.0, 10.0, 1.0]; cfg.r = 1.0; }
        // Middle of the road.
        ("lqr", "balanced") => { cfg.q = [10.0, 1.0, 100.0, 1.0]; cfg.r = 0.1; }
        // Cheap control (small R): fast recovery, large force spikes.
        ("lqr", "aggressive") => { cfg.q = [100.0, 10.0, 1000.0, 10.0]; cfg.r = 0.01; }
        _ => {
            return Err(format!(
                "unknown preset '{}' for controller '{}'. \
                 PID presets: underdamped, overdamped, aggressive. \
                 LQR presets: gentle, balanced, aggressive.",
                name, cfg.controller
            ))
        }
    }
    cfg.label = name.to_string();
    Ok(())
}

fn parse_args() -> Result<Config, String> {
    let mut cfg = Config::default();
    let args: Vec<String> = std::env::args().skip(1).collect();
    // First pass: find the controller so presets resolve correctly.
    let mut i = 0;
    while i < args.len() {
        if args[i] == "--controller" {
            cfg.controller = args.get(i + 1).cloned().ok_or("--controller needs a value")?;
        }
        i += 1;
    }
    if cfg.controller != "pid" && cfg.controller != "lqr" {
        return Err(format!("--controller must be 'pid' or 'lqr', got '{}'", cfg.controller));
    }

    let mut i = 0;
    while i < args.len() {
        let arg = args[i].as_str();
        match arg {
            "--help" | "-h" => {
                print_help();
                std::process::exit(0);
            }
            "--controller" => { take(&args, i, "--controller")?; i += 1; } // handled above
            "--preset" => { let v = take(&args, i, "--preset")?; apply_preset(&mut cfg, &v)?; i += 1; }
            "--kp" => { cfg.kp = num(&take(&args, i, "--kp")?)?; i += 1; }
            "--ki" => { cfg.ki = num(&take(&args, i, "--ki")?)?; i += 1; }
            "--kd" => { cfg.kd = num(&take(&args, i, "--kd")?)?; i += 1; }
            "--r" => { cfg.r = num(&take(&args, i, "--r")?)?; i += 1; }
            "--q" => {
                let v = take(&args, i, "--q")?;
                let parts: Vec<&str> = v.split(',').collect();
                if parts.len() != 4 {
                    return Err("--q needs 4 comma-separated values: x,x_dot,theta,theta_dot".into());
                }
                for (k, p) in parts.iter().enumerate() {
                    cfg.q[k] = num(p)?;
                }
                i += 1;
            }
            "--theta0" => { cfg.theta0 = num(&take(&args, i, "--theta0")?)?; i += 1; }
            "--x0" => { cfg.x0 = num(&take(&args, i, "--x0")?)?; i += 1; }
            "--duration" => { cfg.duration = num(&take(&args, i, "--duration")?)?; i += 1; }
            "--dt" => { cfg.dt = num(&take(&args, i, "--dt")?)?; i += 1; }
            "--fmax" => { cfg.f_max = num(&take(&args, i, "--fmax")?)?; i += 1; }
            "--out" => { cfg.out = take(&args, i, "--out")?; i += 1; }
            other => return Err(format!("unknown flag '{}', try --help", other)),
        }
        i += 1;
    }
    if cfg.label.is_empty() {
        cfg.label = "custom".into();
    }
    Ok(cfg)
}

fn num(s: &str) -> Result<f64, String> {
    s.trim().parse::<f64>().map_err(|_| format!("'{}' is not a number", s))
}

/// Value following flag at position i, or an error naming the flag.
fn take(args: &[String], i: usize, name: &str) -> Result<String, String> {
    args.get(i + 1).cloned().ok_or_else(|| format!("{} needs a value", name))
}

fn print_help() {
    println!(
        "cartpole-control: PID/LQR inverted pendulum simulator\n\n\
         USAGE:\n  cartpole-control [FLAGS]\n\n\
         FLAGS:\n\
           --controller pid|lqr   which controller to run (default pid)\n\
           --preset NAME          pid: underdamped|overdamped|aggressive\n\
                                  lqr: gentle|balanced|aggressive\n\
           --kp --ki --kd F       PID gains (angle loop)\n\
           --q a,b,c,d            LQR state penalty diag [x,x_dot,theta,theta_dot]\n\
           --r F                  LQR input penalty (scalar)\n\
           --theta0 RAD           initial pole angle (default 0.15)\n\
           --x0 M                 initial cart position (default 0)\n\
           --duration S           sim time (default 8)\n\
           --dt S                 time step (default 0.001)\n\
           --fmax N               force saturation (default 25)\n\
           --out FILE             output PNG (default response.png)"
    );
}

/// Run the closed-loop sim. Returns time, state, and force histories.
fn simulate(cfg: &Config) -> (Vec<f64>, Vec<State>, Vec<f64>) {
    let plant = CartPole::default();
    let mut state: State = [cfg.x0, 0.0, cfg.theta0, 0.0];

    // Build whichever controller was requested.
    let mut pid_ctl = pid::Pid::new(cfg.kp, cfg.ki, cfg.kd);
    let lqr_ctl = {
        let (a, b) = plant.linearize();
        lqr::Lqr::design(a, b, cfg.q, cfg.r, cfg.dt)
    };
    if cfg.controller == "lqr" {
        println!(
            "LQR gain K = [{:.2}, {:.2}, {:.2}, {:.2}]  (u = -K x)",
            lqr_ctl.k[0], lqr_ctl.k[1], lqr_ctl.k[2], lqr_ctl.k[3]
        );
    }

    let steps = (cfg.duration / cfg.dt) as usize;
    let mut times = Vec::with_capacity(steps);
    let mut states = Vec::with_capacity(steps);
    let mut forces = Vec::with_capacity(steps);

    for k in 0..steps {
        let t = k as f64 * cfg.dt;
        // Controller output, then actuator saturation.
        let u = match cfg.controller.as_str() {
            "pid" => pid_ctl.control(state[2], cfg.dt), // error = theta - 0
            _ => lqr_ctl.control(&state),
        };
        let u = u.clamp(-cfg.f_max, cfg.f_max);

        times.push(t);
        states.push(state);
        forces.push(u);

        state = plant.step_rk4(&state, u, cfg.dt);

        // Bail out if the pole falls over; no point simulating further.
        if state[2].abs() > std::f64::consts::FRAC_PI_2 {
            println!("Pole fell over at t = {:.2} s. Try different gains.", t);
            break;
        }
    }
    (times, states, forces)
}

/// Print step-response style metrics so runs are comparable in the terminal.
fn print_metrics(times: &[f64], states: &[State], forces: &[f64]) {
    let theta0 = states[0][2].abs().max(1e-9);
    // Settling time: last time |theta| leaves a 2% band of the initial angle.
    let band = 0.02 * theta0;
    let mut settle = times[times.len() - 1];
    for i in (0..states.len()).rev() {
        if states[i][2].abs() > band {
            settle = if i + 1 < times.len() { times[i + 1] } else { times[i] };
            break;
        }
    }
    // Overshoot: how far theta crosses to the opposite sign, as % of theta0.
    let sign0 = states[0][2].signum();
    let overshoot = states
        .iter()
        .map(|s| -sign0 * s[2])
        .fold(0.0_f64, f64::max)
        .max(0.0)
        / theta0
        * 100.0;
    let max_f = forces.iter().fold(0.0_f64, |m, f| m.max(f.abs()));
    let final_x = states[states.len() - 1][0];
    println!("Settling time (2% band): {:.2} s", settle);
    println!("Angle overshoot:         {:.1} %", overshoot);
    println!("Peak |force|:            {:.1} N", max_f);
    println!("Final cart position:     {:.3} m", final_x);
}

/// Three stacked charts: pole angle, cart position, control force.
fn plot(
    cfg: &Config,
    times: &[f64],
    states: &[State],
    forces: &[f64],
) -> Result<(), Box<dyn std::error::Error>> {
    let root = BitMapBackend::new(&cfg.out, (900, 900)).into_drawing_area();
    root.fill(&WHITE)?;
    let title = format!("cart-pole: {} ({})", cfg.controller.to_uppercase(), cfg.label);
    let root = root.titled(&title, ("sans-serif", 28))?;
    let areas = root.split_evenly((3, 1));

    let t_max = *times.last().unwrap();
    let series: [(&str, Vec<f64>, &RGBColor); 3] = [
        ("pole angle theta (rad)", states.iter().map(|s| s[2]).collect(), &RED),
        ("cart position x (m)", states.iter().map(|s| s[0]).collect(), &BLUE),
        ("control force F (N)", forces.to_vec(), &BLACK),
    ];

    for (area, (name, data, color)) in areas.iter().zip(series.iter()) {
        let lo = data.iter().cloned().fold(f64::INFINITY, f64::min);
        let hi = data.iter().cloned().fold(f64::NEG_INFINITY, f64::max);
        let pad = ((hi - lo) * 0.1).max(1e-3);
        let mut chart = ChartBuilder::on(area)
            .margin(10)
            .x_label_area_size(30)
            .y_label_area_size(60)
            .caption(*name, ("sans-serif", 20))
            .build_cartesian_2d(0.0..t_max, (lo - pad)..(hi + pad))?;
        chart
            .configure_mesh()
            .x_desc("time (s)")
            .label_style(("sans-serif", 14))
            .draw()?;
        chart.draw_series(LineSeries::new(
            times.iter().cloned().zip(data.iter().cloned()),
            color.stroke_width(2),
        ))?;
        // Zero reference line.
        chart.draw_series(LineSeries::new(
            [(0.0, 0.0), (t_max, 0.0)],
            RGBColor(150, 150, 150).stroke_width(1),
        ))?;
    }
    root.present()?;
    println!("Wrote {}", cfg.out);
    Ok(())
}

fn main() {
    let cfg = match parse_args() {
        Ok(c) => c,
        Err(e) => {
            eprintln!("error: {}", e);
            std::process::exit(1);
        }
    };
    println!(
        "Simulating {} ({}) from theta0 = {:.3} rad for {:.1} s",
        cfg.controller.to_uppercase(),
        cfg.label,
        cfg.theta0,
        cfg.duration
    );
    let (times, states, forces) = simulate(&cfg);
    print_metrics(&times, &states, &forces);
    if let Err(e) = plot(&cfg, &times, &states, &forces) {
        eprintln!("plot error: {}", e);
        std::process::exit(1);
    }
}
