use std::{
    sync::Arc,
    thread,
    time::{Duration, SystemTime, UNIX_EPOCH},
};

use liveplot::{LivePlotConfig, PlotPoint, channel_plot, run_liveplot};

fn main() {
    let data: Arc<Vec<f32>> = Arc::new(Vec::new());
    let mut s = State { x: 10., v: 0. };

    let mut x_arr = vec![];
    let mut v_arr = vec![];
    let dt = 0.1;

    let (sink, rx) = channel_plot();
    let trace = sink.create_trace("vel", Some("Test Sine"));
    let trace2 = sink.create_trace("pos", Some("Test Sine"));

    std::thread::spawn(move || {
        let mut n: u64 = 0;
        let delay = Duration::from_millis(1);
        for t in 0..10000 {
            x_arr.push(s.x);
            v_arr.push(s.v);
            let _ = sink.send_point(
                &trace,
                PlotPoint {
                    x: t as f64,
                    y: s.v as f64,
                },
            );
            let _ = sink.send_point(
                &trace2,
                PlotPoint {
                    x: t as f64,
                    y: s.x as f64,
                },
            );
            s = euler(s, dt);

            std::thread::sleep(delay);
        }
    });

    let mut cfg = LivePlotConfig::default();
    cfg.title = "Euler Sim".into();
    cfg.auto_fit.auto_fit_to_view = true;
    cfg.auto_fit.keep_max_fit = true;
    cfg.time_window_secs = 10_000.0;
    //cfg.max_points = 10_000;
    run_liveplot(rx, cfg);

    //simple_plot::plot!("Position", x_arr);
    //simple_plot::plot!("Velocity", v_arr);
}

#[derive(Debug, Clone, Copy)]
struct State {
    v: f32,
    x: f32,
}

const MASS: f32 = 100.;
const DRAG: f32 = 1.;

fn deriv(s: State) -> State {
    let force = -9.81 * MASS - DRAG * s.v;
    // g * m - ((drag force N) * vel)
    //          drag scales with velocity
    // weight - drag

    // Deriviate of x (pos) = velocity
    // Deriviate of v (vel) = acceleration
    // Hence just give velocity and acc
    State {
        x: s.v,          // v = dx/dt
        v: force / MASS, // acc = dv/dt
    }
}

fn step_to(s: State, rate: State, h: f32) -> State {
    State {
        x: s.x + rate.x * h,
        v: s.v + rate.v * h,
    }
}

fn euler(s: State, dt: f32) -> State {
    step_to(s, deriv(s), dt)
}

fn rk4(s: State, dt: f32) -> State {
    let k1 = deriv(s);
    let k2 = deriv(step_to(s, k1, dt * 0.5));
    let k3 = deriv(step_to(s, k2, dt * 0.5));
    let k4 = deriv(step_to(s, k3, dt));
    State {
        x: s.x + dt / 6.0 * (k1.x + 2.0 * k2.x + 2.0 * k3.x + k4.x),
        v: s.v + dt / 6.0 * (k1.v + 2.0 * k2.v + 2.0 * k3.v + k4.v),
    }
}
