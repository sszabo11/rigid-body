fn main() {
    let mut s = State { x: 100., v: 0. };

    let mut x_arr = vec![];
    let mut v_arr = vec![];
    let dt = 0.1;

    for t in 0..1000 {
        x_arr.push(s.x);
        v_arr.push(s.v);
        s = euler(s, dt)
    }

    let mut s = State { x: 100., v: 0. };
    let mut x_arr2 = vec![];
    let mut v_arr2 = vec![];
    for t in 0..1000 {
        x_arr2.push(s.x);
        v_arr2.push(s.v);
        s = rk4(s, dt)
    }

    simple_plot::plot!("Position", x_arr, x_arr2);
    simple_plot::plot!("Velocity", v_arr, v_arr2);
}

#[derive(Debug, Clone, Copy)]
struct State {
    v: f32,
    x: f32,
}

const MASS: f32 = 10.;
const DRAG: f32 = 5.;

fn deriv(s: State) -> State {
    let force = -9.81 * MASS - DRAG * s.v;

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
