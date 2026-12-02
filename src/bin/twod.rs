use evdev::{Device, EventSummary, KeyCode};
use rerun::external::glam;
use std::{
    sync::{
        Arc,
        mpsc::{self, Receiver, Sender},
    },
    time::Duration,
};

use egui::{Color32, Key, RichText};
use egui_plot::{Line, Plot, PlotItem, PlotPoint, PlotPoints, Points, Text};
use glam::Vec2;
use rb_sim::pid::{Pid, PidConfig};

#[derive(Debug, Clone, Copy)]
struct State {
    v: Vec2,
    pos: Vec2,
    theta: f32, // craft angle
    thrust: f32,
    omega: f32,  // rate of angular velocity
    gimbal: f32, // gimbal angle
}

impl Default for State {
    fn default() -> Self {
        Self {
            pos: Vec2::new(0., 3.),
            v: Vec2::new(0., 0.),
            theta: 0.,
            thrust: 0.,
            omega: 0.,
            gimbal: 0.,
        }
    }
}

const MASS: f32 = 1.;
const DRAG_X: f32 = 0.;
const DRAG_Y: f32 = 0.;

const INERTIA: f32 = 0.02;
const LEVER_ARM: f32 = 0.1;
const ANG_DRAG: f32 = 0.002;

const DT: f32 = 0.01;

fn main() {
    let data: Arc<Vec<f32>> = Arc::new(Vec::new());
    let mut s = State::default();

    //let mut x_arr = vec![];
    //let mut v_arr = vec![];

    let rec = rerun::RecordingStreamBuilder::new("tvc_sim")
        .spawn()
        .unwrap();

    let mut keyboard = Device::open("/dev/input/event7").unwrap();

    println!("Listening to: {}", keyboard.name().unwrap_or("Unknown"));

    // Simulation data
    let (data_tx, data_rx) = mpsc::channel::<State>();

    // Input commands
    let (cmd_tx, cmd_rx) = mpsc::channel::<Command>();

    let mut sim = Sim {
        points: vec![],
        data_rx,
        t: 0.,
        cmd_tx,
        inputs: Inputs {
            thrust: 0.,
            bank: 0.,
        },
    };
    const BODY_HALF_W: f32 = 0.03;
    const BODY_HALF_H: f32 = 0.15;
    std::thread::spawn(move || {
        let delay = Duration::from_millis(10);

        let config = PidConfig {
            kp: 0.2,
            ki: 0.,
            kd: 0.,
            integral_limit: 0.2,
            output_limit: 1.,
        };

        let mut pid_angle = Pid::new(config);

        const MAX_GIMBAL: f32 = 0.21;
        let mut target = 0.0f32;
        let mut trail = Vec::new();

        let mut step = 0;
        loop {
            rec.set_duration_secs("sim_time", step as f32 * DT);
            if let Ok(cmd) = cmd_rx.try_recv() {
                match cmd {
                    Command::Thrust(t) => {
                        s.thrust = t;
                    }
                    Command::Bank(v) => {
                        target = v;
                    }
                }
            };

            let output = pid_angle.update(s.theta, target, DT);

            s.gimbal = -output * MAX_GIMBAL;

            let _ = data_tx.send(s);
            s = euler(s, DT);

            // body outline
            let body: Vec<[f32; 2]> = [
                glam::vec2(-BODY_HALF_W, -BODY_HALF_H),
                glam::vec2(BODY_HALF_W, -BODY_HALF_H),
                glam::vec2(BODY_HALF_W, BODY_HALF_H),
                glam::vec2(-BODY_HALF_W, BODY_HALF_H),
                glam::vec2(-BODY_HALF_W, -BODY_HALF_H),
            ]
            .iter()
            .map(|&c| to_world(&s, c))
            .collect();

            // gimbal nozzle: short bar at the pivot, rotated by the gimbal angle
            let pivot = glam::vec2(0., -LEVER_ARM);
            let nozzle_dir = glam::vec2(s.gimbal.sin(), s.gimbal.cos()); // thrust direction, body frame
            let nozzle_tip = pivot - nozzle_dir * 0.06; // nozzle points opposite the thrust
            let nozzle = vec![to_world(&s, pivot), to_world(&s, nozzle_tip)];

            // exhaust plume, length grows with thrust
            let plume_tip = pivot - nozzle_dir * (0.06 + s.thrust * 0.01);
            let plume = vec![to_world(&s, nozzle_tip), to_world(&s, plume_tip)];

            rec.log(
                "craft/body",
                &rerun::LineStrips2D::new([body]).with_colors([[255, 180, 50]]),
            )
            .unwrap();
            rec.log(
                "craft/nozzle",
                &rerun::LineStrips2D::new([nozzle])
                    .with_colors([[80, 160, 255]])
                    .with_radii([0.01]),
            )
            .unwrap();
            rec.log(
                "craft/plume",
                &rerun::LineStrips2D::new([plume])
                    .with_colors([[255, 90, 40]])
                    .with_radii([0.008]),
            )
            .unwrap();
            rec.log(
                "craft/cg",
                &rerun::Points2D::new([[s.pos.x, s.pos.y]])
                    .with_radii([0.02])
                    .with_colors([[255, 0, 0]]),
            )
            .unwrap();
            rec.log("state/angle", &rerun::Scalars::new([s.theta as f64]))
                .unwrap();
            rec.log("state/omega", &rerun::Scalars::new([s.omega as f64]))
                .unwrap();

            // trail of the last 300 positions
            trail.push([s.pos.x, s.pos.y]);
            if trail.len() > 300 {
                trail.remove(0);
            }
            rec.log(
                "trail",
                &rerun::LineStrips2D::new([trail.clone()]).with_colors([[120, 120, 120]]),
            )
            .unwrap();

            //let corners_local = [
            //    glam::vec2(-half_w, -half_h),
            //    glam::vec2(half_w, -half_h),
            //    glam::vec2(half_w, half_h),
            //    glam::vec2(-half_w, half_h),
            //    glam::vec2(-half_w, -half_h), // close the loop
            //];
            //let pos = glam::vec2(s.pos.x, s.pos.y);
            //let rot = glam::Mat2::from_angle(s.theta);
            //let corners_world: Vec<[f32; 2]> = corners_local
            //    .iter()
            //    .map(|&c| {
            //        let p = pos + rot * c;
            //        [p.x, p.y]
            //    })
            //    .collect();
            //rec.set_time_sequence("step", step);
            //rec.log(
            //    "body",
            //    &rerun::LineStrips2D::new([corners_world]).with_colors([[255, 180, 50]]),
            //)
            //.unwrap();
            //rec.log("state/angle", &rerun::Scalars::new([s.theta as f64]))
            //    .unwrap();
            //rec.log("state/omega", &rerun::Scalars::new([s.omega as f64]))
            //    .unwrap();
            //data_tx.send([s.pos.x as f64, s.pos.y as f64]).unwrap();
            //x_arr.push(s.pos.x);
            //v_arr.push(s.v);
            //if s.pos.y <= 0. && s.thrust == 0. {
            //    s.pos.y = 0.;
            //    s.v.x = 0.;
            //    s.v.y = 0.;
            //}

            step += 1;
            std::thread::sleep(delay);
        }
    });

    let delay = Duration::from_millis(10);

    loop {
        for event in keyboard.fetch_events().unwrap() {
            match event.destructure() {
                EventSummary::Key(ev, key_type, 1) => {
                    sim.handle_key(&key_type);
                }
                EventSummary::Misc(e, _, _) => {
                    println!("misc e: {:?}", e)
                }
                _ => println!("got a different event! {:?}", event),
            }
        }
        std::thread::sleep(delay);
    }
}

fn deriv(s: State) -> State {
    let thrust_angle = s.theta + s.gimbal;
    let torque = -s.thrust * LEVER_ARM * s.gimbal.sin();

    let force_t_x = s.thrust * thrust_angle.sin();
    let force_t_y = s.thrust * thrust_angle.cos();
    let force_x = -DRAG_X * s.v.x + force_t_x;
    let force_y = -9.81 * MASS - DRAG_Y * s.v.y + force_t_y;
    println!("thrst: {} g: {} | t: {}", s.thrust, s.gimbal, s.theta);
    println!("netforce: y: {}N: x: {}N ", force_y, force_x);
    // g * m - ((drag force N) * vel)
    //          drag scales with velocity
    // weight - drag

    // Deriviate of x (pos) = velocity
    // Deriviate of v (vel) = acceleration
    State {
        pos: s.v,                                     // v = dx/dt
        v: Vec2::new(force_x / MASS, force_y / MASS), // acc = dv/dt
        theta: s.omega,                               // dtheta/dt = w
        thrust: 0.,
        // angular acceleration
        // since: tau = I * a => a = tau / I
        omega: torque / INERTIA - ANG_DRAG * s.omega / INERTIA, // a = dw/dt = tau / I
        gimbal: 0.,
    }
}

fn step_to(s: State, rate: State, h: f32) -> State {
    State {
        pos: s.pos + rate.pos * h,
        v: s.v + rate.v * h,
        thrust: s.thrust + rate.thrust * h,
        omega: s.omega + rate.omega * h,
        theta: s.theta + rate.theta * h,
        gimbal: s.gimbal + rate.gimbal * h,
    }
}

fn euler(s: State, dt: f32) -> State {
    step_to(s, deriv(s), dt)
}

//fn rk4(s: State, dt: f32) -> State {
//    let k1 = deriv(s);
//    let k2 = deriv(step_to(s, k1, dt * 0.5));
//    let k3 = deriv(step_to(s, k2, dt * 0.5));
//    let k4 = deriv(step_to(s, k3, dt));
//    State {
//        pos: s.x + dt / 6.0 * (k1.x + 2.0 * k2.x + 2.0 * k3.x + k4.x),
//        v: s.v + dt / 6.0 * (k1.v + 2.0 * k2.v + 2.0 * k3.v + k4.v),
//    }
//}
//
struct Sim {
    points: Vec<[f64; 2]>,
    t: f64,
    data_rx: Receiver<State>,
    cmd_tx: Sender<Command>, // input commands
    inputs: Inputs,
}

struct Inputs {
    thrust: f32,
    bank: f32,
}
enum Command {
    Thrust(f32),
    Bank(f32),
}

impl Sim {
    fn handle_key(&mut self, key: &KeyCode) {
        //println!("Held key: {:?}", key);

        match *key {
            KeyCode::KEY_W => {
                self.inputs.thrust += 1.;

                self.inputs.thrust = self.inputs.thrust.clamp(0., 30.);
                self.cmd_tx
                    .send(Command::Thrust(self.inputs.thrust))
                    .unwrap();
            }
            KeyCode::KEY_S => {
                self.inputs.thrust -= 1.;
                self.inputs.thrust = self.inputs.thrust.clamp(0., 30.);
                self.cmd_tx
                    .send(Command::Thrust(self.inputs.thrust))
                    .unwrap();
            }
            KeyCode::KEY_A => {
                self.inputs.bank -= 1.;
                self.inputs.bank = self.inputs.bank.clamp(-15., 15.);
                self.cmd_tx
                    .send(Command::Bank(self.inputs.bank.to_radians()))
                    .unwrap();
            }
            KeyCode::KEY_D => {
                self.inputs.bank += 1.;
                self.inputs.bank = self.inputs.bank.clamp(-15., 15.);
                self.cmd_tx
                    .send(Command::Bank(self.inputs.bank.to_radians()))
                    .unwrap();
            }

            _ => {}
        }
    }
}

impl eframe::App for Sim {
    fn ui(&mut self, ui: &mut egui::Ui, frame: &mut eframe::Frame) {
        ui.ctx().request_repaint_after(Duration::from_millis(10));
        let mut state = State::default();
        while let Ok(s) = self.data_rx.try_recv() {
            self.points.push([s.pos.x as f64, s.pos.y as f64]);
            state = s;
        }

        let series: PlotPoints = self.points[self.points.len().saturating_sub(20)..]
            .iter()
            .copied()
            .collect();
        let series2: PlotPoints = self.points[self.points.len() - 1..self.points.len()]
            .iter()
            .copied()
            .collect();

        let p_past = Points::new("past", series)
            .radius(2.0)
            .color(Color32::from_rgb(255, 169, 163));
        let p_curr = Points::new("curr", series2)
            .radius(2.0)
            .color(Color32::from_rgb(255, 0, 0));

        // 3. Render the Plot widget
        Plot::new("my_plot")
            .view_aspect(2.0)
            .default_x_bounds(0.0, 1000.)
            .default_y_bounds(0., 1000.)
            .show(ui, |plot_ui| {
                plot_ui.points(p_past);
                plot_ui.points(p_curr);

                let styled_label = RichText::new(format!(
                    "Thrust: {:.2} | Gimbal: {:.2}deg",
                    state.thrust,
                    state.gimbal.to_degrees()
                ))
                .size(18.0)
                .color(Color32::WHITE)
                .strong();
                plot_ui.text(Text::new("tele", PlotPoint::new(800.0, 800.), styled_label));
                let vel_mag = state.v.length();
                let vel_dir = (state.v.y / state.v.x).atan().to_degrees();
                let styled_label = RichText::new(format!(
                    "angular rate: {:.2} | Theta: {:.2} | vel: {:.2}m/s {:.2}deg",
                    state.omega, state.theta, vel_mag, vel_dir
                ))
                .size(18.0)
                .color(Color32::WHITE)
                .strong();
                plot_ui.text(Text::new("tele", PlotPoint::new(800.0, 900.), styled_label));

                if plot_ui.response().hovered() {
                    plot_ui.ctx().input(|i| {
                        // Read all currently held keys (HashSet<Key>)
                        for key in &i.keys_down {
                            //self.handle_key(key);
                        }
                    });
                }
            });
    }
}
fn to_world(s: &State, c: glam::Vec2) -> [f32; 2] {
    let rot = glam::Mat2::from_angle(-s.theta);
    let p = s.pos + rot * c;
    [p.x, -p.y]
}
