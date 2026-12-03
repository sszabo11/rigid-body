use ::glam::Vec2;
use evdev::{Device, EventSummary, KeyCode};
use rerun::external::glam;
use std::{
    sync::{
        Arc,
        mpsc::{self, Receiver, Sender},
    },
    time::Duration,
};

use rb_sim::{
    pid::{Pid, PidConfig},
    state::{LEVER_ARM, State},
    viz,
};

const MASS: f32 = 1.;
const DRAG_X: f32 = 0.;
const DRAG_Y: f32 = 0.;

const INERTIA: f32 = 0.02;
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
            kp: 0.8,
            ki: 0.,
            kd: 0.5,
            integral_limit: 0.2,
            output_limit: 1.,
        };

        let mut pid_angle = Pid::new(config);

        const MAX_GIMBAL: f32 = 0.31;
        let mut target = 0.0f32;
        let mut trail: Vec<Vec2> = Vec::new();

        let mut step = 0;
        loop {
            rec.set_duration_secs("sim_time", step as f32 * DT);
            rec.set_time_sequence("step", step);
            viz::log_frame(&rec, &s, &mut trail, target);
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

            //// body outline
            //let body: Vec<[f32; 2]> = [
            //    glam::vec2(-BODY_HALF_W, -BODY_HALF_H),
            //    glam::vec2(BODY_HALF_W, -BODY_HALF_H),
            //    glam::vec2(BODY_HALF_W, BODY_HALF_H),
            //    glam::vec2(-BODY_HALF_W, BODY_HALF_H),
            //    glam::vec2(-BODY_HALF_W, -BODY_HALF_H),
            //]
            //.iter()
            //.map(|&c| to_world(&s, c))
            //.collect();

            //let gy = s.pos.y;
            //rec.log(
            //    "world/ground",
            //    &rerun::LineStrips2D::new([[[-3., gy], [3., gy]]]).with_colors([[150, 150, 150]]),
            //)
            //.unwrap();

            //// ticks hang below the ground line
            //let ticks: Vec<Vec<[f32; 2]>> = (-4..=4)
            //    .map(|k| {
            //        let x = s.pos.x.floor() + k as f32 - s.pos.x;
            //        vec![[x, gy], [x, gy + 0.1]]
            //    })
            //    .collect();
            //rec.log(
            //    "world/ticks",
            //    &rerun::LineStrips2D::new(ticks).with_colors([[150, 150, 150]]),
            //)
            //.unwrap();

            //// trail, relative to the craft, with y flipped
            //let rel: Vec<[f32; 2]> = trail
            //    .iter()
            //    .map(|p| [p[0] - s.pos.x, s.pos.y - p[1]])
            //    .collect();
            //rec.log(
            //    "trail",
            //    &rerun::LineStrips2D::new([rel]).with_colors([[120, 120, 120]]),
            //)
            //.unwrap();
            // on-screen y of the ground (down = positive)
            // gimbal nozzle: short bar at the pivot, rotated by the gimbal angle
            //let pivot = glam::vec2(0., -LEVER_ARM);
            //let nozzle_dir = glam::vec2(s.gimbal.sin(), s.gimbal.cos()); // thrust direction, body frame
            //let nozzle_tip = pivot - nozzle_dir * 0.06; // nozzle points opposite the thrust
            //let nozzle = vec![to_world(&s, pivot), to_world(&s, nozzle_tip)];

            //// exhaust plume, length grows with thrust
            //let plume_tip = pivot - nozzle_dir * (0.06 + s.thrust * 0.01);
            //let plume = vec![to_world(&s, nozzle_tip), to_world(&s, plume_tip)];

            //rec.log(
            //    "craft/body",
            //    &rerun::LineStrips2D::new([body]).with_colors([[255, 180, 50]]),
            //)
            //.unwrap();
            //rec.log(
            //    "craft/nozzle",
            //    &rerun::LineStrips2D::new([nozzle])
            //        .with_colors([[80, 160, 255]])
            //        .with_radii([0.01]),
            //)
            //.unwrap();
            //rec.log(
            //    "craft/plume",
            //    &rerun::LineStrips2D::new([plume])
            //        .with_colors([[255, 90, 40]])
            //        .with_radii([0.008]),
            //)
            //.unwrap();
            //rec.log(
            //    "craft/cg",
            //    &rerun::Points2D::new([[s.pos.x, s.pos.y]])
            //        .with_radii([0.02])
            //        .with_colors([[255, 0, 0]]),
            //)
            //.unwrap();
            //rec.log("state/angle", &rerun::Scalars::new([s.theta as f64]))
            //    .unwrap();
            //rec.log("state/omega", &rerun::Scalars::new([s.omega as f64]))
            //    .unwrap();
            //rec.set_time_sequence("step", step);

            //// trail of the last 300 positions
            //trail.push([s.pos.x, s.pos.y]);
            //if trail.len() > 300 {
            //    trail.remove(0);
            //}
            //rec.log(
            //    "trail",
            //    &rerun::LineStrips2D::new([trail.clone()]).with_colors([[120, 120, 120]]),
            //)
            //.unwrap();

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
                //self.inputs.bank = self.inputs.bank.clamp(-90., 90.);
                self.cmd_tx
                    .send(Command::Bank(self.inputs.bank.to_radians()))
                    .unwrap();
            }
            KeyCode::KEY_D => {
                self.inputs.bank += 1.;
                //self.inputs.bank = self.inputs.bank.clamp(-15., 15.);
                self.cmd_tx
                    .send(Command::Bank(self.inputs.bank.to_radians()))
                    .unwrap();
            }

            _ => {}
        }
    }
}

//fn to_world(s: &State, c: glam::Vec2) -> [f32; 2] {
//    let rot = glam::Mat2::from_angle(-s.theta);
//    let p = s.pos + rot * c;
//    [p.x, p.y]
//}
