// viz.rs: rerun drawing and plots for the TVC sim.
//
// Does not touch the physics, PID or key handling. Add `mod viz;` to main.rs
// and call `viz::log_frame(&rec, &s, &mut trail, target);` once per step.
//
// World: metres, y up (your physics). Viewer: y down, so y is flipped on the
// way out. The camera is locked on the craft (the craft is always at 0,0) and
// the world slides past on rulers along the window edges.
//
// Auto-zoom is stopped without any blueprint: a fixed frame rectangle is
// logged every step and everything else is clipped to stay inside it, so the
// bounds the viewer fits to never change.

use glam::{Mat2, Vec2};
use rerun::RecordingStream;

use crate::state::{LEVER_ARM, State};

const VIEW_HALF_W: f32 = 1.0; // window is 2.0 m wide ...
const VIEW_HALF_H: f32 = 0.7; // ... and 1.4 m tall

const BODY_HALF_W: f32 = 0.03;
const BODY_HALF_H: f32 = 0.15;
const NOSE_LEN: f32 = 0.05;
const NOZZLE_LEN: f32 = 0.07;
const PLUME_PER_NEWTON: f32 = 0.012;
const PLUME_MAX_THRUST: f32 = 20.0;

const TICK: f32 = 0.25; // ruler tick spacing, metres. every 4th tick is 1 m.
const TRAIL_MAX: usize = 400;
const VEL_SCALE: f32 = 0.15; // metres of arrow per m/s
const VEL_MAX_LEN: f32 = 0.55;

/// body frame (y up, relative to CG) -> viewer (rotated by theta, y flipped)
fn to_view(theta: f32, c: Vec2) -> Vec2 {
    let p = Mat2::from_angle(-theta) * c;
    Vec2::new(p.x, -p.y)
}

fn flip(p: Vec2) -> Vec2 {
    Vec2::new(p.x, -p.y)
}

fn inside(p: Vec2) -> bool {
    p.x.abs() <= VIEW_HALF_W && p.y.abs() <= VIEW_HALF_H
}

fn arr(p: Vec2) -> [f32; 2] {
    [p.x, p.y]
}

/// split a point list into strips, dropping everything outside the window
fn strips_from(points: impl IntoIterator<Item = Vec2>) -> Vec<Vec<[f32; 2]>> {
    let mut strips = Vec::new();
    let mut cur: Vec<[f32; 2]> = Vec::new();
    for p in points {
        if inside(p) {
            cur.push(arr(p));
        } else if !cur.is_empty() {
            strips.push(std::mem::take(&mut cur));
        }
    }
    if !cur.is_empty() {
        strips.push(cur);
    }
    strips
}

/// always logs, even when empty, so old geometry is replaced instead of lingering
fn line(
    rec: &RecordingStream,
    path: &str,
    strips: Vec<Vec<[f32; 2]>>,
    color: [u8; 3],
    radius: f32,
) {
    let _ = rec.log(
        path,
        &rerun::LineStrips2D::new(strips)
            .with_colors([color])
            .with_radii([radius]),
    );
}

fn scalar(rec: &RecordingStream, path: &str, v: f32) {
    let _ = rec.log(path, &rerun::Scalars::new([v as f64]));
}

pub fn log_frame(rec: &RecordingStream, s: &State, trail: &mut Vec<Vec2>, target: f32) {
    let w = VIEW_HALF_W;
    let h = VIEW_HALF_H;

    trail.push(s.pos);
    if trail.len() > TRAIL_MAX {
        let extra = trail.len() - TRAIL_MAX;
        trail.drain(..extra);
    }

    // fixed frame: keeps the viewer's auto-fit constant
    let frame = vec![[-w, -h], [w, -h], [w, h], [-w, h], [-w, -h]];
    line(rec, "view/frame", vec![frame], [70, 70, 70], 0.004);

    // rulers on the window edges. they slide as the craft moves, so speed and
    // altitude are always visible however high up it is.
    let mut rulers: Vec<Vec<[f32; 2]>> = Vec::new();

    let j_min = ((s.pos.y - h) / TICK).floor() as i32;
    let j_max = ((s.pos.y + h) / TICK).ceil() as i32;
    for j in j_min..=j_max {
        let sy = s.pos.y - j as f32 * TICK; // on-screen y (down is positive)
        if sy.abs() > h {
            continue;
        }
        let len = if j.rem_euclid(4) == 0 { 0.12 } else { 0.06 };
        rulers.push(vec![[-w, sy], [-w + len, sy]]);
        rulers.push(vec![[w - len, sy], [w, sy]]);
    }

    let i_min = ((s.pos.x - w) / TICK).floor() as i32;
    let i_max = ((s.pos.x + w) / TICK).ceil() as i32;
    for i in i_min..=i_max {
        let sx = i as f32 * TICK - s.pos.x;
        if sx.abs() > w {
            continue;
        }
        let len = if i.rem_euclid(4) == 0 { 0.12 } else { 0.06 };
        rulers.push(vec![[sx, h], [sx, h - len]]);
        rulers.push(vec![[sx, -h], [sx, -h + len]]);
    }
    line(rec, "world/rulers", rulers, [130, 130, 130], 0.004);

    // ground (world y = 0), only when it is inside the window
    let gy = s.pos.y;
    let ground = if gy.abs() <= h {
        vec![vec![[-w, gy], [w, gy]]]
    } else {
        Vec::new()
    };
    line(rec, "world/ground", ground, [150, 110, 70], 0.012);

    // trail, relative to the craft, clipped to the window
    let rel = trail.iter().map(|p| flip(*p - s.pos));
    line(rec, "world/trail", strips_from(rel), [110, 110, 110], 0.006);

    // body with a pointed nose so "up" is obvious
    let corners = [
        Vec2::new(-BODY_HALF_W, -BODY_HALF_H),
        Vec2::new(BODY_HALF_W, -BODY_HALF_H),
        Vec2::new(BODY_HALF_W, BODY_HALF_H),
        Vec2::new(0.0, BODY_HALF_H + NOSE_LEN),
        Vec2::new(-BODY_HALF_W, BODY_HALF_H),
        Vec2::new(-BODY_HALF_W, -BODY_HALF_H),
    ];
    let body: Vec<[f32; 2]> = corners.iter().map(|&c| arr(to_view(s.theta, c))).collect();
    line(rec, "craft/body", vec![body], [255, 180, 50], 0.006);

    // gimbal nozzle and exhaust plume, drawn in the body frame
    let pivot = Vec2::new(0.0, -LEVER_ARM);
    let dir = Vec2::new(s.gimbal.sin(), s.gimbal.cos()); // thrust direction
    let nozzle_tip = pivot - dir * NOZZLE_LEN; // nozzle points opposite the thrust
    let nozzle = vec![vec![
        arr(to_view(s.theta, pivot)),
        arr(to_view(s.theta, nozzle_tip)),
    ]];
    line(rec, "craft/nozzle", nozzle, [80, 160, 255], 0.01);

    let plume_len = s.thrust.clamp(0.0, PLUME_MAX_THRUST) * PLUME_PER_NEWTON;
    let plume = if plume_len > 0.01 {
        let tip = nozzle_tip - dir * plume_len;
        vec![vec![
            arr(to_view(s.theta, nozzle_tip)),
            arr(to_view(s.theta, tip)),
        ]]
    } else {
        Vec::new()
    };
    line(rec, "craft/plume", plume, [255, 90, 40], 0.01);

    let _ = rec.log(
        "craft/cg",
        &rerun::Points2D::new([[0.0f32, 0.0f32]])
            .with_radii([0.015])
            .with_colors([[255u8, 0, 0]]),
    );

    // target tilt: the body should rotate onto this line
    let ghost_tip = to_view(target, Vec2::new(0.0, 0.45));
    line(
        rec,
        "craft/target",
        vec![vec![[0.0, 0.0], arr(ghost_tip)]],
        [80, 200, 120],
        0.004,
    );

    // velocity arrow from the CG
    let mut vv = flip(s.v) * VEL_SCALE;
    let vlen = vv.length();
    if vlen > VEL_MAX_LEN {
        vv *= VEL_MAX_LEN / vlen;
    }
    let vel = if vv.length() > 0.03 {
        let n = vv.normalize();
        let perp = Vec2::new(-n.y, n.x);
        let h1 = vv - n * 0.04 + perp * 0.025;
        let h2 = vv - n * 0.04 - perp * 0.025;
        vec![vec![[0.0, 0.0], arr(vv)], vec![arr(h1), arr(vv), arr(h2)]]
    } else {
        Vec::new()
    };
    line(rec, "craft/velocity", vel, [170, 120, 255], 0.008);

    // plots. entities that share a parent path land on the same chart.
    scalar(rec, "plots/angle/theta_deg", s.theta.to_degrees());
    scalar(rec, "plots/angle/target_deg", target.to_degrees());
    scalar(rec, "plots/rate/omega_deg_s", s.omega.to_degrees());
    scalar(rec, "plots/gimbal/gimbal_deg", s.gimbal.to_degrees());
    scalar(rec, "plots/thrust/thrust_N", s.thrust);
    scalar(rec, "plots/altitude/y_m", s.pos.y);
    scalar(rec, "plots/speed/vx", s.v.x);
    scalar(rec, "plots/speed/vy", s.v.y);
}
