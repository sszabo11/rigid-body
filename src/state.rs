use glam::Vec2;

pub const LEVER_ARM: f32 = 0.1;
#[derive(Debug, Clone, Copy)]
pub struct State {
    pub v: Vec2,
    pub pos: Vec2,
    pub theta: f32, // craft angle
    pub thrust: f32,
    pub omega: f32,  // rate of angular velocity
    pub gimbal: f32, // gimbal angle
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
