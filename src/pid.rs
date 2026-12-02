pub struct Pid {
    pub config: PidConfig,
    pub integral_sum: f32,
    pub last_meas: f32,
}

pub struct PidConfig {
    pub kp: f32,
    pub ki: f32,
    pub kd: f32,
    pub output_limit: f32,
    pub integral_limit: f32,
}
impl Pid {
    pub fn new(config: PidConfig) -> Self {
        Self {
            config,
            integral_sum: 0.,
            last_meas: 0.,
        }
    }

    pub fn update(&mut self, meas: f32, target: f32, dt: f32) -> f32 {
        let error = target - meas;

        let p = self.config.kp * error;

        self.integral_sum += error * dt;
        self.integral_sum = self
            .integral_sum
            .clamp(-self.config.integral_limit, self.config.integral_limit);
        let i = self.config.ki * self.integral_sum;

        let der = -(meas - self.last_meas) / dt;
        let d = der * self.config.kd;

        let output = p + i + d;

        let output = output.clamp(-self.config.output_limit, self.config.output_limit);

        self.last_meas = meas;
        output
    }
}
