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
