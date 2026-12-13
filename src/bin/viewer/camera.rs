use macroquad::prelude::*;
use rust_playground::simulation::Command;

impl super::App {
    pub(super) fn fit_scene(&mut self, area: Rect) {
        let mut min = [f64::INFINITY; 2];
        let mut max = [f64::NEG_INFINITY; 2];
        let mut include = |point: [f64; 2], margin: f64| {
            for i in 0..2 {
                min[i] = min[i].min(point[i] - margin);
                max[i] = max[i].max(point[i] + margin);
            }
        };
        for group in self.world.groups() {
            for agent in &self.world.agents()[group.agent_range()] {
                include(agent.position(), group.config().body_radius);
            }
            if let Command::Gather { center, radius } = group.command() {
                include(center, radius);
            }
        }
        for path in self
            .world
            .paths()
            .iter()
            .chain(self.world.groups().iter().filter_map(|g| g.route()))
        {
            for point in path.points() {
                include(*point, path.radius());
            }
        }
        for rect in self
            .world
            .obstacles()
            .iter()
            .copied()
            .chain(self.world.noise_zones().iter().map(|z| z.area()))
            .chain(self.world.wind_zones().iter().map(|z| z.area()))
        {
            for point in rect.vertices() {
                include(point, 0.0);
            }
        }
        if min[0].is_finite() {
            self.camera = std::array::from_fn(|i| (min[i] + max[i]) * 0.5);
            let scale = |size: f32, i: usize| (size as f64 - 100.) / (max[i] - min[i]).max(1.);
            self.zoom = scale(area.w, 0).min(scale(area.h, 1)).clamp(10., 500.);
        } else {
            self.camera = [0.; 2];
            self.zoom = 80.;
        }
        self.zoom_steps = (self.zoom / 80.).log(1.1);
    }
}

pub(super) fn screen_point(world: [f64; 2], camera: [f64; 2], zoom: f64, area: Rect) -> Vec2 {
    vec2(
        area.x + area.w / 2.0 + ((world[0] - camera[0]) * zoom) as f32,
        area.y + area.h / 2.0 - ((world[1] - camera[1]) * zoom) as f32,
    )
}

pub(super) fn world_point(screen: Vec2, camera: [f64; 2], zoom: f64, area: Rect) -> [f64; 2] {
    [
        camera[0] + (screen.x - area.x - area.w / 2.0) as f64 / zoom,
        camera[1] - (screen.y - area.y - area.h / 2.0) as f64 / zoom,
    ]
}

pub(super) fn wheel_steps(delta: f32) -> f64 {
    // Miniquad exposes raw WHEEL_DELTA units on Windows, lines elsewhere.
    if cfg!(target_os = "windows") {
        delta as f64 / 120.0
    } else {
        delta as f64
    }
}

pub(super) fn zoom_at(steps: f64) -> f64 {
    80.0 * 1.1_f64.powf(steps)
}

pub(super) fn change_zoom(steps: &mut f64, amount: f64) {
    *steps = (*steps + amount).clamp((10.0_f64 / 80.0).log(1.1), (500.0_f64 / 80.0).log(1.1));
    if steps.abs() < 1e-12 {
        *steps = 0.0;
    }
}
