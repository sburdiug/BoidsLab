use super::{
    App, FrameContext, MINT, MUTED, Tool,
    objects::{OBJECT_LABELS, ObjectProperties},
    theme::{button, fitted, label, tab},
};
use macroquad::{
    prelude::*,
    ui::{root_ui, widgets},
};
use rust_playground::simulation::{Config, Group, SpawnConfig};
use std::str::FromStr;

pub(super) const LABELS: [&str; 17] = [
    "Agents",
    "Seed",
    "Spawn radius (m)",
    "Speed (m/s)",
    "Scene step (s)",
    "Boids response",
    "Separation weight",
    "Alignment weight",
    "Cohesion weight",
    "View radius (m)",
    "Separation (m)",
    "Body radius (m)",
    "Obstacle gap (m)",
    "Obstacle weight",
    "Route centering",
    "Route cohesion",
    "Goal weight",
];

pub(super) struct Settings {
    pub(super) values: [String; 17],
    pub(super) wall_width: String,
    dragging: Option<usize>,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            values: [
                "10", "42", "3", "1", "0.1", "0.1", "10", "1", "3", "1", "0.3", "0.1", "0.15", "1",
                "0.25", "1", "15",
            ]
            .map(str::to_owned),
            dragging: None,
            wall_width: "0.2".into(),
        }
    }
}

impl Settings {
    pub(super) fn numeric_input(&mut self, i: usize, x: f32, y: f32, width: f32) {
        let text = &mut self.values[i];
        widgets::Editbox::new(100 + i as u64, vec2(width, 26.0))
            .position(vec2(x, y))
            .multiline(false)
            .ui(&mut root_ui(), text);
        if i >= 2 && text.contains(',') {
            *text = text.replace(',', ".");
        }
    }

    fn slider(&mut self, i: usize, x: f32, y: f32, mouse: Vec2) {
        // The text box accepts exact values beyond the slider's convenient range.
        let (min, max, step) = match i {
            3 | 10 => (0.05, 2.0, 0.05),
            4 => (0.01, 0.25, 0.01),
            5 | 14 => (0.0, 1.0, 0.01),
            6 | 16 => (0.0, 25.0, 0.5),
            7 | 8 | 15 => (0.0, 10.0, 0.1),
            9 => (0.25, 30.0, 0.25),
            11 => (0.01, 0.5, 0.01),
            12 | 13 => (0.0, 2.0, 0.02),
            _ => return,
        };
        let hovered = Rect::new(x, y - 6.0, 144.0, 12.0).contains(mouse);
        if hovered && is_mouse_button_pressed(MouseButton::Left) {
            self.dragging = Some(i);
            root_ui().clear_input_focus();
        }
        let active = self.dragging == Some(i);
        if active {
            let t = f64::from(((mouse.x - x - 5.0) / 134.0).clamp(0.0, 1.0));
            let value = min + ((max - min) * t / step).round() * step;
            self.values[i] = ((value * 100.0).round() / 100.0).to_string();
        }
        draw_line(x + 5.0, y, x + 139.0, y, 2.0, MUTED);
        if let Ok(value) = self.number::<f64>(i)
            && value.is_finite()
        {
            let t = ((value - min) / (max - min)).clamp(0.0, 1.0) as f32;
            let knob = x + 5.0 + 134.0 * t;
            draw_line(x + 5.0, y, knob, y, 2.0, MINT);
            draw_circle(knob, y, if active || hovered { 5.0 } else { 4.0 }, MINT);
        }
    }

    fn number<T: FromStr>(&self, i: usize) -> Result<T, String> {
        self.values[i]
            .trim()
            .parse()
            .map_err(|_| format!("Invalid {}", LABELS[i]))
    }
    pub(super) fn config(&self) -> Result<Config, String> {
        let value = |i| self.number::<f64>(i);
        Ok(Config {
            speed: value(3)?,
            dt: value(4)?,
            turn_response: value(5)?,
            separation_weight: value(6)?,
            alignment_weight: value(7)?,
            cohesion_weight: value(8)?,
            neighbor_radius: value(9)?,
            separation_radius: value(10)?,
            body_radius: value(11)?,
            obstacle_clearance: value(12)?,
            obstacle_weight: value(13)?,
            route_centering: value(14)?,
            route_cohesion: value(15)?,
            command_weight: value(16)?,
        })
    }
    pub(super) fn spawn(&self, center: [f64; 2]) -> Result<SpawnConfig, String> {
        let count = self.number(0)?;
        if count == 0 {
            return Err("Group count must be positive".into());
        }
        Ok(SpawnConfig {
            count,
            center,
            seed: self.number(1)?,
            radius: self.number(2)?,
        })
    }
    pub(super) fn load(&mut self, group: &Group) {
        let s = group.spawn();
        self.values[0] = s.count.to_string();
        self.values[1] = s.seed.to_string();
        self.values[2] = s.radius.to_string();
        self.load_profile(group.config());
    }

    pub(super) fn load_profile(&mut self, c: Config) {
        self.dragging = None;
        self.values[3..].clone_from_slice(&[
            c.speed.to_string(),
            c.dt.to_string(),
            c.turn_response.to_string(),
            c.separation_weight.to_string(),
            c.alignment_weight.to_string(),
            c.cohesion_weight.to_string(),
            c.neighbor_radius.to_string(),
            c.separation_radius.to_string(),
            c.body_radius.to_string(),
            c.obstacle_clearance.to_string(),
            c.obstacle_weight.to_string(),
            c.route_centering.to_string(),
            c.route_cohesion.to_string(),
            c.command_weight.to_string(),
        ]);
    }
    #[cfg(test)]
    pub(super) fn build(&self) -> Result<rust_playground::simulation::Simulation, String> {
        self.build_with_scene(None)
    }
    #[cfg(test)]
    pub(super) fn build_with_scene(
        &self,
        previous: Option<&rust_playground::simulation::Simulation>,
    ) -> Result<rust_playground::simulation::Simulation, String> {
        use rust_playground::simulation::{Command, Simulation};
        let s = self.spawn([0.0; 2])?;
        let mut world = Simulation::seeded_with_obstacle(
            self.config()?,
            s.count,
            s.radius,
            s.seed,
            previous.and_then(|p| p.obstacle()),
        )
        .map_err(|e| e.to_string())?;
        if let Some(p) = previous {
            for z in p.wind_zones() {
                world.add_wind(*z);
            }
            for z in p.noise_zones() {
                world.add_noise(*z);
            }
        }
        world
            .set_command(Command::Hold)
            .map_err(|e| e.to_string())?;
        if let Some(r) = previous.and_then(|p| p.route()) {
            world.set_route(r.clone()).map_err(|e| e.to_string())?;
        }
        Ok(world)
    }
}

impl App {
    pub(super) fn draw_settings(&mut self, ctx: FrameContext, mut apply_route: bool) {
        let FrameContext { can_command, .. } = ctx;
        if !is_mouse_button_down(MouseButton::Left) {
            self.settings.dragging = None;
        }
        if self.world.groups().is_empty() && self.world.steps() > 0 {
            self.settings.values[4] = self.world.config().dt.to_string();
        }
        for (i, name) in ["Group", "Flight", "Swarm", "Scene", "Preset", "Examples"]
            .into_iter()
            .enumerate()
        {
            if tab(
                name,
                20.0 + (i % 3) as f32 * 103.0,
                86.0 + (i / 3) as f32 * 42.0,
                94.0,
                self.settings_tab == i,
            ) {
                if self.tool == Tool::Wall && i != 3 {
                    self.finish_tool();
                }
                self.settings_tab = i;
            }
        }
        let fields: &[usize] = match self.settings_tab {
            0 => &[],
            1 => &[3, 4, 9, 10, 11, 12, 13, 16],
            2 => &[5, 6, 7, 8, 14, 15],
            _ => &[],
        };
        if self.settings_tab <= 2 {
            self.draw_group_header();
        }
        for (slot, &i) in fields.iter().enumerate() {
            let x = 20.0 + (slot % 2) as f32 * 156.0;
            let y = 218.0 + (slot / 2) as f32 * 60.0;
            fitted(LABELS[i], x, y, 14.0, 144.0, MUTED);
            if i == 4 && (!self.world.groups().is_empty() || self.world.steps() > 0) {
                fitted(&self.settings.values[i], x, y + 25.0, 16.0, 144.0, MUTED);
            } else {
                self.settings.numeric_input(i, x, y + 6.0, 144.0);
                self.settings.slider(i, x, y + 40.0, ctx.mouse);
            }
        }
        if self.settings_tab == 0 {
            self.draw_groups(ctx);
        }
        if self.settings_tab == 3 {
            let wall = self.tool == Tool::Wall;
            if button(
                if wall { "Cancel [Esc]" } else { "Draw wall" },
                20.0,
                186.0,
                144.0,
                can_command && self.playback.state() == super::PlaybackState::Paused,
                wall,
            ) {
                if wall {
                    self.finish_tool();
                } else {
                    self.choose_tool(Tool::Wall);
                    self.selected = None;
                    self.notice = None;
                }
            }
            fitted("Thickness (m)", 176.0, 190.0, 14.0, 144.0, MUTED);
            widgets::Editbox::new(311, vec2(144.0, 26.0))
                .position(vec2(176.0, 196.0))
                .multiline(false)
                .ui(&mut root_ui(), &mut self.settings.wall_width);
            for (i, (name, choice)) in [
                ("Rectangle [O]", Tool::Rectangle),
                ("Wind [W]", Tool::Wind),
                ("Noise [N]", Tool::Noise),
                ("Route [P]", Tool::Route),
            ]
            .into_iter()
            .enumerate()
            {
                if button(
                    name,
                    20.0 + (i % 2) as f32 * 156.0,
                    236.0 + (i / 2) as f32 * 46.0,
                    144.0,
                    can_command,
                    self.tool == choice,
                ) {
                    self.choose_tool(choice);
                }
            }
            if self.tool == Tool::Wall {
                label(
                    "Drag on the canvas to draw a wall",
                    20.0,
                    346.0,
                    15.0,
                    MUTED,
                );
                return;
            }
            let context = self
                .pending_object
                .as_ref()
                .map(|p| p.object.tool())
                .or_else(|| {
                    self.selected_object
                        .and_then(|id| id.get(&self.world))
                        .map(|o| o.tool())
                })
                .unwrap_or(self.tool);
            for (slot, &i) in ObjectProperties::fields(context).iter().enumerate() {
                let x = 20.0 + (slot % 2) as f32 * 156.0;
                let y = 346.0 + (slot / 2) as f32 * 58.0;
                fitted(OBJECT_LABELS[i], x, y, 14.0, 144.0, MUTED);
                widgets::Editbox::new(300 + i as u64, vec2(144.0, 26.0))
                    .position(vec2(x, y + 6.0))
                    .multiline(false)
                    .ui(&mut root_ui(), &mut self.object_properties.values[i]);
            }
            if let Some(pending) = &mut self.pending_object
                && let Ok(object) =
                    self.object_properties
                        .create(context, pending.object.area().center(), None)
            {
                pending.object = object;
            }
            let button_name = if context == Tool::Route {
                "Save / assign"
            } else {
                "Apply object"
            };
            let has_target = self.pending_object.is_some()
                || self
                    .selected_object
                    .and_then(|id| id.get(&self.world))
                    .is_some();
            if button(
                button_name,
                20.0,
                458.0,
                144.0,
                can_command
                    && if context == Tool::Route {
                        !self.draft_route.is_empty()
                    } else {
                        has_target
                    },
                false,
            ) {
                if context == Tool::Route {
                    apply_route = true;
                } else {
                    let target = self
                        .pending_object
                        .as_ref()
                        .map(|p| (p.id, p.object))
                        .or_else(|| {
                            self.selected_object
                                .and_then(|id| id.get(&self.world).map(|o| (Some(id), o)))
                        });
                    if let Some((id, object)) = target {
                        let updated = self
                            .object_properties
                            .create(context, object.area().center(), None)
                            .and_then(|object| object.apply(&mut self.world, id));
                        match updated {
                            Ok(id) => {
                                self.selected_object = Some(id);
                                self.pending_object = None;
                                self.tool = Tool::Inspect;
                                self.notice = None;
                            }
                            Err(e) => self.notice = Some(e),
                        }
                    }
                }
            }
            if button("Clear objects", 176.0, 458.0, 144.0, can_command, false) {
                match self.world.set_obstacle(None) {
                    Ok(()) => {
                        self.world.clear_fields();
                        self.notice = None;
                        self.selected_object = None;
                        self.pending_object = None;
                    }
                    Err(e) => self.notice = Some(e.to_string()),
                }
            }
        }
        if self.settings_tab == 2 {
            self.draw_path_assignment(ctx);
        }
        if self.settings_tab == 4 {
            self.draw_presets(ctx.area);
        }
        if self.settings_tab == 5 {
            self.draw_examples(ctx.area);
        }
        if self.settings_tab == 1 {
            if button(
                "Apply profile",
                20.0,
                458.0,
                144.0,
                self.can_edit_group(),
                false,
            ) {
                self.apply_profile();
            }
            if button(
                "Revert profile",
                176.0,
                458.0,
                144.0,
                self.selected_group.is_some(),
                false,
            ) && let Some(group) = self.selected_group.and_then(|id| self.world.group(id))
            {
                self.settings.load_profile(group.config());
                self.notice = None;
            }
        }
        if apply_route && !self.draft_route.is_empty() {
            self.save_path();
        }
    }
}
