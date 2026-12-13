use super::{
    BG, DEAD, FOOTER, HEADER, MINT, MUTED, PANEL, SELECTED, SURFACE, Settings, TEXT, Tool,
    camera::wheel_steps,
    locale::tr,
    settings::LABELS,
    theme::{LINE, button, fitted, label, tab},
};
use macroquad::{
    prelude::*,
    ui::{root_ui, widgets},
};
use rust_playground::{
    flight3d::{Command, Field, Spawn, Terrain, V, World},
    simulation::{AgentState, Interaction},
};
use std::path::Path;
mod panel;
#[cfg(test)]
mod tests;
mod view;

pub(super) struct Lab {
    world: World,
    meshes: view::Meshes,
    orbit: view::Orbit,
    settings: Settings,
    group: usize,
    target: usize,
    selected: Option<usize>,
    sight: bool,
    isolate: bool,
    running: bool,
    speed: f64,
    elapsed: f64,
    previous: Vec<Vec3>,
    positions: Vec<Vec3>,
    tool: Tool,
    draft: Vec<V>,
    gesture: Option<(V, Vec2)>,
    tab: usize,
    altitude: String,
    radius: String,
    gap: String,
    width: String,
    ceiling: String,
    path: String,
    scale: String,
    y_up: bool,
    field_values: [String; 7],
    notice: String,
    confirm: Option<Rect>,
}

fn number(text: &str) -> Result<f64, String> {
    text.trim()
        .replace(',', ".")
        .parse::<f64>()
        .ok()
        .filter(|v| v.is_finite())
        .ok_or_else(|| "invalid number".into())
}

impl Lab {
    pub(super) fn demo() -> Self {
        Self::new(World::demo())
    }

    fn new(world: World) -> Self {
        let altitude = world.terrain().map_or(2., |t| t.max.z + 1.5);
        let mut lab = Self {
            orbit: view::Orbit::fit(&world),
            meshes: view::meshes(&world),
            ceiling: world.ceiling().to_string(),
            world,
            settings: Settings::default(),
            group: 0,
            target: 1,
            selected: None,
            sight: false,
            isolate: false,
            running: false,
            speed: 1.,
            elapsed: 0.,
            previous: vec![],
            positions: vec![],
            tool: Tool::Inspect,
            draft: vec![],
            gesture: None,
            tab: 0,
            altitude: format!("{altitude:.3}"),
            radius: "1.6".into(),
            gap: "0.7".into(),
            width: "1.5".into(),
            path: "assets/plain.obj".into(),
            scale: "1".into(),
            y_up: true,
            field_values: ["4", "4", "3", "0", "0", "0.5", "0.03"].map(String::from),
            notice: String::new(),
            confirm: None,
        };
        if !lab.world.groups().is_empty() {
            lab.select_group(0);
            lab.altitude = "1.6".into();
        } else {
            lab.tool = Tool::AddAgents;
            lab.settings.values[2] = "1.2".into();
        }
        lab
    }

    fn select_group(&mut self, id: usize) {
        self.group = id;
        self.target = (id + 1) % self.world.groups().len().max(1);
        self.selected = None;
        self.choose(Tool::Inspect);
        if let Some(g) = self.world.groups().get(id) {
            self.settings.load_profile(g.config);
            self.settings.values[0] = g.spawn.count.to_string();
            self.settings.values[1] = g.spawn.seed.to_string();
            self.settings.values[2] = g.spawn.radius.to_string();
            match g.command {
                Command::Gather { radius, .. } => self.radius = radius.to_string(),
                Command::Route { width, .. } => self.width = width.to_string(),
                Command::Spread(gap) => self.gap = gap.to_string(),
                _ => {}
            }
        }
    }

    fn import_obj(&mut self) -> Result<(), String> {
        let path = Path::new(self.path.trim().trim_matches('"'));
        let terrain = Terrain::load(path, self.y_up, number(&self.scale)?)
            .map_err(|e| format!("Load failed: {e}"))?;
        let mut lab = Lab::new(World::new(Some(terrain)));
        lab.path = self.path.clone();
        lab.y_up = self.y_up;
        lab.scale = self.scale.clone();
        lab.notice = "Click the starting center".into();
        *self = lab;
        Ok(())
    }

    pub(super) fn pause(&mut self) {
        self.running = false;
        self.elapsed = 0.;
        self.previous.clear();
        self.gesture = None;
    }

    fn choose(&mut self, tool: Tool) {
        self.tool = tool;
        self.draft.clear();
        self.gesture = None;
        self.notice.clear();
        if tool == Tool::AddAgents {
            self.tab = 0;
        }
        if matches!(tool, Tool::Noise | Tool::Wind) {
            self.tab = 4;
        }
    }

    fn command(&mut self, cmd: Command) -> Result<(), String> {
        self.world.command(self.group, cmd)?;
        self.choose(Tool::Inspect);
        Ok(())
    }

    fn field(&self, center: V) -> Result<Field, String> {
        let v = |i: usize| number(&self.field_values[i]);
        Ok(Field {
            center,
            size: V::new(v(0)?, v(1)?, v(2)?),
            wind: if self.tool == Tool::Wind {
                V::new(v(3)?, v(4)?, v(5)?)
            } else {
                V::ZERO
            },
            noise: if self.tool == Tool::Noise { v(6)? } else { 0. },
        })
    }

    fn place(&mut self, p: V) -> Result<(), String> {
        match self.tool {
            Tool::AddAgents => {
                if self.running {
                    return Err("Pause before adding a group".into());
                }
                let s = self.settings.spawn([p.x, p.y])?;
                let id = self.world.add_group(
                    self.settings.config()?,
                    Spawn {
                        center: p,
                        count: s.count,
                        seed: s.seed,
                        radius: s.radius,
                    },
                )?;
                self.select_group(id);
                self.notice = "Free Boids".into();
            }
            Tool::Wind | Tool::Noise => {
                self.world.add_field(self.field(p)?)?;
                self.choose(Tool::Inspect);
            }
            Tool::Route => {
                if self.draft.last().is_some_and(|&q| self.world.enclosed(q)) {
                    return Err("Only the last point can be inside an obstacle".into());
                }
                if !self
                    .world
                    .fits(p, self.world.groups()[self.group].config.body_radius)
                    && (self.draft.is_empty() || !self.world.enclosed(p))
                {
                    return Err("Check target, altitude or spacing".into());
                }
                self.draft.push(p);
            }
            Tool::Follow => {
                let command = Command::Gather {
                    center: p,
                    radius: number(&self.radius)?,
                };
                if self.world.groups()[self.group].command != command {
                    self.world.command(self.group, command)?;
                }
            }
            _ => {}
        }
        Ok(())
    }

    fn finish_gesture(&mut self, start: V, p: V, drag: bool) -> Result<(), String> {
        let spread = self.tool == Tool::Spread;
        let size = if drag && self.tool != Tool::Fly {
            start.distance(p)
        } else {
            number(if spread { &self.gap } else { &self.radius })?
        };
        let target = if self.tool == Tool::Fly { p } else { start };
        self.command(if spread {
            Command::Spread(size)
        } else {
            Command::Gather {
                center: target,
                radius: size,
            }
        })?;
        if spread {
            self.gap = size.to_string();
        } else {
            self.radius = size.to_string();
        }
        Ok(())
    }

    fn finish_route(&mut self) -> Result<(), String> {
        self.command(Command::Route {
            points: self.draft.clone(),
            width: number(&self.width)?,
        })
    }

    fn inspect(&mut self, i: usize) {
        let g = self.world.agents()[i].group;
        if g != self.group {
            self.select_group(g);
        }
        self.selected = Some(i);
        self.tab = 5;
    }

    fn change_z(&mut self, amount: f64) {
        let z = number(&self.altitude).unwrap_or(0.);
        self.altitude = format!(
            "{:.3}",
            (z + amount).clamp(self.world.floor(), self.world.ceiling())
        );
    }

    fn input(
        &mut self,
        area: Rect,
        mouse: Vec2,
        cam: &Camera3D,
        cursor: Option<V>,
    ) -> Result<(), String> {
        if is_key_pressed(KeyCode::Escape) {
            root_ui().clear_input_focus();
            self.choose(Tool::Inspect);
            self.selected = None;
        }
        if is_key_pressed(KeyCode::F11) && !self.world.agents().is_empty() {
            self.inspect(self.selected.map_or(0, |i| i + 1) % self.world.agents().len());
        }
        if is_key_pressed(KeyCode::F9) {
            self.sight = !self.sight;
        }
        let over = area.contains(mouse);
        if over {
            if is_key_pressed(KeyCode::A) && !self.running {
                self.choose(Tool::AddAgents);
            }
            if is_key_pressed(KeyCode::I) {
                self.choose(Tool::Inspect);
            }
            if !self.world.groups().is_empty() {
                for (key, tool) in [
                    (KeyCode::P, Tool::Route),
                    (KeyCode::G, Tool::Gather),
                    (KeyCode::V, Tool::Fly),
                    (KeyCode::L, Tool::Follow),
                ] {
                    if is_key_pressed(key) {
                        self.choose(tool);
                    }
                }
                if is_key_pressed(KeyCode::B) {
                    self.choose(Tool::Spread);
                }
            }
            if self.tool == Tool::Route {
                if is_key_pressed(KeyCode::Backspace) {
                    self.draft.pop();
                }
                if is_key_pressed(KeyCode::Enter) {
                    self.finish_route()?;
                }
            }
            if is_mouse_button_pressed(MouseButton::Left) {
                root_ui().clear_input_focus();
                self.notice.clear();
                if self.tool == Tool::Inspect {
                    self.selected = None;
                    if let Some(i) = self.pick(cam, area, mouse) {
                        self.inspect(i);
                    }
                } else {
                    let p = cursor.ok_or("Move camera above placement altitude")?;
                    if matches!(
                        self.tool,
                        Tool::Fly | Tool::Gather | Tool::Spread | Tool::Follow
                    ) {
                        self.gesture = Some((p, mouse));
                    }
                    self.place(p)?;
                }
            } else if self.gesture.is_some()
                && self.tool == Tool::Follow
                && is_mouse_button_down(MouseButton::Left)
                && let Some(p) = cursor
            {
                self.place(p)?;
                self.notice.clear();
            }
        }
        if !is_mouse_button_down(MouseButton::Left)
            && let Some((start, origin)) = self.gesture.take()
        {
            if self.tool == Tool::Follow {
                self.choose(Tool::Inspect);
            } else if let Some(p) = cursor {
                self.finish_gesture(start, p, origin.distance(mouse) > 5.)?;
            }
        }
        Ok(())
    }

    fn advance(&mut self, seconds: f64) {
        if self.running {
            self.elapsed += seconds * self.speed;
            let begin = std::time::Instant::now();
            for _ in 0..8 {
                if self.elapsed < self.world.dt() {
                    break;
                }
                self.previous.clear();
                self.previous
                    .extend(self.world.agents().iter().map(|a| a.position.as_vec3()));
                self.world.step();
                self.elapsed -= self.world.dt();
                if begin.elapsed().as_millis() > 12 {
                    break;
                }
            }
        }
        let alpha = (self.elapsed / self.world.dt()).min(1.) as f32;
        self.positions.clear();
        for (i, a) in self.world.agents().iter().enumerate() {
            let mut p = a.position.as_vec3();
            if self.running
                && a.state != AgentState::Terminated
                && let Some(&prev) = self.previous.get(i)
            {
                p = prev.lerp(p, alpha);
            }
            self.positions.push(p);
        }
    }

    pub(super) fn frame(&mut self, area: Rect) {
        let mouse = Vec2::from(mouse_position());
        if is_mouse_button_pressed(MouseButton::Left) && mouse.x >= PANEL {
            root_ui().clear_input_focus();
        }
        if self.confirm.is_some_and(|rect| !rect.contains(mouse)) || is_key_pressed(KeyCode::Escape)
        {
            self.confirm = None;
        }
        if let Some(path) = get_dropped_files().first().and_then(|f| f.path.as_ref()) {
            self.pause();
            self.tab = 3;
            self.path = path.to_string_lossy().into_owned();
            self.notice = "Check axis and scale, then import".into();
            self.confirm = None;
        }
        if let Err(e) = self.controls(area) {
            self.notice = e;
        }
        if let Err(e) = self.sidebar() {
            self.notice = e;
        }
        self.advance(get_frame_time() as f64);
        let mut scroll = wheel_steps(mouse_wheel().1) as f32;
        if area.contains(mouse)
            && (is_key_down(KeyCode::LeftShift) || is_key_down(KeyCode::RightShift))
            && scroll != 0.
        {
            self.change_z(scroll as f64 * 0.25);
            scroll = 0.;
        }
        let cam = self.orbit.update(area, mouse, scroll);
        let cursor = number(&self.altitude)
            .ok()
            .filter(|_| area.contains(mouse))
            .and_then(|z| view::plane(&cam, area, mouse, z));
        if let Err(e) = self.input(area, mouse, &cam, cursor) {
            self.notice = e;
        }
        self.paint(&cam, area, cursor);
        self.footer(area);
    }
}
