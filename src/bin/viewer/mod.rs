use macroquad::{prelude::*, ui::root_ui};
use rust_playground::{
    playback::{Playback, PlaybackState},
    simulation::Simulation,
};
mod camera;
mod canvas;
mod controls;
mod flight;
mod glyphs;
mod groups;
mod input;
mod inspectors;
mod locale;
mod objects;
mod placement;
mod presets;
mod settings;
#[cfg(test)]
mod tests;
mod theme;
mod wall;
use glyphs::movement_direction;
use objects::{ObjectId, ObjectProperties, PendingObject};
use settings::Settings;
use theme::skin;
pub(crate) use theme::window_conf;

const PANEL: f32 = 340.0;
const HEADER: f32 = 136.0;
const FOOTER: f32 = 66.0;
const BG: Color = Color::from_rgba(16, 24, 35, 255);
const SURFACE: Color = Color::from_rgba(24, 35, 50, 255);
const TEXT: Color = Color::from_rgba(236, 243, 252, 255);
const MUTED: Color = Color::from_rgba(165, 182, 202, 255);
const MINT: Color = Color::from_rgba(87, 226, 184, 255);
const ARRIVED: Color = MINT;
const DEAD: Color = Color::from_rgba(255, 125, 145, 255);
const SELECTED: Color = Color::from_rgba(255, 211, 112, 255);
#[derive(Clone, Copy, PartialEq)]
enum Tool {
    Inspect,
    AddAgents,
    Fly,
    Gather,
    Spread,
    Follow,
    Rectangle,
    Wall,
    Wind,
    Noise,
    Route,
}

#[derive(Clone, Copy)]
struct Marker {
    position: [f64; 2],
    direction: Vec2,
}

pub(crate) struct App {
    flight: Option<flight::Lab>,
    in_3d: bool,
    selected_group: Option<usize>,
    interaction_target: usize,
    selected_path: Option<usize>,
    rectangle_draft: Option<placement::RectangleDraft>,
    settings: Settings,
    world: Simulation,
    playback: Playback,
    settings_tab: usize,
    object_properties: ObjectProperties,
    preset_path: String,
    preset_status: String,
    preset_tab: presets::PresetTab,
    confirm_replace: Option<Rect>,
    demo_weight: u8,
    demo_map: Option<&'static str>,
    demo_avoid: bool,
    recipe_path: String,
    recipe_name: Option<String>,
    recipe_steps: String,
    experiment_horizon: Option<u64>,
    selected_object: Option<ObjectId>,
    pending_object: Option<PendingObject>,
    draft_route: Vec<[f64; 2]>,
    wall_points: Vec<[f64; 2]>,
    markers: Vec<Marker>,
    camera: [f64; 2],
    zoom: f64,
    zoom_steps: f64,
    tool: Tool,
    gesture: Option<[f64; 2]>,
    flight_guide: Option<([f64; 2], [f64; 2])>,
    target_radius: String,
    route_width: String,
    spread_spacing: String,
    notice: Option<String>,
    selected: Option<usize>,
    neighbors: bool,
    explain_flock: bool,
    error: Option<String>,
    navigation: bool,
    previous_mouse: Vec2,
}

#[derive(Clone, Copy)]
struct FrameContext {
    area: Rect,
    mouse: Vec2,
    on_canvas: bool,
    can_command: bool,
}

impl App {
    pub(crate) fn new() -> Result<Self, String> {
        let settings = Settings::default();
        let world = Simulation::empty(settings.config()?).map_err(|e| e.to_string())?;
        let skin = skin();
        root_ui().push_skin(&skin);
        Ok(Self::from_world(
            settings,
            world,
            Vec2::from(mouse_position()),
        ))
    }
    fn from_world(settings: Settings, world: Simulation, previous_mouse: Vec2) -> Self {
        let markers = vec![
            Marker {
                position: [0.0; 2],
                direction: vec2(0.0, -1.0)
            };
            world.agents().len()
        ];
        Self {
            flight: None,
            in_3d: false,
            selected_group: None,
            interaction_target: 0,
            selected_path: None,
            rectangle_draft: None,
            settings,
            world,
            markers,
            playback: Playback::default(),
            settings_tab: 0,
            object_properties: ObjectProperties::default(),
            preset_path: "scene.swarm".into(),
            preset_status: String::new(),
            preset_tab: presets::PresetTab::Environment,
            confirm_replace: None,
            demo_weight: 15,
            demo_map: None,
            demo_avoid: true,
            recipe_path: "experiment.boids".into(),
            recipe_name: None,
            recipe_steps: "600".into(),
            experiment_horizon: None,
            selected_object: None,
            pending_object: None,
            draft_route: Vec::new(),
            wall_points: Vec::new(),
            camera: [0.0; 2],
            zoom: 80.0,
            zoom_steps: 0.0,
            tool: Tool::Inspect,
            gesture: None,
            flight_guide: None,
            target_radius: "1".to_owned(),
            route_width: "2".to_owned(),
            spread_spacing: "0.6".to_owned(),
            notice: None,
            selected: None,
            neighbors: true,
            explain_flock: false,
            error: None,
            navigation: true,
            previous_mouse,
        }
    }
    pub(crate) fn frame(&mut self, pointer: usize) {
        let mut stroke = wall::Stroke::default();
        macroquad::input::utils::repeat_all_miniquad_input(&mut stroke, pointer);
        macroquad::miniquad::window::set_mouse_cursor(macroquad::miniquad::CursorIcon::Default);
        clear_background(BG);
        let language = Rect::new(screen_width() - 108.0, screen_height() - 48.0, 94.0, 36.0);
        let language_button = || {
            if theme::button(
                if locale::ukrainian() {
                    "УКР / EN"
                } else {
                    "EN / УКР"
                },
                language.x,
                language.y,
                language.w,
                true,
                false,
            ) {
                locale::toggle();
            }
        };
        if screen_width() < 1000.0 || screen_height() < 688.0 {
            if let Some(lab) = &mut self.flight {
                lab.pause();
            }
            self.wall_points.clear();
            if self.playback.state() == PlaybackState::Running {
                self.playback.toggle();
            }
            theme::fitted(
                "Simulation paused. Resize the window to at least 1000 x 688.",
                25.0,
                55.0,
                22.0,
                screen_width() - 50.0,
                TEXT,
            );
            language_button();
            return;
        }
        let area = Rect::new(
            PANEL,
            HEADER,
            screen_width() - PANEL,
            screen_height() - HEADER - FOOTER,
        );
        if self.in_3d {
            self.flight
                .get_or_insert_with(flight::Lab::demo)
                .frame(area);
            self.dimension_button();
            language_button();
            return;
        }
        let mouse = Vec2::from(mouse_position());
        if self.confirm_replace.is_some_and(|r| !r.contains(mouse))
            || is_key_pressed(KeyCode::Escape)
            || self.playback.state() == PlaybackState::Running
        {
            self.confirm_replace = None;
        }
        let inspector = self.selected.is_some()
            || self.selected_object.is_some()
            || self.pending_object.is_some();
        let card = inspectors::card_rect(
            area,
            self.explain_flock
                && self.selected.is_some()
                && self.pending_object.is_none()
                && self.selected_object.is_none(),
        );
        let ctx = FrameContext {
            area,
            mouse,
            on_canvas: area.contains(mouse) && !(inspector && card.contains(mouse)),
            can_command: self.playback.state() != PlaybackState::Stopped && self.error.is_none(),
        };
        let apply_route = self.handle_input(ctx);
        self.wall_input(ctx, stroke);
        let restart = self.draw_playback(area);
        self.draw_settings(ctx, apply_route);
        self.draw_commands(ctx, restart);
        self.sync_markers();
        for (id, ((marker, position), agent)) in self
            .markers
            .iter_mut()
            .zip(self.playback.interpolated_positions(&self.world))
            .zip(self.world.agents())
            .enumerate()
        {
            marker.position = if self.explain_flock && self.selected == Some(id) {
                agent.position()
            } else {
                position
            };
            marker.direction = movement_direction(marker.direction, agent.velocity());
        }
        // Keep panned paths, labels and obstacles inside the canvas.
        let mut view = Camera2D::from_display_rect(area);
        view.zoom.y = -view.zoom.y;
        let pixels = |v: f32| (v * screen_dpi_scale()).round() as i32;
        view.viewport = Some((
            pixels(area.x),
            pixels(FOOTER),
            pixels(area.w),
            pixels(area.h),
        ));
        set_camera(&view);
        self.draw_canvas(ctx);
        self.draw_wall(ctx);
        set_default_camera();
        self.draw_overlays(ctx);
        self.dimension_button();
        language_button();
        self.advance_playback(get_frame_time() as f64);
    }

    fn dimension_button(&mut self) {
        if theme::button(
            if self.in_3d {
                "Back to 2D"
            } else {
                "3D · Experimental"
            },
            screen_width() - 304.,
            screen_height() - 48.,
            186.,
            true,
            self.in_3d,
        ) {
            self.toggle_dimension();
            self.previous_mouse = mouse_position().into();
            root_ui().clear_input_focus();
        }
    }

    fn toggle_dimension(&mut self) {
        if self.playback.state() == PlaybackState::Running {
            self.playback.toggle();
        }
        if let Some(lab) = &mut self.flight {
            lab.pause();
        }
        self.in_3d = !self.in_3d;
    }

    fn advance_playback(&mut self, elapsed: f64) {
        // A file's requested endpoint is a reproducible pause, not a hard stop.
        let limit = self
            .experiment_horizon
            .filter(|&end| self.world.steps() < end)
            .unwrap_or(u64::MAX);
        if let Err(e) = self.playback.frame_until(elapsed, &mut self.world, limit) {
            self.error = Some(e.to_string());
        }
    }
}
