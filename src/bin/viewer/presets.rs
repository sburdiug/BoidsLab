use super::{
    App, MINT, MUTED, TEXT,
    locale::tr,
    theme::{LINE, button, label, wrapped},
};
use macroquad::{
    prelude::*,
    ui::{root_ui, widgets},
};
use rust_playground::{
    playback::PlaybackState,
    simulation::{Command, Config, Experiment, ScenePreset, Simulation, SpawnConfig},
};
use std::path::Path;

const DEMO_A: &str = include_str!("../../../analysis/experiments/paired-a.boids");
const DEMO_B: &str = include_str!("../../../analysis/experiments/paired-b.boids");

#[derive(Clone, Copy, PartialEq)]
pub(super) enum PresetTab {
    Environment,
    Experiment,
}

const MAPS: [(&str, &str); 4] = [
    (
        "Open field",
        include_str!("../../../analysis/experiments/obstacles/open.swarm"),
    ),
    (
        "Rotated block",
        include_str!("../../../analysis/experiments/obstacles/rotated-block.swarm"),
    ),
    (
        "Staggered blocks",
        include_str!("../../../analysis/experiments/obstacles/staggered-blocks.swarm"),
    ),
    (
        "Narrow gate",
        include_str!("../../../analysis/experiments/obstacles/narrow-gate.swarm"),
    ),
];

impl App {
    pub(super) fn scene_empty(&self) -> bool {
        self.world.groups().is_empty()
            && self.world.paths().is_empty()
            && self.world.obstacles().is_empty()
            && self.world.noise_zones().is_empty()
            && self.world.wind_zones().is_empty()
            && self.pending_object.is_none()
            && self.draft_route.is_empty()
            && self.wall_points.is_empty()
    }

    // A second click on the same button confirms. Leaving the button cancels it.
    pub(super) fn replace_button(&mut self, name: &str, x: f32, y: f32, width: f32) -> bool {
        let rect = Rect::new(x, y, width, 36.);
        let armed = self.confirm_replace == Some(rect);
        let prompt = if name == "New scene" {
            "Clear scene?"
        } else {
            "Replace scene?"
        };
        if !button(
            if armed { prompt } else { name },
            x,
            y,
            width,
            self.playback.state() != PlaybackState::Running,
            armed,
        ) {
            return false;
        }
        if armed || self.scene_empty() {
            self.confirm_replace = None;
            true
        } else {
            self.confirm_replace = Some(rect);
            false
        }
    }

    pub(super) fn open_gather(&mut self, map: usize, area: Rect) -> Result<(), String> {
        if self.playback.state() == PlaybackState::Running {
            return Err("Pause before opening an experiment".into());
        }
        let (name, source) = MAPS[map];
        let config = Config {
            command_weight: self.demo_weight.into(),
            obstacle_weight: if self.demo_avoid { 1. } else { 0. },
            ..Config::default()
        };
        let mut world = Simulation::empty(config).map_err(|e| e.to_string())?;
        ScenePreset::parse(source)?.apply(&mut world)?;
        let spawn = SpawnConfig {
            count: 20,
            center: [-4., 0.],
            radius: 1.,
            seed: 42,
        };
        let goal = Command::Gather {
            center: [12., 0.],
            radius: 1.5,
        };
        world
            .add_group(config, spawn, goal)
            .map_err(|e| e.to_string())?;
        let mut next = Self::from_world(super::Settings::default(), world, self.previous_mouse);
        next.select_group(Some(0));
        next.settings_tab = 5;
        next.demo_avoid = self.demo_avoid;
        next.demo_weight = self.demo_weight;
        next.preset_path.clone_from(&self.preset_path);
        next.recipe_path.clone_from(&self.recipe_path);
        next.target_radius = "1.5".into();
        next.demo_map = Some(name);
        next.fit_scene(area);
        *self = next;
        Ok(())
    }

    fn load_map(&mut self, map: usize, area: Rect) {
        if let Err(e) = self.open_gather(map, area) {
            self.notice = Some(e);
        }
    }

    pub(super) fn save_preset(&mut self) {
        self.preset_status =
            match ScenePreset::capture(&self.world).save_new(self.preset_path.trim()) {
                Ok(()) => "Saved. Groups were not included.".into(),
                Err(e) => format!("Save failed: {e}"),
            };
    }

    pub(super) fn load_preset(&mut self) {
        if self.playback.state() == PlaybackState::Running {
            self.preset_status = "Pause before loading a preset.".into();
            return;
        }
        let result = ScenePreset::load(self.preset_path.trim())
            .and_then(|preset| preset.apply(&mut self.world));
        self.preset_status = match result {
            Ok(()) => {
                self.demo_map = None;
                self.selected_path = None;
                self.selected_object = None;
                self.finish_tool();
                "Loaded. Groups and commands kept.".into()
            }
            Err(e) => format!("Load failed: {e}"),
        };
    }

    pub(super) fn open_experiment(&mut self, experiment: Experiment) -> Result<(), String> {
        if self.playback.state() == PlaybackState::Running {
            return Err("Pause before opening an experiment".into());
        }
        let world = experiment.build()?;
        let mut next = Self::from_world(super::Settings::default(), world, self.previous_mouse);
        next.select_group(Some(0));
        next.settings_tab = 4;
        next.preset_tab = PresetTab::Experiment;
        next.recipe_path.clone_from(&self.recipe_path);
        next.preset_path.clone_from(&self.preset_path);
        next.recipe_steps = experiment.steps.to_string();
        next.experiment_horizon = Some(experiment.steps);
        next.camera = experiment.spawn.center;
        next.preset_status = format!("Loaded {} · {} steps", experiment.name, experiment.steps);
        next.recipe_name = Some(experiment.name);
        *self = next;
        Ok(())
    }

    pub(super) fn open_free_demo(&mut self, text: &str, area: Rect) -> Result<(), String> {
        self.open_experiment(Experiment::parse(text)?)?;
        self.experiment_horizon = None;
        self.settings_tab = 5;
        self.fit_scene(area);
        Ok(())
    }

    pub(super) fn draw_examples(&mut self, area: Rect) {
        let paused = self.playback.state() != PlaybackState::Running;
        label(
            &format!(
                "{}   ·   20 {}   ·   {} 42",
                tr("Gather"),
                tr("agents"),
                tr("Seed")
            ),
            20.,
            196.,
            16.,
            TEXT,
        );
        label("Goal weight", 20., 232., 15., MUTED);
        for (i, w) in [5, 15].into_iter().enumerate() {
            if button(
                &w.to_string(),
                176. + 76. * i as f32,
                208.,
                68.,
                paused,
                self.demo_weight == w,
            ) {
                self.demo_weight = w;
            }
        }
        for (i, name) in ["Avoidance on", "Avoidance off"].into_iter().enumerate() {
            if button(
                name,
                20. + 156. * i as f32,
                252.,
                144.,
                paused,
                self.demo_avoid == (i == 0),
            ) {
                self.demo_avoid = i == 0;
            }
        }
        for (i, (name, _)) in MAPS.iter().copied().enumerate() {
            if self.replace_button(
                name,
                20. + 156. * (i % 2) as f32,
                300. + 44. * (i / 2) as f32,
                144.,
            ) {
                self.load_map(i, area);
            }
        }
        label(
            if paused {
                "Select a map to apply"
            } else {
                "Pause before loading a preset."
            },
            20.,
            402.,
            15.,
            MUTED,
        );
        draw_line(20., 415., 320., 415., 1., LINE);
        label(
            &format!("{}   ·   {} 619", tr("Free Boids"), tr("Seed")),
            20.,
            437.,
            16.,
            TEXT,
        );
        for (i, (name, text)) in [("A  ·  0.10", DEMO_A), ("B  ·  0.15", DEMO_B)]
            .into_iter()
            .enumerate()
        {
            if self.replace_button(
                &format!("{name} {}", tr("m/s")),
                20. + 156. * i as f32,
                448.,
                144.,
            ) && let Err(e) = self.open_free_demo(text, area)
            {
                self.notice = Some(e);
            }
        }
    }

    pub(super) fn draw_presets(&mut self, area: Rect) {
        let paused = self.playback.state() != PlaybackState::Running;
        for (i, (name, tab)) in [
            ("Environment", PresetTab::Environment),
            ("Experiment", PresetTab::Experiment),
        ]
        .into_iter()
        .enumerate()
        {
            if button(
                name,
                20. + i as f32 * 156.,
                184.,
                144.,
                true,
                self.preset_tab == tab,
            ) {
                self.preset_tab = tab;
                self.preset_status.clear();
            }
        }
        match self.preset_tab {
            PresetTab::Experiment => self.draw_recipes(paused, area),
            PresetTab::Environment => self.draw_environment_preset(paused),
        }
        for (i, line) in wrapped(&self.preset_status, 300., 15.)
            .lines()
            .take(4)
            .enumerate()
        {
            label(line, 20., 414. + i as f32 * 20., 15., MINT);
        }
    }

    fn draw_recipes(&mut self, paused: bool, area: Rect) {
        label("Experiment file", 20., 249., 15., MUTED);
        widgets::Editbox::new(401, vec2(300., 28.))
            .position(vec2(20., 257.))
            .multiline(false)
            .ui(&mut root_ui(), &mut self.recipe_path);
        label("Steps to save", 20., 318., 15., MUTED);
        widgets::Editbox::new(402, vec2(144., 28.))
            .position(vec2(176., 298.))
            .multiline(false)
            .ui(&mut root_ui(), &mut self.recipe_steps);
        if button("Save recipe", 20., 342., 144., paused, false) {
            let path = Path::new(self.recipe_path.trim());
            let name = self
                .recipe_name
                .as_deref()
                .or_else(|| path.file_stem().and_then(|s| s.to_str()))
                .unwrap_or("Experiment");
            let result = self
                .recipe_steps
                .trim()
                .parse::<u64>()
                .map_err(|_| "Invalid steps".to_owned())
                .and_then(|steps| Experiment::capture(&self.world, name.to_owned(), steps))
                .and_then(|recipe| recipe.save_new(path));
            self.preset_status = result.map_or_else(
                |e| format!("Save failed: {e}"),
                |()| "Saved start recipe".into(),
            );
        }

        if self.replace_button("Open recipe", 176., 342., 144.) {
            match Experiment::load(self.recipe_path.trim())
                .and_then(|recipe| self.open_experiment(recipe))
            {
                Ok(()) => self.fit_scene(area),
                Err(e) => self.preset_status = format!("Load failed: {e}"),
            }
        }
    }

    fn draw_environment_preset(&mut self, paused: bool) {
        label("Scene preset file", 20., 249., 15., MUTED);
        widgets::Editbox::new(400, vec2(300., 28.))
            .position(vec2(20., 257.))
            .multiline(false)
            .ui(&mut root_ui(), &mut self.preset_path);
        if button("Save new", 20., 300., 144., true, false) {
            self.save_preset();
        }
        if button("Load", 176., 300., 144., paused, false) {
            self.load_preset();
        }
        label("Environment + saved paths", 20., 362., 15., MUTED);
        label("Groups and commands stay", 20., 384., 15., MUTED);
    }
}
