use super::{
    App, MUTED, TEXT,
    theme::{button, label},
};
use macroquad::{
    prelude::*,
    ui::{root_ui, widgets},
};
use rust_playground::{
    playback::PlaybackState,
    simulation::{Experiment, ScenePreset},
};
use std::path::Path;

const DEMO_A: &str = include_str!("../../../analysis/experiments/paired-a.boids");
const DEMO_B: &str = include_str!("../../../analysis/experiments/paired-b.boids");

impl App {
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
        next.recipe_tab = true;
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

    fn draw_recipes(&mut self, paused: bool) {
        label("Experiment file", 16.0, 333.0, 16.0, MUTED);
        widgets::Editbox::new(401, vec2(268.0, 24.0))
            .position(vec2(16.0, 338.0))
            .multiline(false)
            .ui(&mut root_ui(), &mut self.recipe_path);
        label("Steps to save", 16.0, 387.0, 16.0, MUTED);
        widgets::Editbox::new(402, vec2(128.0, 24.0))
            .position(vec2(156.0, 367.0))
            .multiline(false)
            .ui(&mut root_ui(), &mut self.recipe_steps);
        if button("Save recipe", 16.0, 399.0, 128.0, paused, false) {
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
        if button("Open recipe", 156.0, 399.0, 128.0, paused, false)
            && let Err(e) = Experiment::load(self.recipe_path.trim())
                .and_then(|recipe| self.open_experiment(recipe))
        {
            self.preset_status = format!("Load failed: {e}");
        }
        for (i, (name, text)) in [("Demo A", DEMO_A), ("Demo B", DEMO_B)]
            .into_iter()
            .enumerate()
        {
            if button(name, 16.0 + i as f32 * 140.0, 442.0, 128.0, paused, false)
                && let Err(e) =
                    Experiment::parse(text).and_then(|recipe| self.open_experiment(recipe))
            {
                self.preset_status = format!("Load failed: {e}");
            }
        }
    }

    pub(super) fn draw_presets(&mut self) {
        let paused = self.playback.state() != PlaybackState::Running;
        for (i, name) in ["Environment", "Experiment"].into_iter().enumerate() {
            if button(
                name,
                16.0 + i as f32 * 140.0,
                282.0,
                128.0,
                true,
                self.recipe_tab == (i == 1),
            ) {
                self.recipe_tab = i == 1;
                self.preset_status.clear();
            }
        }
        if self.recipe_tab {
            self.draw_recipes(paused);
        } else {
            self.draw_environment_preset(paused);
        }
        for (i, line) in self.preset_status.as_bytes().chunks(30).take(3).enumerate() {
            label(
                &String::from_utf8_lossy(line),
                16.0,
                500.0 + i as f32 * 19.0,
                15.0,
                TEXT,
            );
        }
    }

    fn draw_environment_preset(&mut self, paused: bool) {
        label("Scene preset file", 16.0, 333.0, 16.0, MUTED);
        widgets::Editbox::new(400, vec2(268.0, 26.0))
            .position(vec2(16.0, 339.0))
            .multiline(false)
            .ui(&mut root_ui(), &mut self.preset_path);
        if button("Save new", 16.0, 381.0, 128.0, true, false) {
            self.save_preset();
        }
        if button("Load", 156.0, 381.0, 128.0, paused, false) {
            self.load_preset();
        }
        label("Environment + saved paths", 16.0, 435.0, 15.0, MUTED);
        label("Groups and commands stay", 16.0, 457.0, 15.0, MUTED);
    }
}
