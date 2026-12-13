use super::{
    App, FrameContext, MINT, MUTED, Marker, SELECTED, TEXT, Tool,
    locale::tr,
    theme::{button, fitted, label},
};
use macroquad::prelude::*;
use rust_playground::{
    playback::PlaybackState,
    simulation::{Command, Interaction, Route, Simulation},
};

impl App {
    pub(super) fn new_scene(&mut self) {
        match self
            .settings
            .config()
            .and_then(|c| Simulation::empty(c).map_err(|e| e.to_string()))
        {
            Ok(world) => {
                self.world = world;
                self.experiment_horizon = None;
                self.recipe_name = None;
                self.demo_map = None;
                self.preset_status.clear();
                self.settings_tab = 0;
                self.playback.reset();
                self.markers.clear();
                self.select_group(None);
                self.interaction_target = 0;
                self.selected_path = None;
                self.draft_route.clear();
                self.error = None;
                self.notice = None;
                self.finish_tool();
            }
            Err(e) => self.notice = Some(e),
        }
    }
    pub(super) fn choose_tool(&mut self, tool: Tool) {
        if tool == Tool::Wall {
            self.selected = None;
        }
        self.wall_points.clear();
        self.tool = tool;
        if tool == Tool::Route {
            self.settings_tab = 2;
        }
        if tool == Tool::AddAgents {
            self.settings_tab = 0;
        }
        self.gesture = None;
        self.pending_object = None;
        self.rectangle_draft = None;
        self.selected_object = None;
        self.draft_route.clear();
    }
    pub(super) fn finish_tool(&mut self) {
        self.wall_points.clear();
        self.draft_route.clear();
        self.tool = Tool::Inspect;
        self.gesture = None;
        self.pending_object = None;
        self.rectangle_draft = None;
    }
    pub(super) fn select_group(&mut self, id: Option<usize>) {
        self.selected_group = id.filter(|&id| self.world.group(id).is_some());
        if let Some(g) = self.selected_group.and_then(|id| self.world.group(id)) {
            self.settings.load(g);
            if let Some(r) = g.route() {
                self.route_width = r.width().to_string();
            }
        }
        self.selected = None;
        self.selected_object = None;
        self.flight_guide = None;
    }
    pub(super) fn command_group(&mut self, command: Command) -> Result<(), String> {
        let id = self.selected_group.ok_or("Select a group first")?;
        self.world
            .set_group_command(id, command)
            .map_err(|e| e.to_string())
    }
    pub(super) fn can_edit_group(&self) -> bool {
        self.playback.state() == PlaybackState::Paused
            && self
                .selected_group
                .is_some_and(|id| self.world.group(id).is_some())
    }
    pub(super) fn remove_selected_group(&mut self) {
        if !self.can_edit_group() {
            self.notice = Some("Pause and select a group to remove it".into());
            return;
        }
        let id = self.selected_group.unwrap();
        let range = self.world.group(id).unwrap().agent_range();
        match self.world.remove_group(id) {
            Ok(()) => {
                self.markers.drain(range);
                self.demo_map = None;
                self.select_group(None);
                self.interaction_target = 0;
                self.finish_tool();
                self.notice = Some("Group deleted".into());
                self.error = None;
            }
            Err(e) => self.notice = Some(e.to_string()),
        }
    }
    fn respawn_selected_group(&mut self) {
        if !self.can_edit_group() {
            self.notice = Some("Pause and select a group to respawn it".into());
            return;
        }
        let id = self.selected_group.unwrap();
        let group = self.world.group(id).unwrap();
        if !group.is_seeded() {
            self.notice = Some("Only seeded groups can respawn".into());
            return;
        }
        let result = (|| {
            let config = self.settings.config()?;
            let spawn = self.settings.spawn(group.spawn().center)?;
            // Validate placement, command and both directions of each policy on a copy.
            let mut next = self.world.clone();
            next.remove_group(id).map_err(|e| e.to_string())?;
            let command = if group.route().is_some() {
                Command::Hold
            } else {
                group.command()
            };
            let new_id = next
                .add_group(config, spawn, command)
                .map_err(|e| e.to_string())?;
            if let Some(route) = group.route() {
                next.set_group_route(new_id, route.clone())
                    .map_err(|e| e.to_string())?;
            }
            let remap = |i| {
                if i == id {
                    new_id
                } else {
                    i - usize::from(i > id)
                }
            };
            for source in self.world.groups() {
                for &(target, mode) in source.interactions() {
                    if source.id() == id || target == id {
                        next.set_interaction(remap(source.id()), remap(target), mode)
                            .map_err(|e| e.to_string())?;
                    }
                }
            }
            Ok::<_, String>((next, new_id, remap(self.interaction_target)))
        })();
        match result {
            Ok((next, new_id, target)) => {
                self.markers.drain(group.agent_range());
                self.world = next;
                self.sync_markers();
                self.select_group(Some(new_id));
                self.interaction_target = target;
                self.finish_tool();
                self.error = None;
                self.notice = Some("Group respawned at start".into());
            }
            Err(e) => self.notice = Some(e),
        }
    }
    pub(super) fn apply_profile(&mut self) {
        if !self.can_edit_group() {
            self.notice = Some("Pause and select a group to edit its profile".into());
            return;
        }
        let result = (|| {
            let id = self.selected_group.ok_or("Select a group first")?;
            let config = self.settings.config()?;
            self.world
                .set_group_config(id, config)
                .map_err(|e| e.to_string())
        })();
        match result {
            Ok(()) => {
                self.notice =
                    Some("Applied to current state. Restart reuses seed with this profile.".into());
                self.error = None;
            }
            Err(e) => self.notice = Some(e),
        }
    }
    pub(super) fn add_group_at(&mut self, center: [f64; 2]) {
        let result = (|| {
            let config = self.settings.config()?;
            let spawn = self.settings.spawn(center)?;
            if self.world.groups().is_empty()
                && self.world.steps() == 0
                && config.dt != self.world.config().dt
            {
                let mut next = self.world.clone();
                next.set_time_step_before_start(config.dt)
                    .map_err(|e| e.to_string())?;
                let id = next
                    .add_group(config, spawn, Command::Flock)
                    .map_err(|e| e.to_string())?;
                self.world = next;
                return Ok(id);
            }
            self.world
                .add_group(config, spawn, Command::Flock)
                .map_err(|e| e.to_string())
        })();
        match result {
            Ok(id) => {
                self.select_group(Some(id));
                self.sync_markers();
                self.notice = None;
                self.finish_tool();
            }
            Err(e) => self.notice = Some(e),
        }
    }
    pub(super) fn sync_markers(&mut self) {
        for a in &self.world.agents()[self.markers.len().min(self.world.agents().len())..] {
            self.markers.push(Marker {
                position: a.position(),
                direction: super::glyphs::movement_direction(vec2(0.0, -1.0), a.velocity()),
            });
        }
        self.markers.truncate(self.world.agents().len());
    }
    pub(super) fn save_path(&mut self) {
        let result = self
            .route_width
            .trim()
            .parse::<f64>()
            .map_err(|_| "Invalid corridor width".to_owned())
            .and_then(|w| Route::new(self.draft_route.clone(), w * 0.5).map_err(|e| e.to_string()));
        match result {
            Ok(route) => {
                let path = self.world.add_path(route);
                self.selected_path = Some(path);
                self.draft_route.clear();
                self.notice = None;
                if let Some(g) = self.selected_group
                    && let Err(e) = self.world.assign_path(g, path)
                {
                    self.notice = Some(format!("Path saved; assignment failed: {e}"));
                }
                self.flight_guide = None;
                self.finish_tool();
            }
            Err(e) => self.notice = Some(e),
        }
    }
    pub(super) fn draw_group_header(&self) {
        if let Some(g) = self.selected_group.and_then(|id| self.world.group(id)) {
            let [r, g_color, b, a] = g.color();
            draw_circle(26.0, 186.0, 6.0, Color::from_rgba(r, g_color, b, a));
            let group = format!("{} {}", tr("Group"), g.id());
            if self.playback.state() == PlaybackState::Running {
                fitted(&group, 42.0, 192.0, 17.0, 78.0, TEXT);
                fitted(
                    "Pause [F5] to edit or delete",
                    130.0,
                    192.0,
                    14.0,
                    190.0,
                    SELECTED,
                );
            } else {
                fitted(
                    &format!("{group}   ·   {} {}", tr("Agents"), g.agent_range().len()),
                    42.0,
                    192.0,
                    17.0,
                    278.0,
                    TEXT,
                );
            }
        } else if self.world.groups().is_empty() && self.settings_tab == 0 {
            label("New group", 20., 200., 18., TEXT);
        } else {
            label("No group selected", 20.0, 192.0, 17.0, MUTED);
        }
    }
    pub(super) fn draw_groups(&mut self, ctx: FrameContext) {
        let n = self.world.groups().len();
        if n > 0 && button("Prev", 20.0, 206.0, 94.0, true, false) {
            let id = self
                .selected_group
                .map_or(n - 1, |id| if id == 0 { n - 1 } else { id - 1 });
            self.select_group(Some(id));
        }
        if n > 0 && button("Next", 123.0, 206.0, 94.0, true, false) {
            let id = self.selected_group.map_or(0, |id| (id + 1) % n);
            self.select_group(Some(id));
        }
        if n > 0
            && button(
                "None",
                226.0,
                206.0,
                94.0,
                self.selected_group.is_some(),
                false,
            )
        {
            self.select_group(None);
        }
        let y = if n == 0 { 232. } else { 265. };
        for (i, name) in ["Agents", "Seed", "Radius (m)"].into_iter().enumerate() {
            let x = 20.0 + i as f32 * 103.0;
            fitted(name, x, y, 15.0, 94.0, MUTED);
            self.settings.numeric_input(i, x, y + 6., 94.0);
        }
        if button(
            "Add [A]",
            20.0,
            y + 42.,
            if n == 0 { 300. } else { 94. },
            ctx.can_command,
            self.tool == Tool::AddAgents,
        ) {
            self.choose_tool(Tool::AddAgents);
        }
        if n == 0 {
            if self.tool == Tool::AddAgents {
                label("Click the starting center", 20., 338., 15., MINT);
            }
            return;
        }
        if button("Respawn", 123.0, 307.0, 94.0, self.can_edit_group(), false) {
            self.respawn_selected_group();
        }
        if button("Delete", 226.0, 307.0, 94.0, self.can_edit_group(), false) {
            self.remove_selected_group();
            return;
        }
        if n > 1
            && let Some(source) = self.selected_group
        {
            self.interaction_target %= n;
            if self.interaction_target == source {
                self.interaction_target = (source + 1) % n;
            }
            if button(
                &format!("To group {} >", self.interaction_target),
                20.0,
                355.0,
                300.0,
                true,
                false,
            ) {
                self.interaction_target = (self.interaction_target + 1) % n;
                if self.interaction_target == source {
                    self.interaction_target = (source + 1) % n;
                }
            }
            let current = self
                .world
                .interaction(source, self.interaction_target)
                .unwrap();
            for (i, (name, mode)) in [
                ("React", Interaction::React),
                ("Avoid", Interaction::Avoid),
                ("Ignore", Interaction::Ignore),
            ]
            .into_iter()
            .enumerate()
            {
                if button(
                    name,
                    20.0 + i as f32 * 103.0,
                    401.0,
                    94.0,
                    self.can_edit_group(),
                    current == mode,
                ) {
                    match self
                        .world
                        .set_interaction(source, self.interaction_target, mode)
                    {
                        Ok(()) => self.notice = None,
                        Err(e) => self.notice = Some(e.to_string()),
                    }
                }
            }
        }
        if self.selected_group.is_some() {
            let y = if n > 1 { 462.0 } else { 368.0 };
            fitted(
                "Edit profile in Flight or Swarm",
                20.0,
                y,
                15.0,
                300.0,
                MUTED,
            );
            fitted(
                "Respawn uses the initial center",
                20.0,
                y + 23.0,
                15.0,
                300.0,
                MUTED,
            );
        }
    }
    pub(super) fn draw_path_assignment(&mut self, ctx: FrameContext) {
        let n = self.world.paths().len();
        if button(
            &format!(
                "Path {} / {n}",
                self.selected_path.map_or("-".into(), |id| id.to_string())
            ),
            20.0,
            410.0,
            144.0,
            n > 0,
            false,
        ) {
            self.selected_path = Some(self.selected_path.map_or(0, |id| (id + 1) % n));
        }
        if button(
            "Save / assign",
            20.0,
            458.0,
            144.0,
            ctx.can_command && !self.draft_route.is_empty(),
            false,
        ) {
            self.save_path();
        }
        if button(
            "Apply profile",
            176.0,
            458.0,
            144.0,
            self.can_edit_group(),
            false,
        ) {
            self.apply_profile();
        }
        if button(
            "Assign path",
            176.0,
            410.0,
            144.0,
            ctx.can_command && self.selected_group.is_some() && self.selected_path.is_some(),
            false,
        ) {
            match self
                .world
                .assign_path(self.selected_group.unwrap(), self.selected_path.unwrap())
            {
                Ok(()) => {
                    self.notice = None;
                    self.finish_tool();
                }
                Err(e) => self.notice = Some(e.to_string()),
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn three_groups() -> App {
        let mut app = App::from_world(
            Default::default(),
            Simulation::empty(Default::default()).unwrap(),
            Vec2::ZERO,
        );
        for i in 0..3 {
            app.settings.values[0] = (i + 1).to_string();
            app.settings.values[1] = (42 + i).to_string();
            app.add_group_at([10.0 * i as f64, 0.0]);
        }
        app.select_group(Some(1));
        app.selected = Some(2);
        app
    }

    #[test]
    fn deleting_middle_then_last_group_keeps_selection_and_markers_consistent() {
        let mut app = three_groups();
        let last = app.world.group(2).unwrap().uid();
        let marker = app.markers[3];
        app.remove_selected_group();
        assert_eq!(app.selected_group, None);
        assert_eq!(app.selected, None);
        assert_eq!(app.markers.len(), 4);
        assert_eq!(app.markers[1].position, marker.position);
        assert_eq!(app.world.group(1).unwrap().uid(), last);
        app.select_group(Some(2));
        assert!(!app.can_edit_group());
        app.select_group(Some(1));
        assert_eq!(app.settings.values[1], "44");
        app.settings.values[3] = "0.531".into();
        app.apply_profile();
        let restarted = app.world.restarted().unwrap();
        assert_eq!(restarted.group(0).unwrap().config().speed, 1.0);
        assert_eq!(restarted.group(1).unwrap().config().speed, 0.531);
        app.remove_selected_group();
        app.select_group(Some(0));
        app.remove_selected_group();
        assert!(app.world.groups().is_empty());
        assert!(app.markers.is_empty());
        assert!(!app.can_edit_group());
    }

    #[test]
    fn respawn_preserves_other_agents_routes_policies_and_time() {
        let mut app = three_groups();
        let route = Route::new(vec![[10.0, 0.0], [10.0, 5.0]], 1.0).unwrap();
        app.world.set_group_route(1, route.clone()).unwrap();
        app.world
            .set_interaction(1, 0, Interaction::Ignore)
            .unwrap();
        app.world.set_interaction(2, 1, Interaction::Avoid).unwrap();
        app.world.set_interaction(0, 2, Interaction::Avoid).unwrap();
        app.world.step().unwrap();
        let before = app.world.clone();
        app.settings.values[0] = "5".into();
        app.settings.values[1] = "222".into();
        app.settings.values[2] = "0.7".into();
        app.respawn_selected_group();
        assert_eq!(app.selected_group, Some(2), "{:?}", app.notice);
        assert_eq!(app.selected, None);
        assert_eq!(app.world.steps(), 1);
        assert_eq!(app.markers.len(), 9);
        assert_eq!(app.world.agents()[0], before.agents()[0]);
        assert_eq!(
            app.world.group(1).unwrap().uid(),
            before.group(2).unwrap().uid()
        );
        for (old, new) in before.agents()[3..].iter().zip(&app.world.agents()[1..4]) {
            assert_eq!(old.uid(), new.uid());
            assert_eq!(old.position(), new.position());
            assert_eq!(old.velocity(), new.velocity());
        }
        let restarted = app.world.restarted().unwrap();
        for world in [&app.world, &restarted] {
            let regenerated = world.group(2).unwrap();
            assert_eq!(
                regenerated.spawn(),
                app.settings.spawn([10.0, 0.0]).unwrap()
            );
            assert_eq!(regenerated.command(), Command::FollowRoute);
            assert_eq!(regenerated.route(), Some(&route));
            assert_eq!(world.interaction(2, 0).unwrap(), Interaction::Ignore);
            assert_eq!(world.interaction(1, 2).unwrap(), Interaction::Avoid);
            assert_eq!(world.interaction(0, 1).unwrap(), Interaction::Avoid);
        }
    }

    #[test]
    fn rejected_edits_leave_group_and_history_intact() {
        let mut app = three_groups();
        app.command_group(Command::Spread { spacing: 0.6 }).unwrap();
        let before = app.world.clone();
        app.playback.toggle();
        app.respawn_selected_group();
        app.playback.toggle();
        app.settings.values[9] = "0.5".into();
        app.apply_profile();
        assert!(app.notice.is_some());
        app.respawn_selected_group();
        assert!(app.notice.is_some());
        app.settings.values[9] = "1".into();
        app.settings.values[2] = "0.001".into();
        app.respawn_selected_group();
        assert!(app.notice.is_some());
        assert_eq!(app.world.events().len(), before.events().len());
        assert_eq!(app.world.agents(), before.agents());
        assert_eq!(
            app.world.group(1).unwrap().config(),
            before.group(1).unwrap().config()
        );
        assert_eq!(app.markers.len(), before.agents().len());
        assert_eq!(app.selected_group, Some(1));
        assert_eq!(app.selected, Some(2));
    }

    #[test]
    fn failed_first_placement_does_not_change_scene_time_step() {
        let mut app = three_groups();
        app.new_scene();
        app.settings.values[4] = "0.025".into();
        app.settings.values[2] = "0.001".into();
        app.add_group_at([0.0, 0.0]);
        assert!(app.world.groups().is_empty());
        assert_eq!(app.world.config().dt, 0.1);
        app.settings.values[2] = "1".into();
        app.add_group_at([0.0, 0.0]);
        assert_eq!(app.world.config().dt, 0.025);
    }
}
