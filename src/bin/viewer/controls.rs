use super::{
    App, FrameContext, HEADER, MINT, MUTED, Marker, PANEL, SELECTED, SURFACE, TEXT, Tool,
    locale::tr,
    theme::{LINE, button, centered, fitted, label, panel},
};
use macroquad::{
    prelude::*,
    ui::{root_ui, widgets},
};
use rust_playground::{
    playback::PlaybackState,
    simulation::{AgentState, Command},
};

impl App {
    pub(super) fn group_counts(&self) -> String {
        let group = self.selected_group.and_then(|id| self.world.group(id));
        let agents = self.world.agents();
        let agents = group.map_or(agents, |g| &agents[g.agent_range()]);
        if agents.is_empty() {
            return tr("No groups").into_owned();
        }
        let count = |state| agents.iter().filter(|a| a.state() == state).count();
        let arrived = count(AgentState::Arrived);
        let lost = count(AgentState::Terminated);
        let n = agents.len();
        let scope = group.map_or_else(|| tr("Scene").into_owned(), |g| format!("G{}", g.id()));
        let details = if let Some(Command::Gather { center, radius }) = group.map(|g| g.command()) {
            let inside = agents
                .iter()
                .filter(|a| {
                    let [x, y] = a.position();
                    a.state() != AgentState::Terminated
                        && (x - center[0]).hypot(y - center[1]) <= radius
                })
                .count();
            format!(
                "{} {arrived}/{n}    {} {inside}/{n}",
                tr("Arrived"),
                tr("Inside")
            )
        } else {
            format!(
                "{} {}    {} {arrived}",
                tr("Moving"),
                n - arrived - lost,
                tr("Arrived")
            )
        };
        format!("{scope}    {details}    {} {lost}", tr("Terminated"))
    }

    pub(super) fn draw_playback(&mut self, area: Rect) -> bool {
        draw_rectangle(0., 0., PANEL, screen_height(), SURFACE);
        draw_rectangle(PANEL, 0., area.w, HEADER, SURFACE);
        draw_rectangle(PANEL, 76., area.w, HEADER - 76., super::BG);
        draw_line(PANEL, 0., PANEL, screen_height(), 1., LINE);
        draw_line(20., 76., 320., 76., 1., LINE);
        draw_line(20., 173., 320., 173., 1., LINE);
        draw_line(PANEL, HEADER, screen_width(), HEADER, 1., LINE);
        for (x, y, r, c) in [
            (37., 31., 13., MINT),
            (23., 45., 7., TEXT),
            (43., 50., 6., MINT),
        ] {
            draw_triangle(vec2(x + r, y - r), vec2(x - r, y), vec2(x, y + r), c);
        }
        label("BoidsLab", 64., 47., 26., TEXT);
        let (state, color) = match self.playback.state() {
            PlaybackState::Running => ("Running", MINT),
            PlaybackState::Paused => ("Paused", SELECTED),
            PlaybackState::Stopped => ("Stopped", super::DEAD),
        };
        let badge = Rect::new(209., 22., 111., 32.);
        panel(badge, super::BG);
        draw_circle(223., 38., 3.5, color);
        centered(state, Rect::new(232., 22., 84., 32.), 15., color);

        let left = PANEL + 20.;
        let right = screen_width() - 20.;
        let w = area.w - 300.;
        let mut time = format!(
            "{:.1} {}    ·    {} {}    ·    {} {:.0}%",
            self.world.time(),
            tr("s"),
            tr("Step"),
            self.world.steps(),
            tr("Zoom"),
            self.zoom / 80. * 100.
        );
        if self.playback.backlog_seconds() > 2. * self.world.config().dt {
            time.push_str(&format!(
                "    {} {:.1} {}",
                tr("Lag"),
                self.playback.backlog_seconds(),
                tr("s")
            ));
        }
        fitted(&time, left, 99., 16., w, MUTED);
        fitted(&self.group_counts(), left, 123., 17., w, TEXT);
        if button("Fit scene", right - 248., 88., 119., true, false) {
            self.fit_scene(area);
        }
        if self.replace_button("New scene", right - 119., 88., 119.) {
            self.new_scene();
            self.fit_scene(area);
        }

        let at_horizon = self.experiment_horizon == Some(self.world.steps());
        let enabled = self.playback.state() != PlaybackState::Stopped && self.error.is_none();
        let compact = area.w < 820.;
        let run_label = if self.playback.state() == PlaybackState::Running {
            if compact { "Pause" } else { "Pause [F5]" }
        } else if at_horizon {
            "Continue"
        } else if compact {
            "Run"
        } else {
            "Run [F5]"
        };
        let rate_width = ((area.w - 430.) / 4. - 10.).clamp(44., 66.);
        let rate_start = right - 4. * rate_width - 3. * 6.;
        let pitch = ((rate_start - left - 12.) / 4.).min(146.);
        let width = pitch - 8.;
        if button(run_label, left, 20., width, enabled, false)
            || (enabled && is_key_pressed(KeyCode::F5))
        {
            self.playback.toggle();
        }
        if (button(
            if compact { "Step" } else { "Step [F6]" },
            left + pitch,
            20.,
            width,
            enabled,
            false,
        ) || (enabled && is_key_pressed(KeyCode::F6)))
            && let Err(e) = self.playback.single_step(&mut self.world)
        {
            self.error = Some(e.to_string());
        }
        if button(
            if compact { "Stop" } else { "Stop [F7]" },
            left + pitch * 2.,
            20.,
            width,
            true,
            false,
        ) || is_key_pressed(KeyCode::F7)
        {
            self.playback.stop();
        }
        let restart = button(
            if compact { "Restart" } else { "Restart [F8]" },
            left + pitch * 3.,
            20.,
            width,
            true,
            false,
        ) || is_key_pressed(KeyCode::F8);
        for (i, rate) in [0.5, 1., 2., 4.].into_iter().enumerate() {
            if button(
                &format!("{rate}×"),
                rate_start + i as f32 * (rate_width + 6.),
                20.,
                rate_width,
                true,
                self.playback.speed() == rate,
            ) && let Err(e) = self.playback.set_speed(rate)
            {
                self.error = Some(e.to_string());
            }
        }
        if is_key_pressed(KeyCode::F3) {
            let _ = self
                .playback
                .set_speed((self.playback.speed() / 2.0).max(0.5));
        }
        if is_key_pressed(KeyCode::F4) {
            let _ = self
                .playback
                .set_speed((self.playback.speed() * 2.0).min(4.0));
        }
        restart
    }
}
impl App {
    pub(super) fn draw_commands(&mut self, ctx: FrameContext, restart: bool) {
        if !self.world.groups().is_empty() || self.tool == Tool::Route {
            self.command_panel(ctx);
        }
        if restart {
            self.restart_scene(ctx.area);
        }
    }

    fn command_panel(&mut self, ctx: FrameContext) {
        let FrameContext { can_command, .. } = ctx;
        let can_swarm = can_command && self.selected_group.is_some();
        let command = self
            .selected_group
            .and_then(|id| self.world.group(id))
            .map(|g| g.command());
        let y = (screen_height() - 150.).min(676.);
        let gap = 44.;
        draw_line(20., y - 34., 320., y - 34., 1., LINE);
        label("LIVE SWARM CONTROL", 20., y - 11., 14., MUTED);
        for (i, (name, choice)) in [
            ("Fly [V]", Tool::Fly),
            ("Gather [G]", Tool::Gather),
            ("Spread [B]", Tool::Spread),
            ("Inspect [I]", Tool::Inspect),
            ("Follow [L]", Tool::Follow),
        ]
        .into_iter()
        .enumerate()
        {
            if button(
                name,
                20.0 + (i % 3) as f32 * 103.0,
                y + (i / 3) as f32 * gap,
                94.0,
                choice == Tool::Inspect || can_swarm,
                self.tool == choice,
            ) {
                self.choose_tool(choice);
            }
        }
        if button(
            "Hover",
            226.0,
            y + gap,
            94.0,
            can_swarm,
            command == Some(Command::Hold),
        ) {
            match self.command_group(Command::Hold) {
                Ok(()) => {
                    self.finish_tool();
                    self.flight_guide = None;
                    self.notice = None;
                }
                Err(e) => self.notice = Some(e.to_string()),
            }
        }
        fitted(
            if self.tool == Tool::Route {
                "Route width (m)"
            } else if self.tool == Tool::Spread {
                "Neighbor gap (m)"
            } else {
                "Target radius (m)"
            },
            20.0,
            y + 2. * gap + 16.,
            15.,
            144.,
            MUTED,
        );
        widgets::Editbox::new(200, vec2(144.0, 26.0))
            .position(vec2(20.0, y + 2. * gap + 22.))
            .multiline(false)
            .ui(
                &mut root_ui(),
                if self.tool == Tool::Route {
                    &mut self.route_width
                } else if self.tool == Tool::Spread {
                    &mut self.spread_spacing
                } else {
                    &mut self.target_radius
                },
            );
        if button(
            "Free Boids",
            176.0,
            y + 2. * gap + 13.,
            144.0,
            can_swarm,
            command == Some(Command::Flock),
        ) {
            match self.command_group(Command::Flock) {
                Ok(()) => {
                    self.finish_tool();
                    self.flight_guide = None;
                    self.notice = None;
                }
                Err(e) => self.notice = Some(e.to_string()),
            }
        }
    }

    fn restart_scene(&mut self, area: Rect) {
        match self.world.restarted() {
            Ok(new_world) => {
                self.world = new_world;
                self.markers = vec![
                    Marker {
                        position: [0.0; 2],
                        direction: vec2(0.0, -1.0)
                    };
                    self.world.agents().len()
                ];
                self.playback.reset();
                self.select_group(self.selected_group);
                self.error = None;
                self.fit_scene(area);
                self.gesture = None;
                self.finish_tool();
                self.flight_guide = None;
                self.notice = None;
                self.pending_object = None;
                self.selected_object = None;
                self.draft_route.clear();
            }
            Err(message) => {
                if self.playback.state() == PlaybackState::Running {
                    self.playback.toggle();
                }
                self.notice = Some(format!("Restart rejected: {message}. Previous scene kept."));
            }
        }
    }
}
