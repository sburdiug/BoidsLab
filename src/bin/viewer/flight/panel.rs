use super::*;

fn edit(id: u64, name: &str, text: &mut String, x: f32, y: f32, w: f32) {
    fitted(name, x, y, 15., w, MUTED);
    widgets::Editbox::new(5000 + id, vec2(w, 27.))
        .position(vec2(x, y + 7.))
        .multiline(false)
        .ui(&mut root_ui(), text);
}

impl Lab {
    pub(super) fn controls(&mut self, area: Rect) -> Result<(), String> {
        draw_rectangle(PANEL, 0., area.w, HEADER, SURFACE);
        draw_rectangle(PANEL, 54., area.w, HEADER - 54., BG);
        let x = PANEL + 14.;
        let w = (area.w - 60.) / 5.;
        let active = !self.world.groups().is_empty();
        if (button(
            if self.running {
                "Pause [F5]"
            } else {
                "Run [F5]"
            },
            x,
            10.,
            w,
            active,
            false,
        ) || is_key_pressed(KeyCode::F5))
            && active
        {
            if self.running {
                self.pause();
            } else {
                self.running = true;
                if self.tool == Tool::AddAgents {
                    self.choose(Tool::Inspect);
                }
            }
        }
        if (button("Step [F6]", x + w + 8., 10., w, active, false) || is_key_pressed(KeyCode::F6))
            && active
        {
            self.pause();
            self.world.step();
        }
        if button("Restart [F8]", x + 2. * (w + 8.), 10., w, active, false)
            || is_key_pressed(KeyCode::F8)
        {
            self.pause();
            self.world.restart();
            self.choose(Tool::Inspect);
        }
        if button(
            &format!("{}  ×{}", tr("Speed"), self.speed),
            x + 3. * (w + 8.),
            10.,
            w,
            true,
            false,
        ) {
            self.speed = if self.speed >= 4. {
                0.25
            } else {
                self.speed * 2.
            };
        }
        if button("Fit scene", x + 4. * (w + 8.), 10., w, true, false)
            || is_key_pressed(KeyCode::F10)
        {
            self.orbit = view::Orbit::fit(&self.world);
        }
        let w = (area.w - 70.) / 8.;
        for (i, (text, tool)) in [
            ("Inspect [I]", Tool::Inspect),
            ("Fly [V]", Tool::Fly),
            ("Gather [G]", Tool::Gather),
            ("Spread [B]", Tool::Spread),
            ("Follow [L]", Tool::Follow),
            ("Route [P]", Tool::Route),
            ("Hover", Tool::Inspect),
            ("Free Boids", Tool::Inspect),
        ]
        .into_iter()
        .enumerate()
        {
            let selected = match i {
                6 => self
                    .world
                    .groups()
                    .get(self.group)
                    .is_some_and(|g| g.command == Command::Hold),
                7 => self
                    .world
                    .groups()
                    .get(self.group)
                    .is_some_and(|g| g.command == Command::Flock),
                _ => self.tool == tool,
            };
            if button(
                text,
                x + i as f32 * (w + 6.),
                62.,
                w,
                i == 0 || active,
                selected,
            ) {
                match i {
                    6 => self.command(Command::Hold)?,
                    7 => self.command(Command::Flock)?,
                    _ => self.choose(tool),
                }
            }
        }
        let mut stats = format!(
            "{:.2} {}   ·   {} {}   ·   {} {}",
            self.world.time(),
            tr("s"),
            tr("Step"),
            self.world.steps(),
            tr("contacts"),
            self.world.contacts().len()
        );
        if let Some(g) = self.world.groups().get(self.group) {
            let cmd = match g.command {
                Command::Hold => "Hover",
                Command::Flock => "Free Boids",
                Command::Gather { .. } => "Gather",
                Command::Route { .. } => "Route [P]",
                Command::Spread(_) => "Spread [B]",
                Command::Move(_) => "Fly [V]",
            };
            let count = |state| {
                self.world
                    .agents()
                    .iter()
                    .filter(|a| a.group == self.group && a.state == state)
                    .count()
            };
            stats += &format!(
                "     G{}  {}    ·    {} {}/{}    ·    {} {}",
                self.group,
                tr(cmd),
                tr(if g.enclosed_goal().is_some() {
                    "Stopped outside"
                } else {
                    "Arrived"
                }),
                count(AgentState::Arrived),
                g.spawn.count,
                tr("Terminated"),
                count(AgentState::Terminated)
            );
            if let Command::Gather { center, radius } = g.command {
                let inside = self
                    .world
                    .agents()
                    .iter()
                    .filter(|a| {
                        a.group == self.group
                            && a.state != AgentState::Terminated
                            && a.position.distance(center) <= radius
                    })
                    .count();
                stats += &format!("   ·   {} {inside}/{}", tr("In sphere"), g.spawn.count);
            }
        }
        fitted(&stats, x, 122., 16., area.w - 28., TEXT);
        Ok(())
    }

    pub(super) fn sidebar(&mut self) -> Result<(), String> {
        let bottom = screen_height() - 174.;
        draw_rectangle(0., 0., PANEL, screen_height(), SURFACE);
        draw_line(PANEL, 0., PANEL, screen_height(), 1., LINE);
        label("BoidsLab", 20., 35., 26., TEXT);
        label("3D · Experimental", 20., 60., 17., MINT);
        fitted(
            if self.running { "Running" } else { "Paused" },
            213.,
            36.,
            17.,
            107.,
            SELECTED,
        );
        for (i, name) in ["Group", "Flight", "Swarm", "Terrain", "Fields", "Inspector"]
            .into_iter()
            .enumerate()
        {
            if tab(
                name,
                16. + (i % 3) as f32 * 104.,
                74. + (i / 3) as f32 * 41.,
                100.,
                i == self.tab,
            ) {
                root_ui().clear_input_focus();
                self.tab = i;
            }
        }
        draw_line(20., 159., 320., 159., 1., LINE);
        if self.tab < 3 {
            self.groups_panel()?;
        } else if self.tab == 3 {
            self.terrain_panel()?;
        } else if self.tab == 4 {
            self.fields_panel();
        } else {
            self.inspector();
        }
        draw_line(20., bottom, 320., bottom, 1., LINE);
        edit(
            1,
            "Placement Z (m)",
            &mut self.altitude,
            20.,
            bottom + 24.,
            144.,
        );
        if button("− 0.25", 176., bottom + 20., 68., true, false) {
            self.change_z(-0.25);
        }
        if button("+ 0.25", 252., bottom + 20., 68., true, false) {
            self.change_z(0.25);
        }
        edit(
            2,
            "Target radius (m)",
            &mut self.radius,
            20.,
            bottom + 81.,
            144.,
        );
        edit(
            3,
            "Neighbor gap (m)",
            &mut self.gap,
            176.,
            bottom + 81.,
            144.,
        );
        edit(
            4,
            "Route width (m)",
            &mut self.width,
            20.,
            bottom + 136.,
            144.,
        );
        if self.tool == Tool::Route {
            if button(
                &format!("{} ({})", tr("Save / assign"), self.draft.len()),
                176.,
                bottom + 126.,
                144.,
                self.draft.len() >= 2,
                false,
            ) {
                self.finish_route()?;
            }
        } else if button("Top view", 176., bottom + 126., 144., true, false) {
            self.orbit.top();
        }
        Ok(())
    }

    fn groups_panel(&mut self) -> Result<(), String> {
        let n = self.world.groups().len();
        let id = self.group;
        let paused = !self.running;
        if button("Prev", 20., 172., 76., n > 1, false) {
            self.select_group((id + n - 1) % n);
        }
        if button("Next", 244., 172., 76., n > 1, false) {
            self.select_group((id + 1) % n);
        }
        if n > 0 {
            fitted(
                &format!(
                    "G{}   ·   {} {}",
                    self.group,
                    self.world.groups()[self.group].spawn.count,
                    tr("agents")
                ),
                108.,
                195.,
                16.,
                126.,
                MINT,
            );
        } else {
            label("No groups", 110., 195., 15., MUTED);
        }
        let fields: &[usize] = match self.tab {
            0 => &[0, 1, 2, 4],
            1 => &[3, 9, 10, 11, 12, 13, 16, 5],
            _ => &[6, 7, 8, 14, 15],
        };
        for (i, &idx) in fields.iter().enumerate() {
            let x = 20. + (i % 2) as f32 * 156.;
            let y = 231. + (i / 2) as f32 * 57.;
            fitted(LABELS[idx], x, y, 15., 144., MUTED);
            if idx == 4 && (n > 0 || self.world.steps() > 0) {
                label(&self.settings.values[4], x, y + 28., 16., TEXT);
            } else {
                self.settings.numeric_input(idx, x, y + 7., 144.);
            }
        }
        if self.tab == 0 {
            if button(
                "Add [A]",
                20.,
                338.,
                144.,
                paused,
                self.tool == Tool::AddAgents,
            ) {
                self.choose(Tool::AddAgents);
            }
            if button("Delete", 176., 338., 144., paused && n > 0, false) {
                self.world.remove_group(self.group);
                self.select_group(self.group.saturating_sub(1));
                return Ok(());
            }
            if n > 1 {
                if button(
                    &format!("To group {} >", self.target),
                    20.,
                    387.,
                    300.,
                    true,
                    false,
                ) {
                    self.target = (self.target + 1) % n;
                    if self.target == self.group {
                        self.target = (self.target + 1) % n;
                    }
                }
                for (i, (name, policy)) in [
                    ("React", Interaction::React),
                    ("Avoid", Interaction::Avoid),
                    ("Ignore", Interaction::Ignore),
                ]
                .into_iter()
                .enumerate()
                {
                    if button(
                        name,
                        20. + i as f32 * 102.,
                        431.,
                        96.,
                        true,
                        self.world.groups()[self.group].interaction(self.target) == policy,
                    ) {
                        self.world.interaction(self.group, self.target, policy)?;
                    }
                }
            } else {
                label("Edit profile in Flight or Swarm", 20., 406., 15., MUTED);
                label("Import Blender OBJ in Terrain", 20., 431., 15., MINT);
                label("Shift + wheel changes altitude", 20., 456., 15., MUTED);
            }
        } else {
            if button("Apply profile", 20., 448., 144., paused && n > 0, false) {
                self.world.profile(self.group, self.settings.config()?)?;
                self.notice =
                    "Applied to current state. Restart reuses seed with this profile.".into();
            }
            if button("Revert profile", 176., 448., 144., n > 0, false) {
                self.settings
                    .load_profile(self.world.groups()[self.group].config);
            }
        }
        Ok(())
    }

    fn replace(&mut self, name: &str, x: f32, y: f32, w: f32) -> bool {
        let rect = Rect::new(x, y, w, 36.);
        let armed = self.confirm == Some(rect);
        if !button(
            if armed { "Replace scene?" } else { name },
            x,
            y,
            w,
            !self.running,
            armed,
        ) {
            return false;
        }
        if armed {
            self.confirm = None;
            return true;
        }
        self.confirm = Some(rect);
        false
    }

    fn terrain_panel(&mut self) -> Result<(), String> {
        edit(
            5,
            "Drop OBJ here or enter file path",
            &mut self.path,
            20.,
            184.,
            300.,
        );
        edit(6, "Scale (m/unit)", &mut self.scale, 20., 245., 144.);
        if button(
            if self.y_up {
                "Y ↑ · Blender OBJ"
            } else {
                "Z ↑ · OBJ"
            },
            176.,
            241.,
            144.,
            true,
            self.y_up,
        ) {
            self.y_up = !self.y_up;
        }
        if self.replace("Import OBJ", 20., 291., 300.) {
            return self.import_obj();
        }
        if self.replace("Plain + blocks", 20., 338., 144.) {
            *self = Self::demo();
            return Ok(());
        }
        if self.replace("Empty scene", 176., 338., 144.) {
            *self = Self::new(World::new(None));
            return Ok(());
        }
        edit(7, "Ceiling Z (m)", &mut self.ceiling, 20., 404., 144.);
        if button("Set ceiling", 176., 401., 144., !self.running, false) {
            self.world.set_ceiling(number(&self.ceiling)?)?;
            self.notice.clear();
        }
        if let Some(t) = self.world.terrain() {
            let size = t.max - t.min;
            label(
                &format!(
                    "{} △   ·   {:.1} × {:.1} × {:.1} {}",
                    t.triangles().len(),
                    size.x,
                    size.y,
                    size.z,
                    tr("m")
                ),
                20.,
                466.,
                15.,
                MINT,
            );
        }
        label("Import starts a new 3D scene", 20., 489., 14., MUTED);
        Ok(())
    }

    fn fields_panel(&mut self) {
        for (i, name) in [
            "Width X (m)",
            "Length Y (m)",
            "Height Z (m)",
            "Vx (m/s)",
            "Vy (m/s)",
            "Vz (m/s)",
            "Noise sigma (m)",
        ]
        .into_iter()
        .enumerate()
        {
            edit(
                10 + i as u64,
                name,
                &mut self.field_values[i],
                20. + (i % 2) as f32 * 156.,
                183. + (i / 2) as f32 * 56.,
                144.,
            );
        }
        if button("Wind", 20., 410., 144., true, self.tool == Tool::Wind) {
            self.choose(Tool::Wind);
        }
        if button("Noise", 176., 410., 144., true, self.tool == Tool::Noise) {
            self.choose(Tool::Noise);
        }
        if button(
            "Remove last field",
            20.,
            455.,
            300.,
            !self.world.fields().is_empty(),
            false,
        ) {
            self.world.undo_field();
        }
    }

    fn inspector(&mut self) {
        if let Some(i) = self.selected {
            let a = self.world.agents()[i];
            let c = self.world.groups()[a.group].config;
            let xyz = |v: V| format!("{:.3}   {:.3}   {:.3}", v.x, v.y, v.z);
            let name = match a.state {
                AgentState::Moving => "moving",
                AgentState::Terminated => "terminated",
                AgentState::Arrived if self.world.groups()[a.group].enclosed_goal().is_some() => {
                    "Stopped outside"
                }
                AgentState::Arrived => "arrived",
            };
            label(
                &format!("#{}   ·   G{}   ·   {}", a.uid, a.group, tr(name)),
                20.,
                190.,
                18.,
                MINT,
            );
            for (j, (name, value)) in [
                ("Position XYZ (m)", xyz(a.position)),
                ("Velocity (m/s)", xyz(a.velocity)),
                ("Avoidance XYZ", xyz(a.avoidance)),
                ("Body radius", format!("{:.3} {}", c.body_radius, tr("m"))),
                (
                    "Clearance",
                    format!(
                        "{:.3} {}",
                        self.world.clearance(a.position) - c.body_radius,
                        tr("m")
                    ),
                ),
            ]
            .into_iter()
            .enumerate()
            {
                let y = 220. + j as f32 * 31.;
                fitted(name, 20., y, 15., 110., if j == 2 { ORANGE } else { MUTED });
                fitted(&value, 135., y, 15., 185., TEXT);
            }
            if button("Focus agent", 20., 365., 300., true, false) {
                self.orbit.focus(a.position);
            }
        } else {
            label("Select an agent or press F11", 20., 190., 16., MUTED);
        }
        if button("View sphere [F9]", 20., 410., 300., true, self.sight) {
            self.sight = !self.sight;
        }
        if button("Only selected group", 20., 455., 300., true, self.isolate) {
            self.isolate = !self.isolate;
        }
    }

    pub(super) fn footer(&self, area: Rect) {
        let x = area.x + 14.;
        let y = area.y + area.h;
        draw_rectangle(area.x, y, area.w, FOOTER, SURFACE);
        let hint = match self.tool {
            Tool::Inspect => "Click an agent · F11 next · F9 view sphere",
            Tool::AddAgents => "Click the starting center",
            Tool::Route => "Click to add points · Backspace to undo · Enter to save",
            Tool::Follow => "Hold the left mouse button to lead the group",
            Tool::Fly => "Drag toward the destination, then release",
            Tool::Gather => "Click or drag to set the target sphere",
            Tool::Spread => "Set the neighbor gap or drag to choose it",
            Tool::Wind | Tool::Noise => "Click to place field at Z",
            _ => "Click a destination at Z",
        };
        let (msg, col) = if self.confirm.is_some() {
            ("Click again to replace the current scene", SELECTED)
        } else if !self.notice.is_empty() {
            (self.notice.as_str(), SELECTED)
        } else if self.tool == Tool::Inspect
            && self
                .world
                .groups()
                .get(self.group)
                .is_some_and(|g| g.enclosed_goal().is_some())
        {
            ("Target inside solid · agents brake at the surface", ORANGE)
        } else {
            (hint, TEXT)
        };
        fitted(msg, x, y + 26., 16., area.w - 330., col);
        fitted(
            "RMB orbit · MMB pan · Wheel zoom · Shift + wheel Z · Esc",
            x,
            y + 50.,
            15.,
            area.w - 330.,
            MUTED,
        );
    }
}
