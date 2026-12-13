use super::{
    App, DEAD, FOOTER, FrameContext, MINT, MUTED, SELECTED, SURFACE, TEXT, Tool,
    locale::tr,
    objects::SceneObject,
    theme::{LINE, fitted, label, panel, text_width, wrapped},
};
use macroquad::prelude::*;
use rust_playground::simulation::{AgentState, FlockDecision, Simulation};

const GUTTER: f32 = 16.0;
const CARD_WIDTH: f32 = 278.0;
const CONTENT: f32 = CARD_WIDTH - 2.0 * GUTTER;
const RULE_COLORS: [Color; 5] = [ORANGE, SKYBLUE, GREEN, YELLOW, WHITE];

pub(super) fn card_rect(area: Rect, expanded: bool) -> Rect {
    Rect::new(
        area.x + area.w - GUTTER - CARD_WIDTH,
        area.y + 12.0,
        CARD_WIDTH,
        if expanded { 460.0 } else { 310.0 },
    )
}

fn divider(x: f32, y: f32) {
    draw_line(x, y, x + CONTENT, y, 1.0, LINE);
}

fn row(x: f32, y: f32, name: &str, value: &str) {
    label(name, x, y, 14.0, MUTED);
    let room = CONTENT - text_width(name, 14.0) - 8.0;
    let width = text_width(value, 14.0).min(room);
    fitted(value, x + CONTENT - width, y, 14.0, width, TEXT);
}

fn inspector(world: &Simulation, id: usize, card: Rect) {
    let (x, y) = (card.x + GUTTER, card.y);
    let agent = world.agents()[id];
    let (state, color) = match agent.state() {
        AgentState::Moving => ("moving", TEXT),
        AgentState::Arrived => ("arrived", MINT),
        AgentState::Terminated => ("terminated", DEAD),
    };
    label("AGENT INSPECTOR", x, y + 26.0, 15.0, MINT);
    label(
        &format!("#{id}   ·   {} {}", tr("Group"), agent.group_id()),
        x,
        y + 51.0,
        16.0,
        TEXT,
    );
    label(
        state,
        x + CONTENT - text_width(state, 15.0),
        y + 51.0,
        15.0,
        color,
    );
    divider(x, y + 63.0);
    let velocity = agent.velocity();
    for (name, value, unit, offset) in [
        ("Position", Some(agent.position()), "m", 84.0),
        ("Measured", world.measured_position(id).ok(), "m", 106.0),
        ("Ground", Some(velocity), "m/s", 128.0),
        ("Air", Some(agent.air_velocity()), "m/s", 150.0),
        ("Wind", Some(agent.wind_velocity()), "m/s", 172.0),
    ] {
        let value = value.map_or_else(
            || "—".into(),
            |[a, b]| format!("{a:.3}, {b:.3} {}", tr(unit)),
        );
        row(x, y + offset, name, &value);
    }
    let count = (0..world.agents().len())
        .filter(|&j| world.perceives(id, j))
        .count();
    let speed = velocity[0].hypot(velocity[1]);
    row(
        x,
        y + 194.0,
        "Speed",
        &format!(
            "{speed:.2} {} · {:.1} {}",
            tr("m/s"),
            speed * 3.6,
            tr("km/h")
        ),
    );
    row(x, y + 216.0, "Visible agents", &count.to_string());
    row(
        x,
        y + 238.0,
        "Body radius",
        &format!("{:.3} {}", world.agent_config(id).body_radius, tr("m")),
    );
    divider(x, y + 250.0);
    if let Some(route) = world.group(agent.group_id()).and_then(|g| g.route()) {
        row(
            x,
            y + 271.0,
            "Waypoint",
            &format!("{}/{}", agent.waypoint_index() + 1, route.points().len()),
        );
    } else {
        label("Esc: clear / F11: next", x, y + 271.0, 14.0, MUTED);
    }
}

fn object_inspector(object: SceneObject, card: Rect) {
    let (x, y) = (card.x + GUTTER, card.y);
    let area = object.area();
    let center = area.center();
    let name = match object {
        SceneObject::Obstacle(_) => "Rectangle obstacle",
        SceneObject::Wind(_) => "Wind field",
        SceneObject::Noise(_) => "Measurement noise",
    };
    label("SCENE OBJECT", x, y + 26.0, 15.0, MINT);
    label(name, x, y + 51.0, 16.0, TEXT);
    divider(x, y + 63.0);
    row(
        x,
        y + 87.0,
        "Center",
        &format!("{:.2}, {:.2} {}", center[0], center[1], tr("m")),
    );
    row(
        x,
        y + 113.0,
        "Width",
        &format!("{:.2} {}", area.width(), tr("m")),
    );
    row(
        x,
        y + 139.0,
        "Length",
        &format!("{:.2} {}", area.length(), tr("m")),
    );
    row(
        x,
        y + 165.0,
        "Angle",
        &format!("{:.1}°", area.angle().to_degrees()),
    );
    match object {
        SceneObject::Wind(w) => row(
            x,
            y + 191.0,
            "Speed",
            &format!("{:.3} {}", w.speed(), tr("m/s")),
        ),
        SceneObject::Noise(n) => row(
            x,
            y + 191.0,
            "Sigma",
            &format!("{:.3} {}", n.position_stddev(), tr("m")),
        ),
        SceneObject::Obstacle(_) => {}
    }
    divider(x, y + 210.0);
    label("Drag round handle to rotate.", x, y + 237.0, 14.0, MUTED);
    label("Scene: edit / Apply object.", x, y + 263.0, 14.0, MUTED);
    label("Alt-click: overlapping objects", x, y + 289.0, 14.0, MUTED);
}

fn decision_rows(world: &Simulation, id: usize, card: Rect, decision: Option<&FlockDecision>) {
    let (x, y) = (card.x + GUTTER, card.y);
    let Some(d) = decision else {
        label("F12 · Select a live agent", x, y + 302.0, 14.0, SELECTED);
        label(
            "Free Boids, no objects or fields",
            x,
            y + 326.0,
            14.0,
            MUTED,
        );
        return;
    };
    label(
        &format!(
            "F12  ·  {} {} → {}",
            tr("tick"),
            d.step,
            d.step.saturating_add(1)
        ),
        x,
        y + 293.0,
        14.0,
        SELECTED,
    );
    divider(x, y + 304.0);
    for (i, name) in ["Separation", "Alignment", "Cohesion"]
        .into_iter()
        .enumerate()
    {
        let count = if i == 0 {
            d.separation_neighbors
        } else {
            d.social_neighbors
        };
        let [a, b] = d.contributions[i];
        let baseline = y + 325.0 + 20.0 * i as f32;
        label(name, x, baseline, 14.0, RULE_COLORS[i]);
        let value = format!("{} {count}  ·  {:.2}", tr("neighbors"), a.hypot(b));
        let width = text_width(&value, 14.0).min(CONTENT - 108.0);
        fitted(
            &value,
            x + CONTENT - width,
            baseline,
            14.0,
            width,
            RULE_COLORS[i],
        );
    }
    label("Desired heading", x, y + 385.0, 14.0, RULE_COLORS[3]);
    label(
        "Next heading before contact",
        x,
        y + 405.0,
        14.0,
        RULE_COLORS[4],
    );
    label("Rule vectors are unitless", x, y + 425.0, 14.0, MUTED);
    let cfg = world.agent_config(id);
    fitted(
        &format!(
            "{} {:.2} {} · {} {:.2} {}",
            tr("Separation"),
            cfg.separation_radius,
            tr("m"),
            tr("view"),
            cfg.neighbor_radius,
            tr("m")
        ),
        x,
        y + 445.0,
        14.0,
        CONTENT,
        MUTED,
    );
}

impl App {
    fn draw_flock_vectors(&self, area: Rect, id: usize, decision: &FlockDecision) {
        use super::{camera::screen_point, glyphs::arrow};
        let origin = screen_point(
            self.world.agents()[id].position(),
            self.camera,
            self.zoom,
            area,
        );
        let config = self.world.agent_config(id);
        let max_contribution = decision
            .contributions
            .iter()
            .map(|[a, b]| a.hypot(*b))
            .fold(1.0_f64, f64::max);
        let mut arrows = Vec::new();
        for (i, vector) in decision
            .contributions
            .into_iter()
            .chain([decision.desired, decision.next_heading])
            .enumerate()
        {
            let scale = if i < 3 {
                64.0 / max_contribution
            } else {
                78.0 + 14.0 * (i - 3) as f64
            };
            let end = origin + vec2((vector[0] * scale) as f32, (-vector[1] * scale) as f32);
            if origin.distance(end) > 1.0 && area.contains(origin) && area.contains(end) {
                arrows.push((end, RULE_COLORS[i]));
            }
        }
        arrows.sort_by(|(a, _), (b, _)| {
            origin
                .distance_squared(*b)
                .total_cmp(&origin.distance_squared(*a))
        });
        for (end, color) in arrows {
            arrow(origin, end, color);
        }
        for (range, color) in [
            (config.neighbor_radius, MUTED),
            (config.separation_radius, ORANGE),
        ] {
            let radius = (range * self.zoom) as f32;
            if area.contains(origin - Vec2::splat(radius))
                && area.contains(origin + Vec2::splat(radius))
            {
                draw_circle_lines(origin.x, origin.y, radius, 1.2, color);
            }
        }
    }

    pub(super) fn draw_overlays(&self, ctx: FrameContext) {
        let area = ctx.area;
        let object = self
            .pending_object
            .as_ref()
            .map(|p| p.object)
            .or_else(|| self.selected_object.and_then(|id| id.get(&self.world)));
        let expanded = self.explain_flock && self.selected.is_some() && object.is_none();
        let card = card_rect(area, expanded);
        if let Some(object) = object {
            panel(card, SURFACE);
            object_inspector(object, card);
        } else if let Some(id) = self.selected {
            let decision = if expanded {
                self.world.flock_decision(id)
            } else {
                None
            };
            if let Some(d) = decision.as_ref() {
                self.draw_flock_vectors(area, id, d);
            }
            panel(card, SURFACE);
            inspector(&self.world, id, card);
            if expanded {
                decision_rows(&self.world, id, card, decision.as_ref());
            } else {
                label(
                    "F12 · Explain Free Boids",
                    card.x + GUTTER,
                    card.y + 293.0,
                    14.0,
                    SELECTED,
                );
            }
        }
        if let Some(message) = self.error.as_ref().or(self.notice.as_ref()) {
            let x = area.x + GUTTER;
            let right = if expanded {
                card.x - 12.0
            } else {
                area.x + area.w - GUTTER
            };
            let width = right - x;
            let lines = wrapped(message, width - GUTTER * 2.0, 15.0);
            let heading = if self.error.is_some() { 24.0 } else { 0.0 };
            let height = 22.0 + heading + lines.lines().count() as f32 * 21.0;
            let y = area.y + area.h - height - 12.0;
            panel(Rect::new(x, y, width, height), SURFACE);
            if self.error.is_some() {
                label(
                    "Paused · Check settings and press F8",
                    x + GUTTER,
                    y + 26.0,
                    14.0,
                    DEAD,
                );
            }
            for (i, line) in lines.lines().enumerate() {
                label(
                    line,
                    x + GUTTER,
                    y + heading + 26.0 + i as f32 * 21.0,
                    15.0,
                    TEXT,
                );
            }
        }

        let footer = screen_height() - FOOTER;
        draw_rectangle(area.x, footer, area.w, FOOTER, SURFACE);
        draw_line(area.x, footer, area.x + area.w, footer, 1.0, LINE);
        let hint_width = area.w - GUTTER - 314.0;
        fitted(
            if self.pending_object.is_some() {
                "Rotate with mouse · Click to place · Esc to cancel"
            } else {
                match self.tool {
                    Tool::AddAgents => "Set group parameters and click the starting center",
                    Tool::Inspect => "A — add group · Click to inspect · F9 — neighbors",
                    Tool::Fly => "Drag toward the destination, then release",
                    Tool::Gather => "Drag to draw the target circle",
                    Tool::Spread => "Set the neighbor gap or drag to choose it",
                    Tool::Follow => "Hold the left mouse button to lead the group",
                    Tool::Rectangle => "Drag for width · Click for height · Rotate and click",
                    Tool::Wall => "Drag to draw · Shift for a straight wall · Esc to cancel",
                    Tool::Wind => "Set wind speed · Draw the area and rotate",
                    Tool::Noise => "Set noise sigma · Draw the area and rotate",
                    Tool::Route => "Click to add points · Backspace to undo · Enter to save",
                }
            },
            area.x + GUTTER,
            footer + 26.0,
            15.0,
            hint_width,
            TEXT,
        );
        fitted(
            "Pan: right drag / arrows · Zoom: wheel / ± · F10: reset · Esc: inspect",
            area.x + GUTTER,
            footer + 50.0,
            14.0,
            hint_width,
            MUTED,
        );
    }
}

#[test]
fn narrow_canvas_fits_expanded_inspector_above_footer() {
    use super::{HEADER, PANEL};
    let area = Rect::new(PANEL, HEADER, 1000.0 - PANEL, 688.0 - HEADER - FOOTER);
    let card = card_rect(area, true);
    assert_eq!(card.x, 706.0);
    assert!(card.y + card.h + 12.0 <= area.y + area.h);
    assert!(card.x - area.x - 12.0 - 3.0 * GUTTER >= 300.0);
}
