use super::{
    App, FrameContext, PlaybackState, SELECTED, Tool, camera::world_point, canvas::draw_walls,
};
use macroquad::prelude::*;
use rust_playground::simulation::Rectangle;

// Each added obstacle records a full scene snapshot in the simulation's history.
const MAX_SEGMENTS: usize = 128;
const MAX_SAMPLES: usize = 4096;
const TOO_LONG: &str = "Wall too long. Use shorter strokes";
const TOO_SHORT: &str = "Drag on the canvas to draw a wall";

// A fast drag can begin and end between two rendered frames.
#[derive(Default)]
pub(super) struct Stroke(Vec<(Vec2, Option<bool>)>);

impl macroquad::miniquad::EventHandler for Stroke {
    fn update(&mut self) {}
    fn draw(&mut self) {}
    fn mouse_button_down_event(&mut self, button: MouseButton, x: f32, y: f32) {
        if button == MouseButton::Left {
            self.0.push((vec2(x, y), Some(true)));
        }
    }
    fn mouse_motion_event(&mut self, x: f32, y: f32) {
        self.0.push((vec2(x, y), None));
    }
    fn mouse_button_up_event(&mut self, button: MouseButton, x: f32, y: f32) {
        if button == MouseButton::Left {
            self.0.push((vec2(x, y), Some(false)));
        }
    }
}

fn shift_down() -> bool {
    is_key_down(KeyCode::LeftShift) || is_key_down(KeyCode::RightShift)
}

// Douglas–Peucker with an extra check for a stroke doubling back along the same line.
fn split_at_bend(points: &[[f64; 2]], tolerance: f64) -> Option<usize> {
    let [x, y] = points[0];
    let end = points[points.len() - 1];
    let dx = end[0] - x;
    let dy = end[1] - y;
    let length = dx.hypot(dy);
    let (ux, uy) = if length > 0.0 {
        (dx / length, dy / length)
    } else {
        (0.0, 0.0)
    };
    let mut furthest = 0.0;
    let mut worst = tolerance;
    let mut split = None;
    for (i, &[px, py]) in points.iter().enumerate().take(points.len() - 1).skip(1) {
        let along = ((px - x) * ux + (py - y) * uy).clamp(0.0, length);
        let distance = (px - x - along * ux).hypot(py - y - along * uy);
        let deviation = distance.max(furthest - along);
        if deviation > worst {
            worst = deviation;
            split = Some(i);
        }
        furthest = along.max(furthest);
    }
    split
}

fn segments(
    points: &[[f64; 2]],
    width: &str,
    zoom: f64,
    straight: bool,
) -> Result<Vec<Rectangle>, String> {
    let thickness = width
        .trim()
        .replace(',', ".")
        .parse::<f64>()
        .ok()
        .filter(|v| v.is_finite() && *v > 0.0)
        .ok_or("Enter a positive wall thickness")?;
    let [start, .., end] = points else {
        return Err(TOO_SHORT.into());
    };
    let moved = |p: &[f64; 2]| (p[0] - start[0]).hypot(p[1] - start[1]) * zoom >= 6.0;
    if !moved(end) && (straight || !points.iter().any(moved)) {
        return Err(TOO_SHORT.into());
    }
    let tolerance = (thickness * zoom * 0.25).clamp(1.5, 3.0) / zoom;
    let mut pending = vec![points];
    let mut shapes = Vec::new();
    while let Some(part) = pending.pop() {
        if !straight && let Some(i) = split_at_bend(part, tolerance) {
            if shapes.len() + pending.len() + 2 > MAX_SEGMENTS {
                return Err(TOO_LONG.into());
            }
            pending.push(&part[i..]);
            pending.push(&part[..=i]);
            continue;
        }
        let [x, y] = part[0];
        let end = part[part.len() - 1];
        let dx = end[0] - x;
        let dy = end[1] - y;
        // Square caps overlap at bends, so adjacent rectangles never leave a gap.
        shapes.push(
            Rectangle::new(
                [x + dx * 0.5, y + dy * 0.5],
                thickness,
                dx.hypot(dy) + thickness,
            )
            .and_then(|rect| rect.rotated(dy.atan2(dx)))
            .map_err(|e| e.to_string())?,
        );
    }
    Ok(shapes)
}

impl App {
    pub(super) fn wall_input(&mut self, ctx: FrameContext, stroke: Stroke) {
        if self.tool != Tool::Wall {
            return;
        }
        let straight = shift_down();
        self.replay_stroke(ctx, stroke, screen_dpi_scale(), straight);
        if self.tool == Tool::Wall {
            if !self.wall_points.is_empty() && !is_mouse_button_down(MouseButton::Left) {
                self.finish_tool();
                self.notice = Some("Wall cancelled".into());
            } else {
                self.wall_pointer(ctx, None, straight);
            }
        }
    }

    fn replay_stroke(&mut self, ctx: FrameContext, stroke: Stroke, dpi: f32, straight: bool) {
        for (point, button) in stroke.0 {
            if self.tool != Tool::Wall {
                break;
            }
            let mouse = point / dpi;
            let on_canvas = ctx.area.contains(mouse);
            self.wall_pointer(
                FrameContext {
                    mouse,
                    on_canvas,
                    ..ctx
                },
                button,
                straight,
            );
        }
    }

    fn wall_pointer(&mut self, ctx: FrameContext, button: Option<bool>, straight: bool) {
        if !ctx.can_command || self.playback.state() != PlaybackState::Paused {
            self.finish_tool();
            return;
        }
        if self.wall_points.is_empty() {
            if !ctx.on_canvas || button != Some(true) {
                return;
            }
            self.notice = None;
        } else if !ctx.on_canvas {
            self.finish_tool();
            self.notice = Some("Wall cancelled".into());
            return;
        }
        let point = world_point(ctx.mouse, self.camera, self.zoom, ctx.area);
        if self.wall_points.last() != Some(&point) {
            self.wall_points.push(point);
        }
        if self.wall_points.len() > MAX_SAMPLES {
            self.finish_tool();
            self.notice = Some(TOO_LONG.into());
        } else if button == Some(false) {
            self.notice = Some(match self.place_wall(straight) {
                Ok(()) => "Wall added".into(),
                Err(e) => e,
            });
            self.finish_tool();
        }
    }

    fn wall_shapes(&self, straight: bool) -> Result<Vec<Rectangle>, String> {
        segments(
            &self.wall_points,
            &self.settings.wall_width,
            self.zoom,
            straight,
        )
    }

    fn place_wall(&mut self, straight: bool) -> Result<(), String> {
        let shapes = self.wall_shapes(straight)?;
        let mut next = self.world.clone();
        for shape in shapes {
            next.add_obstacle(shape).map_err(|e| e.to_string())?;
        }
        self.world = next;
        Ok(())
    }

    pub(super) fn draw_wall(&self, ctx: FrameContext) {
        if self.wall_points.len() < 2 {
            return;
        }
        if let Ok(shapes) = self.wall_shapes(shift_down()) {
            draw_walls(&shapes, self.camera, self.zoom, ctx.area, SELECTED, "");
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rust_playground::simulation::{Command, ScenePreset, Simulation};

    fn app() -> App {
        let mut app = App::from_world(
            Default::default(),
            Simulation::empty(Default::default()).unwrap(),
            Vec2::ZERO,
        );
        app.choose_tool(Tool::Wall);
        app
    }

    fn pointer(x: f32, y: f32) -> FrameContext {
        let area = Rect::new(300.0, 74.0, 800.0, 600.0);
        let mouse = vec2(x, y);
        FrameContext {
            area,
            mouse,
            on_canvas: area.contains(mouse),
            can_command: true,
        }
    }

    #[test]
    fn quick_drag_keeps_press_motion_and_release_in_one_frame() {
        use macroquad::miniquad::EventHandler;
        let mut app = app();
        let mut stroke = Stroke::default();
        stroke.mouse_button_down_event(MouseButton::Left, 1400., 748.);
        stroke.mouse_motion_event(1560., 748.);
        stroke.mouse_button_up_event(MouseButton::Left, 1560., 588.);
        app.replay_stroke(pointer(780., 294.), stroke, 2., false);
        assert_eq!(app.world.obstacles().len(), 2);
        assert_eq!(app.world.obstacles()[0].center(), [0.5, 0.]);
        assert_eq!(app.world.obstacles()[1].center(), [1., 0.5]);
    }

    #[test]
    fn stroke_keeps_bends_merges_straight_samples_and_round_trips() {
        let mut app = app();
        app.settings.wall_width = "0,25".into();
        app.wall_pointer(pointer(700.0, 374.0), Some(true), false);
        for x in [701.0, 720.0, 740.0, 780.0] {
            app.wall_pointer(pointer(x, 374.0), None, false);
        }
        assert!(app.world.obstacles().is_empty());
        app.wall_pointer(pointer(860.0, 294.0), Some(false), false);
        let wall = app.world.obstacles();
        assert_eq!(wall.len(), 2);
        assert!(
            wall.iter()
                .all(|r| r.width() == 0.25 && r.contains([1.0, 0.0]))
        );
        assert!((wall[1].angle() - std::f64::consts::FRAC_PI_4).abs() < 1e-10);
        assert!(wall[1].contains([2.0, 1.0]));
        assert_eq!(app.world.restarted().unwrap().obstacles(), wall);
        let preset = ScenePreset::capture(&app.world);
        assert_eq!(ScenePreset::parse(&preset.to_text()).unwrap(), preset);
        assert!(app.tool == Tool::Inspect && app.wall_points.is_empty());
    }

    #[test]
    fn jittery_straight_drag_uses_one_rectangle_even_above_the_segment_limit() {
        let mut app = app();
        app.wall_pointer(pointer(400., 374.), Some(true), false);
        for i in 1..600 {
            let jitter = if i % 2 == 0 { 2.0 } else { -2.0 };
            app.wall_pointer(pointer(400. + i as f32, 374. + jitter), None, false);
        }
        let end = pointer(1000., 374.);
        app.wall_pointer(end, None, false);
        let preview = app.wall_shapes(false).unwrap();
        assert_eq!(preview.len(), 1);
        assert_eq!(preview[0].center(), [0., 0.]);
        app.wall_pointer(end, Some(false), false);
        assert_eq!(app.world.obstacles(), preview);
    }

    #[test]
    fn preserves_collinear_backtracking_and_return_to_the_start() {
        let path = [[0., 0.], [2., 0.], [1., 0.], [3., 0.]];
        let wall = segments(&path, "0.2", 80., false).unwrap();
        assert_eq!(wall.len(), 3);
        assert_eq!(wall[1].angle(), std::f64::consts::PI);
        let back = [[0., 0.], [1., 0.], [0., 0.]];
        assert_eq!(segments(&back, "0.2", 80., false).unwrap().len(), 2);
        assert!(segments(&back, "0.2", 80., true).is_err());
    }

    #[test]
    fn shift_preview_and_commit_use_only_endpoints_but_still_validate_agents() {
        let mut app = app();
        app.wall_pointer(pointer(620., 374.), Some(true), false);
        app.wall_pointer(pointer(700., 294.), None, false);
        app.wall_pointer(pointer(780., 374.), None, true);
        let preview = app.wall_shapes(true).unwrap();
        assert_eq!(preview, [Rectangle::new([0., 0.], 0.2, 2.2).unwrap()]);
        assert_eq!(app.wall_shapes(false).unwrap().len(), 2);
        app.world = Simulation::seeded(Default::default(), 1, 0.01, 42).unwrap();
        assert!(app.place_wall(true).is_err());
        assert!(app.world.obstacles().is_empty());
        app.world = Simulation::empty(Default::default()).unwrap();
        app.wall_pointer(pointer(780., 374.), Some(false), true);
        assert_eq!(app.world.obstacles(), preview);
    }

    #[test]
    fn invalid_last_segment_preserves_original_scene_and_history() {
        let mut app = app();
        app.world = Simulation::seeded(Default::default(), 1, 0.01, 42).unwrap();
        app.world
            .add_obstacle(Rectangle::new([5.0, 5.0], 1.0, 1.0).unwrap())
            .unwrap();
        app.world
            .set_command(Command::Gather {
                center: [2.0, 0.0],
                radius: 0.5,
            })
            .unwrap();
        let before = app.world.clone();
        for end in [[0.0, 0.0], [2.0, 0.0]] {
            app.wall_points = vec![[-2.0, 2.0], [2.0, 2.0], end];
            assert!(app.place_wall(false).is_err());
            assert_eq!(app.world.obstacles(), before.obstacles());
            assert_eq!(app.world.agents(), before.agents());
            assert_eq!(app.world.events().len(), before.events().len());
        }
    }

    #[test]
    fn cancelled_strokes_and_invalid_width_never_create_obstacles() {
        for action in 0..4 {
            let mut app = app();
            app.wall_pointer(pointer(700.0, 374.0), Some(true), false);
            app.wall_pointer(pointer(780.0, 374.0), None, false);
            match action {
                0 => app.finish_tool(),
                1 => app.wall_pointer(pointer(250.0, 374.0), None, false),
                2 => app.settings.wall_width = "NaN".into(),
                _ => app.playback.toggle(),
            }
            if app.tool == Tool::Wall {
                app.wall_pointer(pointer(840.0, 374.0), Some(false), false);
            }
            assert!(app.wall_points.is_empty());
            assert!(app.tool == Tool::Inspect);
            assert!(app.world.obstacles().is_empty());
        }
    }

    #[test]
    fn overlong_stroke_is_cancelled_in_full() {
        let mut app = app();
        for i in 0..=MAX_SEGMENTS {
            let x = if i % 2 == 0 { 700.0 } else { 720.0 };
            app.wall_pointer(pointer(x, 374.0), (i == 0).then_some(true), false);
        }
        assert_eq!(app.wall_points.len(), MAX_SEGMENTS + 1);
        assert_eq!(app.wall_shapes(false).unwrap().len(), MAX_SEGMENTS);
        app.wall_pointer(pointer(740.0, 400.0), Some(false), false);
        assert!(app.tool == Tool::Inspect && app.wall_points.is_empty());
        assert_eq!(app.notice.as_deref(), Some(TOO_LONG));
        assert!(app.world.obstacles().is_empty());
        assert!(app.world.events().is_empty());
    }

    #[test]
    fn raw_sample_limit_cancels_the_unfinished_stroke() {
        let mut app = app();
        app.wall_points = vec![[0., 0.]; MAX_SAMPLES];
        app.wall_pointer(pointer(740., 400.), None, false);
        assert!(app.tool == Tool::Inspect && app.wall_points.is_empty());
        assert_eq!(app.notice.as_deref(), Some(TOO_LONG));
    }
}
