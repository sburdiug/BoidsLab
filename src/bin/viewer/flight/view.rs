use super::*;
use macroquad::camera::Camera;
use std::{collections::HashMap, sync::LazyLock};

pub(super) struct Orbit {
    center: Vec3,
    yaw: f32,
    pitch: f32,
    distance: f32,
    last: Option<Vec2>,
}

impl Orbit {
    pub fn fit(world: &World) -> Self {
        let (mut lo, mut hi) = world.terrain().map_or(
            (V::splat(f64::INFINITY), V::splat(f64::NEG_INFINITY)),
            |t| (t.min, t.max),
        );
        let mut include = |p: V, r: f64| {
            lo = lo.min(p - r);
            hi = hi.max(p + r);
        };
        for a in world.agents() {
            include(a.position, 0.5);
        }
        for g in world.groups() {
            match &g.command {
                Command::Gather { center, radius } => include(*center, *radius),
                Command::Route { points, width } => {
                    for p in points {
                        include(*p, width * 0.5)
                    }
                }
                _ => {}
            }
        }
        for f in world.fields() {
            include(f.center, f.size.max_element() * 0.5);
        }
        if !lo.is_finite() {
            lo = V::new(-8., -6., 0.);
            hi = V::new(8., 6., 3.);
        }
        let extent = (hi - lo).as_vec3();
        Self {
            center: ((hi + lo) * 0.5).as_vec3(),
            yaw: 0.38,
            pitch: 0.59,
            distance: (extent.x.max(extent.y) * 1.23 + extent.z * 0.85).max(4.),
            last: None,
        }
    }

    pub fn top(&mut self) {
        self.yaw = 0.;
        self.pitch = 1.569;
    }
    pub fn focus(&mut self, p: V) {
        self.center = p.as_vec3();
        self.distance = 6.;
    }

    pub fn update(&mut self, area: Rect, mouse: Vec2, zoom: f32) -> Camera3D {
        if area.contains(mouse) {
            if let Some(prev) = self.last {
                let d = mouse - prev;
                if is_mouse_button_down(MouseButton::Right) {
                    self.yaw -= d.x * 0.007;
                    self.pitch = (self.pitch + d.y * 0.006).clamp(0.055, 1.569);
                } else if is_mouse_button_down(MouseButton::Middle) {
                    let right = vec3(self.yaw.cos(), self.yaw.sin(), 0.);
                    let up = Vec3::Z.cross(right) * self.pitch.sin() + Vec3::Z * self.pitch.cos();
                    self.center += (up * d.y - right * d.x) * (self.distance * 0.83 / area.h);
                }
            }
            self.distance = (self.distance * 0.88_f32.powf(zoom)).clamp(0.3, 3e7);
            self.last = Some(mouse);
        } else {
            self.last = None;
        }
        let dir = vec3(
            self.yaw.sin() * self.pitch.cos(),
            -self.yaw.cos() * self.pitch.cos(),
            self.pitch.sin(),
        );
        let px = |v: f32| (v * screen_dpi_scale()).round() as i32;
        Camera3D {
            position: self.center + dir * self.distance,
            target: self.center,
            up: Vec3::Z,
            aspect: Some(area.w / area.h),
            viewport: Some((px(area.x), px(FOOTER), px(area.w), px(area.h))),
            z_near: self.distance * 0.001,
            z_far: (self.distance * 100.).max(500.),
            ..Default::default()
        }
    }

    fn spacing(&self) -> f32 {
        2.0_f32.powf((self.distance / 32.).log2().round())
    }
}

pub(super) fn plane(cam: &Camera3D, area: Rect, mouse: Vec2, z: f64) -> Option<V> {
    let uv = (mouse - area.point()) / area.size();
    let near = cam
        .matrix()
        .inverse()
        .project_point3(vec3(uv.x * 2. - 1., 1. - uv.y * 2., -1.));
    let d = (near - cam.position).as_dvec3();
    let t = (z - cam.position.z as f64) / d.z;
    let mut p = cam.position.as_dvec3() + d * t;
    p.z = z;
    (t > 0. && p.is_finite() && p.abs().max_element() <= 1e7).then_some(p)
}

fn project(matrix: Mat4, area: Rect, p: Vec3) -> Option<Vec2> {
    let ndc = matrix.project_point3(p);
    let xy = area.point() + area.size() * vec2(1. + ndc.x, 1. - ndc.y) * 0.5;
    (ndc.z.abs() <= 1. && area.contains(xy)).then_some(xy)
}

pub(super) struct Meshes {
    pub(super) terrain: Vec<Mesh>,
    terrain_bounds: Vec<(Vec3, Vec3)>,
    full: Marker,
    small: Marker,
    visible: Vec<(usize, f32)>,
}

struct Marker {
    unit: Vec<Vec3>,
    body: Mesh,
}

pub(super) fn meshes(world: &World) -> Meshes {
    let terrain = terrain_meshes(world);
    let terrain_bounds = terrain
        .iter()
        .map(|mesh| {
            let mut lo = Vec3::splat(f32::INFINITY);
            let mut hi = -lo;
            for v in &mesh.vertices {
                lo = lo.min(v.position);
                hi = hi.max(v.position);
            }
            ((lo + hi) * 0.5, (hi - lo) * 0.5)
        })
        .collect();
    Meshes {
        terrain,
        terrain_bounds,
        full: marker_mesh(5),
        small: marker_mesh(3),
        visible: Vec::new(),
    }
}

// Bound every vertex of a box in clip space. Including the largest possible w
// keeps boxes crossing a screen edge or the camera plane visible.
fn in_view(matrix: Mat4, center: Vec3, half: Vec3) -> bool {
    let clip = matrix * center.extend(1.);
    let roundoff = matrix.abs() * center.abs().extend(1.) * (4. * f32::EPSILON);
    let radius = matrix.abs() * half.extend(0.) + roundoff;
    clip.truncate()
        .abs()
        .cmple(radius.truncate() + (clip.w + radius.w))
        .all()
}

fn marker_mesh(rings: u16) -> Marker {
    const SLICES: u16 = 8;
    let mut unit = vec![-Vec3::Y];
    let mut indices = Vec::new();
    for row in 0..rings {
        let latitude = std::f32::consts::PI * ((row + 1) as f32 / (rings + 1) as f32 - 0.5);
        let (y, r) = latitude.sin_cos();
        for col in 0..SLICES {
            let (x, z) = (std::f32::consts::TAU * col as f32 / SLICES as f32).sin_cos();
            unit.push(vec3(r * x, y, r * z));
            let a = 1 + row * SLICES + col;
            let b = 1 + row * SLICES + (col + 1) % SLICES;
            if row == 0 {
                indices.extend([0, b, a]);
            } else {
                indices.extend([a - SLICES, b, a, a - SLICES, b - SLICES, b]);
            }
            if row == rings - 1 {
                indices.extend([a, b, 1 + rings * SLICES]);
            }
        }
    }
    unit.push(Vec3::Y);
    let body = Mesh {
        vertices: vec![Vertex::new2(Vec3::ZERO, Vec2::ZERO, WHITE); unit.len()],
        indices,
        texture: None,
    };
    Marker { unit, body }
}

impl Marker {
    fn place(&mut self, p: Vec3, radius: f32, color: Color) -> &Mesh {
        let rgba = color.into();
        for (v, dir) in self.body.vertices.iter_mut().zip(&self.unit) {
            v.position = p + *dir * radius;
            v.color = rgba;
        }
        &self.body
    }
}

fn terrain_meshes(world: &World) -> Vec<Mesh> {
    let Some(t) = world.terrain() else {
        return vec![];
    };
    // Macroquad clamps indices and vertices independently. Keep whole faces.
    let conf = macroquad::conf::Conf::default();
    let capacity = conf
        .draw_call_vertex_capacity
        .min(conf.draw_call_index_capacity);
    let faces = (capacity - 1) / 3;
    let mut batches = Vec::new();
    let mut shared = HashMap::new();
    let light = vec3(-0.4, -0.5, 0.77).normalize();
    for (i, tri) in t.triangles().enumerate() {
        if i % faces == 0 {
            shared.clear();
            let count = (t.triangles().len() - i).min(faces) * 3;
            batches.push(Mesh {
                vertices: Vec::with_capacity(count),
                indices: Vec::with_capacity(count),
                texture: None,
            });
        }
        let batch = batches.last_mut().unwrap();
        let [a, b, c] = tri.map(|p| p.as_vec3());
        let normal = (b - a).cross(c - a).normalize_or_zero();
        let shade = 0.58 + 0.42 * normal.dot(light).max(0.);
        for p in [a, b, c] {
            let height = (p.z - t.min.z as f32) / (t.max.z - t.min.z).max(0.01) as f32;
            let base = if height < 0.001 && normal.z.abs() > 0.99 {
                vec3(0.15, 0.24, 0.31)
            } else {
                vec3(0.29, 0.47, 0.59) + vec3(0.23, 0.2, 0.15) * height
            };
            let vertex = Vertex::new2(
                p,
                Vec2::ZERO,
                Color::new(base.x * shade, base.y * shade, base.z * shade, 1.),
            );
            // Share only identical shaded vertices, preserving hard edges.
            let key = (p.to_array().map(f32::to_bits), vertex.color);
            batch.indices.push(*shared.entry(key).or_insert_with(|| {
                let id = batch.vertices.len() as u16;
                batch.vertices.push(vertex);
                id
            }));
        }
    }
    batches
}

fn ring_stride(pixels: f32) -> usize {
    // At most 0.4 px between a chord and the arc it replaces.
    if pixels <= 6. {
        4
    } else if pixels <= 11. {
        3
    } else if pixels <= 26. {
        2
    } else {
        1
    }
}

fn ring(p: Vec3, x: Vec3, y: Vec3, color: Color, stride: usize) {
    static CIRCLE: LazyLock<[(f32, f32); 36]> = LazyLock::new(|| {
        std::array::from_fn(|i| ((i + 1) as f32 * std::f32::consts::TAU / 36.).sin_cos())
    });
    let mut prev = p + x;
    for &(s, c) in CIRCLE.iter().skip(stride - 1).step_by(stride) {
        let q = p + x * c + y * s;
        draw_line_3d(prev, q, color);
        prev = q;
    }
}

fn sphere(p: Vec3, r: f32, col: Color) {
    for (x, y) in [(Vec3::X, Vec3::Y), (Vec3::X, Vec3::Z), (Vec3::Y, Vec3::Z)] {
        ring(p, x * r, y * r, col, 1);
    }
}

fn tube(points: &[V], radius: f32, color: Color) {
    for pair in points.windows(2) {
        let [a, b] = [pair[0].as_vec3(), pair[1].as_vec3()];
        let Some(dir) = (b - a).try_normalize() else {
            continue;
        };
        let u = dir.any_orthonormal_vector() * radius;
        let v = dir.cross(u);
        for offset in [Vec3::ZERO, u, -u, v, -v] {
            draw_line_3d(a + offset, b + offset, color);
        }
        ring(a, u, v, color, 1);
        ring(b, u, v, color, 1);
    }
    if let Some(p) = points.last() {
        sphere(p.as_vec3(), radius, color);
    }
}

fn group_color(id: usize) -> Color {
    [MINT, SKYBLUE, ORANGE, PINK, LIME, VIOLET][id % 6]
}

fn goal_marker(matrix: Mat4, area: Rect, point: V) {
    if let Some(p) = project(matrix, area, point.as_vec3()) {
        draw_poly(p.x, p.y, 4, 9., 0., BG);
        draw_poly(p.x, p.y, 4, 7., 0., ORANGE);
        draw_poly(p.x, p.y, 4, 3., 0., BG);
    }
}

impl Lab {
    fn enclosed_preview(&self, cursor: V, fits: bool) -> Option<V> {
        let target = match self.tool {
            Tool::Gather => self.gesture.map_or(cursor, |(start, _)| start),
            Tool::Fly | Tool::Follow | Tool::Route => cursor,
            _ => return None,
        };
        ((target != cursor || !fits) && self.world.enclosed(target)).then_some(target)
    }

    pub(super) fn pick(&self, cam: &Camera3D, area: Rect, mouse: Vec2) -> Option<usize> {
        let matrix = cam.matrix();
        self.positions
            .iter()
            .enumerate()
            .filter_map(|(i, &point)| {
                let a = &self.world.agents()[i];
                if self.isolate && a.group != self.group {
                    return None;
                }
                let distance = point.distance(cam.position);
                let d = mouse.distance(project(matrix, area, point)?);
                let r = self.world.groups()[a.group].config.body_radius as f32 * area.h
                    / (distance * 0.83);
                (d < r.max(11.)).then_some((i, distance))
            })
            .min_by(|a, b| a.1.total_cmp(&b.1))
            .map(|a| a.0)
    }

    pub(super) fn paint(&mut self, cam: &Camera3D, area: Rect, cursor: Option<V>) {
        set_camera(cam);
        let matrix = cam.matrix();
        let focal = area.h * 0.5 / (cam.fovy * 0.5).tan();
        let pixels = |p: Vec3, radius: f32| {
            let depth = matrix.row(3).dot(p.extend(1.));
            if depth <= radius {
                return f32::INFINITY;
            }
            // Increase detail towards the edges of a perspective view.
            focal * radius * p.distance(cam.position) / (depth * (depth - radius))
        };
        let grid = self.orbit.spacing();
        let z = self.world.floor() as f32 + grid * 0.012;
        for (mesh, &(center, half)) in self.meshes.terrain.iter().zip(&self.meshes.terrain_bounds) {
            if in_view(matrix, center, half) {
                draw_mesh(mesh);
            }
        }
        // Keep opaque triangles contiguous. Switching to lines for each agent
        // forces Macroquad to end the GPU batch twice per body.
        self.meshes.visible.clear();
        for (i, &p) in self.positions.iter().enumerate() {
            let a = &self.world.agents()[i];
            if self.isolate && a.group != self.group {
                continue;
            }
            let r = self.world.groups()[a.group].config.body_radius as f32;
            let marker = r.max(cam.position.distance(p) * 3.2 / area.h);
            // Include the complete altitude line, ground ring and velocity arrow.
            // The inspected agent can additionally have a much larger sight sphere.
            let drop = Vec3::Z * ((p.z - z) * 0.5);
            if Some(i) != self.selected && !in_view(matrix, p - drop, drop.abs() + 3. * marker) {
                continue;
            }
            self.meshes.visible.push((i, marker));
            let col = if a.state == AgentState::Terminated {
                DEAD
            } else if Some(i) == self.selected {
                SELECTED
            } else {
                group_color(a.group)
            };
            let body = if Some(i) != self.selected && pixels(p, marker) <= 5. {
                &mut self.meshes.small
            } else {
                &mut self.meshes.full
            };
            draw_mesh(body.place(p, marker, col));
        }
        let origin = (self.orbit.center.truncate() / grid).round() * grid;
        for i in -32..=32 {
            for (along, across) in [(Vec2::X, Vec2::Y), (Vec2::Y, Vec2::X)] {
                let middle = origin + across * i as f32 * grid;
                let color = if middle.dot(across).abs() < 0.01 * grid {
                    Color::from_hex(0x54859b)
                } else if i % 5 == 0 {
                    Color::from_hex(0x365364)
                } else {
                    Color::from_hex(0x2a4356)
                };
                let d = along * 32. * grid;
                draw_line_3d((middle - d).extend(z), (middle + d).extend(z), color);
            }
        }
        for f in self.world.fields() {
            let p = f.center.as_vec3();
            draw_cube_wires(
                p,
                f.size.as_vec3(),
                if f.wind != V::ZERO { SKYBLUE } else { VIOLET },
            );
            draw_line_3d(p, p + f.wind.as_vec3(), SKYBLUE);
        }
        for (i, g) in self.world.groups().iter().enumerate() {
            if self.isolate && i != self.group {
                continue;
            }
            let col = if i == self.group {
                SELECTED
            } else {
                group_color(i)
            };
            match &g.command {
                Command::Gather { center, radius } => {
                    let p = center.as_vec3();
                    sphere(p, *radius as f32, col);
                    draw_line_3d(p, p.truncate().extend(z), col);
                    ring(
                        p.truncate().extend(z),
                        Vec3::X * 0.16,
                        Vec3::Y * 0.16,
                        col,
                        1,
                    );
                }
                Command::Route { points, width } => tube(points, *width as f32 / 2., col),
                _ => {}
            }
        }
        let width = number(&self.width).unwrap_or(1.) as f32;
        if width.is_finite() && width > 0. {
            tube(&self.draft, width * 0.5, SELECTED);
        }
        let mut preview = None;
        if let Some(q) = cursor
            && self.tool != Tool::Inspect
        {
            let p = q.as_vec3();
            let body = if self.tool == Tool::AddAgents {
                number(&self.settings.values[11]).unwrap_or(0.1)
            } else {
                self.world
                    .groups()
                    .get(self.group)
                    .map_or(0.1, |g| g.config.body_radius)
            };
            let fits = self.world.fits(q, body);
            preview = self.enclosed_preview(q, fits);
            let col = if preview.is_some() {
                ORANGE
            } else if fits {
                MINT
            } else {
                DEAD
            };
            draw_line_3d(p, p.truncate().extend(z), col);
            for axis in [Vec3::X, Vec3::Y, Vec3::Z] {
                draw_line_3d(p - axis * 0.25, p + axis * 0.25, col);
            }
            if let Some(start) = self.draft.last() {
                draw_line_3d(start.as_vec3(), p, SELECTED);
            }
            if matches!(self.tool, Tool::Noise | Tool::Wind) {
                if let Ok(field) = self.field(q) {
                    draw_cube_wires(p, field.size.as_vec3(), col);
                }
            } else {
                let mut center = p;
                let mut radius = match self.tool {
                    Tool::AddAgents => self.settings.values[2].parse().unwrap_or(0.),
                    Tool::Route => width / 2.,
                    Tool::Spread => number(&self.gap).unwrap_or(0.) as f32,
                    _ => number(&self.radius).unwrap_or(0.) as f32,
                };
                if let Some((start, _)) = self.gesture
                    && self.tool != Tool::Follow
                {
                    draw_line_3d(start.as_vec3(), p, SELECTED);
                    if self.tool != Tool::Fly {
                        center = start.as_vec3();
                        radius = center.distance(p);
                    }
                }
                if radius > 0. && radius.is_finite() {
                    sphere(center, radius, col);
                }
            }
        }
        for &(i, marker) in &self.meshes.visible {
            let p = self.positions[i];
            let a = &self.world.agents()[i];
            let foot = p.truncate().extend(z);
            draw_line_3d(foot, p, Color::from_hex(0x58858c));
            ring(
                foot,
                Vec3::X * marker,
                Vec3::Y * marker,
                BG,
                ring_stride(pixels(foot, marker)),
            );
            if a.state == AgentState::Arrived {
                let r = marker * 1.6;
                ring(p, Vec3::X * r, Vec3::Y * r, TEXT, ring_stride(pixels(p, r)));
            }
            if let Some(dir) = a.velocity.as_vec3().try_normalize() {
                let side = dir
                    .cross((cam.position - p).normalize_or_zero())
                    .normalize_or_zero();
                let tip = p + dir * marker * 3.;
                for sign in [-1., 1.] {
                    draw_line_3d(tip, p + side * marker * sign, TEXT);
                }
            }
            if self.selected == Some(i) {
                let c = self.world.groups()[a.group].config;
                sphere(p, c.body_radius as f32, WHITE);
                if self.sight {
                    sphere(p, c.neighbor_radius as f32, SKYBLUE);
                }
                if let Some(dir) = a.avoidance.as_vec3().try_normalize() {
                    let tip = p + dir * marker * 6.;
                    draw_line_3d(p, tip, ORANGE);
                    let side = dir.cross(cam.position - p).normalize_or_zero();
                    for sign in [-1., 1.] {
                        draw_line_3d(tip, tip + (side * sign - dir * 1.6) * marker, ORANGE);
                    }
                }
            }
        }
        set_default_camera();
        // Draw only enclosed goals over the terrain. Ordinary targets retain depth.
        for (i, group) in self.world.groups().iter().enumerate() {
            if (!self.isolate || i == self.group)
                && let Some(p) = group.enclosed_goal()
                && Some(p) != preview
            {
                goal_marker(matrix, area, p);
            }
        }
        if let Some(&p) = self.draft.last()
            && Some(p) != preview
            && self.world.enclosed(p)
        {
            goal_marker(matrix, area, p);
        }
        if let Some(p) = preview {
            goal_marker(matrix, area, p);
        }
        let at = vec2(area.x + 58., area.y + area.h - 56.);
        let matrix = Mat4::look_at_rh(cam.position, cam.target, cam.up);
        for (dir, name, col) in [
            (Vec3::X, "X", DEAD),
            (Vec3::Y, "Y", MINT),
            (Vec3::Z, "Z", SKYBLUE),
        ] {
            let d = matrix.transform_vector3(dir).truncate() * vec2(1., -1.);
            let end = at + d * 30.;
            draw_line(at.x, at.y, end.x, end.y, 2., col);
            label(name, end.x + d.x * 9. - 4., end.y + d.y * 9. + 5., 14., col);
        }
        let x = area.x + 16.;
        let y = area.y + 24.;
        fitted(
            &format!(
                "{}  {} {}    ·    Z  {:.1} … {:.1} {}",
                tr("Grid"),
                grid,
                tr("m"),
                self.world.floor(),
                self.world.ceiling(),
                tr("m")
            ),
            x,
            y,
            15.,
            area.w - 32.,
            TEXT,
        );
        if let Some(p) = cursor {
            label(
                &format!("X  {:.2}    Y  {:.2}    Z  {:.2}", p.x, p.y, p.z),
                x,
                y + 21.,
                15.,
                MINT,
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn marker_reuses_a_closed_sphere_at_each_size_and_color() {
        let mut meshes = meshes(&World::new(None));
        for (marker, counts) in [
            (&mut meshes.full, (42, 240)),
            (&mut meshes.small, (26, 144)),
        ] {
            let initial = marker.body.vertices.as_ptr();
            for (center, radius, color) in [(Vec3::X, 0.1, MINT), (-Vec3::Z, 2., DEAD)] {
                let sphere = marker.place(center, radius, color);
                assert_eq!(sphere.vertices.as_ptr(), initial);
                assert_eq!((sphere.vertices.len(), sphere.indices.len()), counts);
                for v in &sphere.vertices {
                    assert!((v.position.distance(center) - radius).abs() < 1e-6);
                    assert_eq!(v.color, <[u8; 4]>::from(color));
                }
                for face in sphere.indices.as_chunks::<3>().0 {
                    let [a, b, c] = face.map(|i| sphere.vertices[i as usize].position - center);
                    assert!((b - a).cross(c - a).dot(a) > 0.);
                }
            }
        }
    }

    #[test]
    fn small_rings_close_and_use_subpixel_chords() {
        for radius in 1..=26 {
            let stride = ring_stride(radius as f32);
            assert_eq!(36 % stride, 0);
            let angle = std::f32::consts::PI * stride as f32 / 36.;
            assert!(radius as f32 * (1. - angle.cos()) < 0.4);
        }
        assert_eq!(ring_stride(4.), 4);
        assert_eq!(ring_stride(27.), 1);
    }

    #[test]
    fn culling_keeps_partially_visible_boxes_and_altitude_lines() {
        let projection = Mat4::perspective_rh_gl(std::f32::consts::FRAC_PI_2, 1., 0.1, 100.);
        let view = Mat4::look_at_rh(-Vec3::Y * 2., Vec3::ZERO, Vec3::Z);
        let m = projection * view;
        assert!(!in_view(m, Vec3::X * 3., Vec3::splat(0.1)));
        assert!(!in_view(m, -Vec3::Y * 4., Vec3::ONE));
        assert!(in_view(m, Vec3::X * 3., Vec3::X * 1.1));
        assert!(in_view(m, Vec3::Z * 5., Vec3::Z * 5.));
        assert!(in_view(m, -Vec3::Y * 2., Vec3::ONE));
    }

    #[test]
    fn enclosed_goal_preview_uses_the_same_endpoint_as_the_tool() {
        let mut lab = Lab::demo();
        let hidden = V::Z;
        let outside = V::new(-8., 0., 1.);
        for tool in [Tool::Gather, Tool::Route, Tool::Follow, Tool::Fly] {
            lab.choose(tool);
            assert_eq!(lab.enclosed_preview(hidden, false), Some(hidden));
            assert_eq!(lab.enclosed_preview(outside, true), None);
            lab.gesture = Some((hidden, Vec2::ZERO));
            assert_eq!(
                lab.enclosed_preview(outside, true),
                (tool == Tool::Gather).then_some(hidden)
            );
        }
        lab.choose(Tool::AddAgents);
        assert_eq!(lab.enclosed_preview(hidden, false), None);
    }

    #[test]
    fn large_terrain_batches_preserve_all_faces_and_share_vertices() {
        let mut obj = String::new();
        for x in 0..=1000 {
            obj.push_str(&format!("v {x} 0 0\nv {x} 1 0\n"));
            if x > 0 {
                obj.push_str("f -4 -2 -1 -3\n");
            }
        }
        let terrain = Terrain::obj(obj.as_bytes(), false, 1.).unwrap();
        let world = World::new(Some(terrain));
        let meshes = meshes(&world);
        let visible = meshes
            .terrain_bounds
            .iter()
            .map(|&(center, half)| in_view(Mat4::IDENTITY, center, half));
        assert!(visible.eq([true, false]));
        let batches = meshes.terrain;
        let conf = macroquad::conf::Conf::default();
        assert_eq!(batches.iter().map(|m| m.indices.len()).sum::<usize>(), 6000);
        for m in batches {
            assert!(m.vertices.len() < conf.draw_call_vertex_capacity);
            assert!(m.indices.len() < conf.draw_call_index_capacity);
            assert_eq!(m.indices.len() % 3, 0);
            assert!(m.vertices.len() < m.indices.len());
            assert!(m.indices.iter().all(|&i| (i as usize) < m.vertices.len()));
        }
    }
}
