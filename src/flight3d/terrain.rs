use glam::DVec3 as V;
use parry3d_f64::{
    na::{Isometry3, Point3, Vector3},
    query::{PointQuery, Ray, RayCast, ShapeCastOptions, cast_shapes},
    shape::{Ball, TriMesh},
};
use std::{io::Read, path::Path};

const MAX_BYTES: usize = 32 * 1024 * 1024;
const MAX_TRIANGLES: usize = 250_000;

pub struct Terrain {
    mesh: TriMesh,
    pub min: V,
    pub max: V,
}

impl Terrain {
    pub fn plain() -> Self {
        Self::obj(include_bytes!("../../assets/plain.obj"), true, 1.).expect("Blender plain")
    }

    pub fn load(path: &Path, y_up: bool, scale: f64) -> Result<Self, String> {
        let mut bytes = Vec::new();
        std::fs::File::open(path)
            .and_then(|f| f.take(MAX_BYTES as u64 + 1).read_to_end(&mut bytes))
            .map_err(|e| e.to_string())?;
        Self::obj(&bytes, y_up, scale)
    }

    /// Wavefront geometry only. Never resolve external material or texture paths.
    pub fn obj(mut bytes: &[u8], y_up: bool, scale: f64) -> Result<Self, String> {
        if bytes.len() > MAX_BYTES || !scale.is_finite() || scale <= 0. {
            return Err("Check OBJ size and scale".into());
        }
        let options = tobj::LoadOptions {
            triangulate: true,
            ignore_lines: true,
            ignore_points: true,
            ..Default::default()
        };
        let (models, _) = tobj::load_obj_buf(&mut bytes, &options, |_| Ok(Default::default()))
            .map_err(|_| "Invalid OBJ geometry")?;
        let mut vertices = Vec::new();
        let mut faces = Vec::new();
        let mut min = V::splat(f64::INFINITY);
        let mut max = -min;
        for model in models {
            let base = vertices.len() as u32;
            let mesh = model.mesh;
            for xyz in mesh.positions.as_chunks::<3>().0 {
                let p = if y_up {
                    V::new(xyz[0], -xyz[2], xyz[1])
                } else {
                    V::from_slice(xyz)
                } * scale;
                if !p.is_finite() || p.abs().max_element() > 1e6 {
                    return Err("Invalid OBJ geometry".into());
                }
                min = min.min(p);
                max = max.max(p);
                vertices.push(Point3::from(p.to_array()));
            }
            for tri in mesh.indices.as_chunks::<3>().0 {
                let [a, b, c] = [tri[0], tri[1], tri[2]].map(|i| i + base);
                let v = |index: u32| vertices[index as usize];
                if (v(b) - v(a)).cross(&(v(c) - v(a))).norm_squared() > 1e-24 {
                    faces.push([a, b, c]);
                }
                if faces.len() > MAX_TRIANGLES {
                    return Err("Simplify OBJ to 250000 triangles".into());
                }
            }
        }
        let mesh = TriMesh::new(vertices, faces).map_err(|_| "Invalid OBJ geometry")?;
        Ok(Self { mesh, min, max })
    }

    pub fn triangles(&self) -> impl ExactSizeIterator<Item = [V; 3]> + '_ {
        self.mesh
            .triangles()
            .map(|t| [t.a, t.b, t.c].map(|p| V::new(p.x, p.y, p.z)))
    }

    pub fn nearest(&self, p: V) -> V {
        let q = self
            .mesh
            .project_local_point(&p.to_array().into(), false)
            .point;
        V::new(q.x, q.y, q.z)
    }

    pub fn distance(&self, p: V) -> f64 {
        self.nearest(p).distance(p)
    }

    // Odd parity above a point means below a terrain sheet or inside a closed solid.
    fn buried(&self, p: V) -> bool {
        let mut ray = Ray::new(p.to_array().into(), Vector3::z());
        let mut inside = false;
        while ray.origin.z <= self.max.z {
            let Some(t) = self
                .mesh
                .cast_local_ray(&ray, self.max.z - ray.origin.z + 1., false)
            else {
                break;
            };
            inside = !inside;
            ray.origin.z += t + 1e-7;
        }
        inside
    }

    // Trace from a hidden target outwards so an unrelated foreground wall
    // cannot become the destination. OBJ winding may point either way.
    pub(super) fn exit(&self, p: V, dir: V) -> Option<(V, V)> {
        let ray = Ray::new(p.to_array().into(), dir.to_array().into());
        let hit =
            self.mesh
                .cast_local_ray_and_get_normal(&ray, (self.max - self.min).length(), false)?;
        let n = V::new(hit.normal.x, hit.normal.y, hit.normal.z);
        Some((
            p + dir * hit.time_of_impact,
            if dir.dot(n) < 0. { -n } else { n },
        ))
    }

    fn sweep(&self, p: V, delta: V, r: f64) -> Option<f64> {
        cast_shapes(
            &Isometry3::identity(),
            &Vector3::zeros(),
            &self.mesh,
            &Isometry3::translation(p.x, p.y, p.z),
            &delta.to_array().into(),
            &Ball::new(r),
            ShapeCastOptions::with_max_time_of_impact(1.0),
        )
        .expect("TriMesh vs Ball is supported")
        .map(|hit| hit.time_of_impact)
    }
}

impl super::World {
    /// A target may be inside the model. A body must always start in free space.
    pub fn enclosed(&self, p: V) -> bool {
        p.is_finite()
            && p.z > self.floor
            && p.z < self.ceiling
            && self.terrain.as_ref().is_some_and(|t| {
                p.cmpge(t.min).all() && p.cmple(t.max).all() && t.buried(p) && t.distance(p) > 1e-7
            })
    }

    pub fn clearance(&self, p: V) -> f64 {
        let bounds = (p.z - self.floor).min(self.ceiling - p.z);
        self.terrain
            .as_ref()
            .map_or(bounds, |t| bounds.min(t.distance(p)))
    }

    /// Vector from the closest surface to the center, including altitude limits.
    pub fn surface_offset(&self, p: V) -> V {
        let floor = p.z - self.floor;
        let ceiling = self.ceiling - p.z;
        let bounds = V::Z * if floor < ceiling { floor } else { -ceiling };
        if let Some(t) = &self.terrain {
            let offset = p - t.nearest(p);
            if offset.length_squared() < bounds.length_squared() {
                return offset;
            }
        }
        bounds
    }

    pub fn fits(&self, p: V, r: f64) -> bool {
        p.is_finite()
            && p.abs().max_element() <= 1e7
            && self.clearance(p) > r
            && self.terrain.as_ref().is_none_or(|t| !t.buried(p))
    }

    pub(super) fn impact(&self, p: V, d: V, r: f64) -> Option<f64> {
        let mut first = if d.z < 0. && p.z + d.z <= self.floor + r {
            Some((self.floor + r - p.z) / d.z)
        } else if d.z > 0. && p.z + d.z >= self.ceiling - r {
            Some((self.ceiling - r - p.z) / d.z)
        } else {
            None
        };
        if let Some(t) = self.terrain.as_ref().and_then(|m| m.sweep(p, d, r)) {
            first = Some(first.map_or(t, |u| u.min(t)));
        }
        first
    }
}
