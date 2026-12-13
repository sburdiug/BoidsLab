//! A stroke is stored as ordinary rectangles. A joint is not an exit.
use super::{Config, Rectangle, Simulation, SimulationError, math::*};
use std::{collections::BTreeMap, sync::OnceLock};

type Point = [f64; 2];

#[derive(Debug, Clone)]
pub(super) struct Wall {
    pub id: usize,
    pub extent: f64,
    parts: Vec<Rectangle>,
    graphs: BTreeMap<u64, OnceLock<Result<Graph, SimulationError>>>,
}

fn planning_margin(config: Config) -> f64 {
    config.body_radius * 1.1 + config.obstacle_clearance
}

impl Simulation {
    pub(super) fn walls(&self) -> &[Wall] {
        self.joined_walls.get_or_init(|| {
            let mut walls = Vec::new();
            let mut seen = vec![false; self.obstacles.len()];
            for (id, &first) in self.obstacles.iter().enumerate() {
                if seen[id] {
                    continue;
                }
                seen[id] = true;
                let mut parts = vec![first];
                let mut k = 0;
                while k < parts.len() {
                    for (j, &candidate) in self.obstacles.iter().enumerate().skip(id + 1) {
                        if !seen[j] && parts[k].touches(candidate) {
                            seen[j] = true;
                            parts.push(candidate);
                        }
                    }
                    k += 1;
                }
                let extent = parts
                    .iter()
                    .map(|p| {
                        2. * norm(sub(first.center(), p.center())) + p.width().hypot(p.length())
                    })
                    .fold(0., f64::max);
                let mut graphs = BTreeMap::new();
                if parts.len() > 1 {
                    for group in &self.groups {
                        graphs
                            .entry(planning_margin(group.config()).to_bits())
                            .or_default();
                    }
                }
                walls.push(Wall {
                    id,
                    extent,
                    parts,
                    graphs,
                });
            }
            walls
        })
    }
}

impl Wall {
    pub fn distance(&self, point: Point) -> f64 {
        self.parts
            .iter()
            .map(|p| p.distance(point))
            .fold(f64::INFINITY, f64::min)
    }
    pub fn crosses(&self, start: Point, goal: Point, margin: f64) -> Result<bool, SimulationError> {
        for &part in &self.parts {
            if part.crosses(start, goal, margin)? {
                return Ok(true);
            }
        }
        Ok(false)
    }
    pub fn detour(
        &self,
        start: Point,
        goal: Point,
        config: Config,
    ) -> Result<Point, SimulationError> {
        let body = config.body_radius;
        let clearance = config.obstacle_clearance;
        if self.parts.len() == 1 {
            return self.parts[0].detour(start, goal, body, clearance);
        }
        let margin = planning_margin(config);
        let graph = self.graphs[&margin.to_bits()]
            .get_or_init(|| Graph::build(&self.parts, margin))
            .as_ref()
            .map_err(|e| *e)?;
        graph.detour(&self.parts, start, goal, body)
    }
}

#[derive(Debug, Clone)]
struct Graph {
    margin: f64,
    corners: Vec<Point>,
    edges: Vec<Vec<(usize, f64)>>,
}

impl Graph {
    fn build(parts: &[Rectangle], margin: f64) -> Result<Self, SimulationError> {
        let tolerance = margin * 1e-10;
        let padded: Vec<_> = parts.iter().map(|part| part.padded(margin)).collect();
        let mut corners = Vec::new();
        for (i, part) in padded.iter().enumerate() {
            for corner in part.vertices() {
                if !finite(corner) {
                    return Err(SimulationError::NumericOverflow);
                }
                // Keep one copy of a shared outer corner. Drop internal seams.
                if !padded.iter().enumerate().any(|(j, other)| {
                    i != j
                        && other.contains(corner)
                        && !other
                            .vertices()
                            .iter()
                            .any(|&v| norm(sub(v, corner)) <= tolerance)
                }) && !corners.iter().any(|&v| norm(sub(v, corner)) <= tolerance)
                {
                    corners.push(corner);
                }
            }
        }
        // The visibility of two fixed corners does not depend on the agent or goal.
        let mut edges = vec![Vec::new(); corners.len()];
        for (i, &a) in corners.iter().enumerate() {
            'edge: for (j, &b) in corners[..i].iter().enumerate() {
                for part in parts {
                    if part.crosses(a, b, margin - tolerance)? {
                        continue 'edge;
                    }
                }
                let length = norm(sub(a, b));
                edges[i].push((j, length));
                edges[j].push((i, length));
            }
        }
        Ok(Self {
            margin,
            corners,
            edges,
        })
    }

    fn detour(
        &self,
        parts: &[Rectangle],
        start: Point,
        goal: Point,
        body: f64,
    ) -> Result<Point, SimulationError> {
        let visible = |from: Point, to: Point| -> Result<bool, SimulationError> {
            for &part in parts {
                if !part.crosses(from, to, self.margin * (1. - 1e-10))? {
                    continue;
                }
                // When already in the planning gap, allow a clear way out along the face.
                if !part.padded(self.margin).contains(from)
                    || part.contact(from, sub(to, from), body, 1.)?.is_some()
                {
                    return Ok(false);
                }
            }
            Ok(true)
        };
        let mut costs = vec![f64::INFINITY; self.corners.len()];
        let mut visited = vec![false; costs.len()];
        for (i, &corner) in self.corners.iter().enumerate() {
            if visible(goal, corner)? {
                costs[i] = norm(sub(corner, goal));
            }
        }
        // Dijkstra from the goal. Choose only a first corner visible from the start.
        let mut best = f64::INFINITY;
        let mut waypoint = start;
        while let Some(i) = (0..costs.len())
            .filter(|&i| !visited[i] && costs[i] < best)
            .min_by(|&a, &b| costs[a].total_cmp(&costs[b]))
        {
            visited[i] = true;
            let d = norm(sub(self.corners[i], start));
            if d + costs[i] < best && visible(start, self.corners[i])? {
                best = d + costs[i];
                waypoint = self.corners[i];
            }
            for &(j, distance) in &self.edges[i] {
                costs[j] = costs[j].min(costs[i] + distance);
            }
        }
        Ok(waypoint)
    }
}
