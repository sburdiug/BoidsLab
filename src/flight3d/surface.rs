//! Parking around a target inside the model. Sample the actual OBJ surface
//! once per command. Steering and all contacts still run at simulation rate.
use super::*;

#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Approach {
    closest: f64,
    stalled: f64,
}

impl World {
    pub(super) fn assign_stations(&mut self, id: usize) {
        let g = &self.groups[id];
        let Some(center) = g.enclosed_goal else {
            return;
        };
        let c = g.config;
        let mut pending = Vec::new();
        for (i, a) in self.agents.iter_mut().enumerate() {
            if a.group == id {
                a.station = None;
                a.approach = None;
                a.braking = false;
                if a.state != AgentState::Terminated {
                    pending.push(i);
                }
            }
        }
        if pending.is_empty() || c.obstacle_weight == 0. {
            return;
        }
        let terrain = self.terrain.as_ref().unwrap();
        let gap = c.body_radius + c.obstacle_clearance.max(0.001);
        let spacing = c.separation_radius.max(2.6 * c.body_radius);
        let mut taken = Vec::<V>::new();
        let approach = (self.agents[pending[0]].position - center).normalize_or_zero();
        // Golden-angle azimuth and base-two radical inverse in height. Discard
        // samples under the floor, near other geometry or already occupied.
        for i in 0..(pending.len() * 12 + 24) {
            let dir = if i == 0 {
                approach
            } else {
                let z = 2. * i.reverse_bits() as f64 / (usize::MAX as f64 + 1.) - 1.;
                let (s, cos) = (i as f64 * 2.399963229728653).sin_cos();
                let r = (1. - z * z).sqrt();
                V::new(cos * r, s * r, z)
            };
            let Some((surface, normal)) = terrain.exit(center, dir) else {
                continue;
            };
            let station = surface + normal * gap;
            if !self.fits(station, c.body_radius)
                || taken
                    .iter()
                    .any(|&p| p.distance_squared(station) < spacing * spacing)
            {
                continue;
            }
            // Prefer a short approach to each open patch.
            let (j, _) = pending
                .iter()
                .enumerate()
                .min_by(|&(_, &a), &(_, &b)| {
                    let d = |k: usize| self.agents[k].position.distance_squared(station);
                    d(a).total_cmp(&d(b))
                })
                .unwrap();
            let index = pending.swap_remove(j);
            self.agents[index].station = Some(station);
            taken.push(station);
            if pending.is_empty() {
                break;
            }
        }
    }

    /// The exterior destinations become active when the enclosing surface is
    /// in view. With avoidance disabled the true, unreachable center stays active.
    pub(super) fn surface_goal(&self, a: &mut Agent, p: V, center: V, c: Config) -> V {
        if c.obstacle_weight == 0. {
            return center;
        }
        let terrain = self.terrain.as_ref().unwrap();
        if a.approach.is_none() {
            let Some((q, n)) = terrain.exit(center, (p - center).normalize_or_zero()) else {
                return center;
            };
            if p.distance(q) > c.neighbor_radius {
                return center;
            }
            let station = a
                .station
                .get_or_insert(q + n * (c.body_radius + c.obstacle_clearance.max(0.001)));
            a.approach = Some(Approach {
                closest: p.distance(*station),
                stalled: 0.,
            });
            let speed = a.velocity.length();
            // Exact distance for fixed steps at v-dv, v-2dv, ... until rest.
            let dv = braking(c) * c.dt;
            let steps = ((speed / dv).ceil() - 1.).max(0.);
            let stopping = steps * c.dt * (speed - 0.5 * (steps + 1.) * dv);
            a.braking = speed > 0.
                && self
                    .impact(p, a.velocity * (stopping / speed), c.body_radius)
                    .is_some();
        } else if let (Some(progress), Some(station)) = (&mut a.approach, a.station) {
            let distance = p.distance(station);
            if distance < progress.closest - 0.01 * c.body_radius {
                progress.closest = distance;
                progress.stalled = 0.;
            } else if distance > 0.01 * c.body_radius {
                progress.stalled += c.dt;
                // A filled patch or an unreachable far face should not make
                // an agent orbit forever. Wait at a free spot on this object.
                if progress.stalled > 2. + c.separation_radius / c.speed
                    && let Some((q, _)) = terrain.exit(center, (p - center).normalize_or_zero())
                    && p.distance(q) <= c.body_radius + c.obstacle_clearance + c.separation_radius
                    && self.fits(p, c.body_radius)
                {
                    a.station = Some(p);
                    progress.closest = 0.;
                    progress.stalled = 0.;
                }
            }
        }
        a.station.unwrap_or(center)
    }
}

// Full avoidance allows 2 m/s² of braking on approach to an enclosed goal.
pub(super) fn braking(c: Config) -> f64 {
    2. * c.obstacle_weight.clamp(1e-9, 1.)
}
