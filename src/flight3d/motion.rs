use super::*;
use crate::simulation::collision::{SETTLE_SECONDS, contact_root};
use AgentState::{Arrived, Moving, Terminated};

// Project on the widest axis. Perception uses measured centers, contacts use
// the whole swept physical sphere, independently of noise and group policies.
fn widest(points: impl Iterator<Item = V>) -> usize {
    let (mut lo, mut hi) = (V::splat(f64::INFINITY), V::splat(f64::NEG_INFINITY));
    for p in points {
        lo = lo.min(p);
        hi = hi.max(p);
    }
    let d = hi - lo;
    if d.z > d.x.max(d.y) {
        2
    } else {
        usize::from(d.y > d.x)
    }
}

fn pair_hit(p: V, delta: V, r: f64) -> Option<f64> {
    let motion = delta.length_squared();
    contact_root(
        motion,
        p.dot(delta),
        p.length_squared() - r * r,
        motion > 0.,
        1.,
    )
    .expect("bounded 3D inputs")
}

// Directions on rings around the preferred vector. Climb is the first tie-break.
fn alternatives(forward: V) -> impl Iterator<Item = V> {
    let side = forward.cross(V::Z).try_normalize().unwrap_or(V::X);
    let up = side.cross(forward);
    [15.0_f64, 30., 45., 60., 75., 90., 110., 135., 180.]
        .into_iter()
        .flat_map(move |degrees| {
            let (s, c) = degrees.to_radians().sin_cos();
            (0..8).map(move |i| {
                let (y, x) = (i as f64 * std::f64::consts::FRAC_PI_4).sin_cos();
                forward * c + (up * x + side * y) * s
            })
        })
}

impl World {
    fn observe(&self, a: &Agent) -> (V, V) {
        let mut p = a.position;
        let mut wind = V::ZERO;
        for (i, f) in self.fields.iter().enumerate() {
            if (a.position - f.center).abs().cmple(f.size * 0.5).all() {
                wind += f.wind;
                if f.noise > 0. {
                    let seed = self.groups[a.group].spawn.seed
                        ^ self.steps.wrapping_mul(0x9e3779b97f4a7c15)
                        ^ a.uid.wrapping_mul(0xbf58476d1ce4e5b9)
                        ^ (i as u64).wrapping_mul(0x94d049bb133111eb);
                    let mut rng = StdRng::seed_from_u64(seed);
                    let mut gaussian = || {
                        (-2. * (1. - rng.random::<f64>()).ln()).sqrt()
                            * (std::f64::consts::TAU * rng.random::<f64>()).cos()
                    };
                    p += V::new(gaussian(), gaussian(), gaussian()) * f.noise;
                }
            }
        }
        (p, wind)
    }

    fn avoid(&self, p: V, preferred: V, range: f64, c: Config, agent: &Agent) -> V {
        if c.obstacle_weight == 0. || range <= 0. || preferred == V::ZERO {
            return preferred;
        }
        let offset = self.surface_offset(p);
        let distance = offset.length();
        let buffer = c.body_radius + c.obstacle_clearance;
        if distance > c.neighbor_radius || distance > range + buffer {
            return preferred;
        }
        // Keep level flight above a visible floor. Recover only the missing clearance.
        let normal = offset.normalize_or_zero();
        let mut aim = preferred;
        if distance < buffer && c.obstacle_clearance > 0. {
            let push = ((buffer - distance) / c.obstacle_clearance).min(1.);
            aim = (preferred + normal * (push - preferred.dot(normal)).max(0.)).normalize_or_zero();
        }
        let margin = buffer.min((distance - 1e-6).max(c.body_radius));
        let free = |dir| self.impact(p, dir * range, margin).is_none();
        // Continue a detour on the same side until the direct heading opens up.
        let last = if agent.avoidance != V::ZERO {
            agent.velocity.normalize_or_zero()
        } else {
            V::ZERO
        };
        let detour = if free(aim) {
            aim
        } else {
            let mut fallback = None;
            let mut chosen = None;
            for dir in alternatives(aim) {
                if last.dot(dir) < 0. && fallback.is_some() {
                    continue;
                }
                if free(dir) {
                    if last.dot(dir) >= 0. {
                        chosen = Some(dir);
                        break;
                    }
                    fallback = Some(dir);
                }
            }
            let Some(dir) = chosen.or(fallback) else {
                return V::ZERO;
            };
            dir
        };
        if detour == preferred || c.obstacle_weight >= 1. {
            return detour;
        }
        preferred
            .lerp(detour, c.obstacle_weight)
            .try_normalize()
            .unwrap_or(detour)
    }

    fn steer(&self, i: usize, obs: &[(V, V)], visible: &[usize], a: &mut Agent) {
        let g = &self.groups[a.group];
        let c = g.config;
        let (p, wind) = obs[i];
        let mut separation = V::ZERO;
        let mut alignment = V::ZERO;
        let mut cohesion = V::ZERO;
        let mut pressure = V::ZERO;
        let mut count = 0;
        for &j in visible {
            let other = self.agents[j];
            let d = obs[j].0 - p;
            let dist = d.length();
            if dist < c.separation_radius {
                separation -= d / dist.max(2. * c.body_radius).powi(2);
            }
            if g.interaction(other.group) == Interaction::React {
                count += 1;
                cohesion += d;
                alignment += other.velocity.normalize_or_zero();
                if let Command::Spread(gap) = g.command {
                    pressure -= d.normalize_or_zero() * 0.5 * (gap - dist).max(0.);
                }
            }
        }
        let mut request = separation.normalize_or_zero() * c.separation_weight;
        if !matches!(g.command, Command::Spread(_)) {
            request += alignment.normalize_or_zero() * c.alignment_weight
                + cohesion.normalize_or_zero() * c.cohesion_weight;
        }
        let mut speed = c.speed;
        let mut parking = false;
        let mut gather = |center: V, radius: f64| {
            parking = true;
            let radial = p - center;
            let usable = (radius - c.body_radius).max(0.);
            let distance = radial.length();
            if distance <= usable * 0.25 {
                return p;
            }
            // Settle from the center out. Try free space around a parked neighbor
            // before accepting an overflow position outside the sphere.
            for &j in visible {
                let b = self.agents[j];
                let d = p - obs[j].0;
                let spacing = c
                    .separation_radius
                    .max(1.3 * (c.body_radius + self.groups[b.group].config.body_radius));
                if b.group == self.agents[i].group
                    && b.state == Arrived
                    && d.length() <= spacing * 1.1
                    && obs[j].0.distance(center) < distance
                {
                    if distance > usable {
                        for dir in alternatives(-radial.normalize()) {
                            let step = dir * spacing;
                            if (radial + step).length() >= distance {
                                continue;
                            }
                            let clear = visible.iter().all(|&k| {
                                let other = self.agents[k];
                                other.state != Arrived
                                    || pair_hit(
                                        p - obs[k].0,
                                        step,
                                        1.2 * (c.body_radius
                                            + self.groups[other.group].config.body_radius),
                                    )
                                    .is_none()
                            });
                            if clear && self.impact(p, step, c.body_radius).is_none() {
                                return p + step;
                            }
                        }
                    }
                    return p;
                }
            }
            center
        };
        let goal = match &g.command {
            Command::Hold => {
                parking = true;
                Some(a.home)
            }
            Command::Flock => None,
            Command::Move(dir) => {
                request += dir.normalize() * c.command_weight;
                None
            }
            Command::Spread(gap) => {
                parking = true;
                Some(p + pressure.clamp_length_max(*gap))
            }
            Command::Gather { center, radius } => Some(if g.enclosed_goal.is_some() {
                self.surface_goal(a, p, *center, c)
            } else {
                gather(*center, *radius)
            }),
            Command::Route { points, width } => {
                let radius = *width / 2.;
                while a.waypoint + 1 < points.len() && p.distance(points[a.waypoint]) <= radius {
                    a.waypoint += 1;
                }
                let end = points[a.waypoint];
                let last = a.waypoint + 1 == points.len();
                let surface =
                    (last && g.enclosed_goal.is_some()).then(|| self.surface_goal(a, p, end, c));
                if a.approach.is_some() {
                    surface
                } else if last && surface.is_none() && p.distance(end) <= radius * 2. {
                    Some(gather(end, radius))
                } else if a.waypoint == 0 {
                    Some(end)
                } else {
                    let start = points[a.waypoint - 1];
                    let axis = (end - start).normalize();
                    let along = (p - start).dot(axis);
                    let offset = (p - start - axis * along).clamp_length_max(radius)
                        / (1. + c.route_centering);
                    let ahead = (along + radius.max(c.speed * c.dt)).clamp(0., start.distance(end));
                    let lag = (-cohesion.dot(axis) / count.max(1) as f64).max(0.);
                    speed /= 1. + c.route_cohesion * lag / c.separation_radius;
                    Some(start + axis * ahead + offset)
                }
            }
        };
        if a.braking {
            // Too little room to stop on detection. Stay on the incoming
            // heading and let the usual swept test decide the outcome.
            let v = a.velocity.length();
            let dv = surface::braking(c) * c.dt;
            a.velocity = a.velocity.normalize_or_zero() * (v - dv).max(0.);
            a.avoidance = V::ZERO;
            a.braking = v > dv;
            return;
        }
        // A visible floor can trigger a sweep even before the target wall
        // enters view. Keep the inflated cast inside the sensing sphere.
        let mut range = if g.enclosed_goal.is_some() && a.approach.is_none() {
            (c.neighbor_radius - c.body_radius - c.obstacle_clearance - 1e-8).max(0.)
        } else {
            c.neighbor_radius
        };
        let direction = if let Some(goal) = goal {
            let delta = goal - p;
            let distance = delta.length();
            range = range.min(distance);
            speed = speed.min(distance / c.dt);
            if a.approach.is_some() {
                parking = true;
                let accel = surface::braking(c);
                let dv = accel * c.dt;
                // Reserve distance for this whole step plus v²/(2a).
                speed = speed.min(((dv * dv + 2. * accel * distance).sqrt() - dv).max(0.));
                delta.normalize_or_zero()
            } else if distance <= 2. * c.speed * c.dt {
                delta.normalize_or_zero()
            } else {
                (request + delta.normalize() * c.command_weight)
                    .try_normalize()
                    .unwrap_or(delta.normalize())
            }
        } else {
            let current = a
                .velocity
                .try_normalize()
                .or_else(|| request.try_normalize())
                .unwrap_or(V::X);
            let desired = request.try_normalize().unwrap_or(current);
            current
                .lerp(desired, c.turn_response)
                .try_normalize()
                .unwrap_or(desired)
        };
        let adjusted = self.avoid(p, direction, range, c, a);
        a.avoidance = adjusted - direction;
        let target = adjusted * speed;
        a.velocity = if goal.is_some() {
            (target - wind).clamp_length_max(c.speed) + wind
        } else {
            target + wind
        };
        if parking && speed < 0.001 * c.speed && a.velocity.length() < 0.001 * c.speed {
            a.settled += c.dt;
        } else {
            a.settled = 0.;
        }
        a.state = if a.settled + 1e-10 >= SETTLE_SECONDS
            || (g.command == Command::Hold && a.velocity == V::ZERO)
        {
            Arrived
        } else {
            Moving
        };
    }

    fn reconcile(&self, obs: &[(V, V)], neighbors: &[Vec<usize>], next: &mut [Agent]) {
        for _ in 0..3 {
            let mut changed = false;
            for (i, visible) in neighbors.iter().enumerate() {
                let a = next[i];
                let g = &self.groups[a.group];
                let c = g.config;
                if a.state != Moving
                    || a.braking
                    || matches!(g.command, Command::Hold | Command::Flock | Command::Move(_))
                {
                    continue;
                }
                let (p, wind) = obs[i];
                let clearance = if c.obstacle_weight > 0. {
                    self.clearance(p)
                } else {
                    f64::INFINITY
                };
                let safe = |v: V| {
                    if c.separation_weight > 0.
                        && visible.iter().any(|&j| {
                            let d = p - obs[j].0;
                            let dv = (v - next[j].velocity) * self.dt;
                            d.dot(dv) < 0.
                                && pair_hit(
                                    d,
                                    dv,
                                    c.body_radius + self.groups[next[j].group].config.body_radius,
                                )
                                .is_some()
                        })
                    {
                        return false;
                    }
                    let mut delta = v * self.dt;
                    if g.enclosed_goal.is_some() && a.approach.is_none() {
                        delta = delta.clamp_length_max((c.neighbor_radius - c.body_radius).max(0.));
                    }
                    clearance > c.neighbor_radius
                        || clearance > c.body_radius + v.length() * self.dt + 1e-8
                        || self.impact(p, delta, c.body_radius).is_none()
                };
                if safe(a.velocity) {
                    continue;
                }
                let air = a.velocity - wind;
                let dir = air.try_normalize().unwrap_or(V::X);
                let candidate = [1., 0.5, 0.2]
                    .into_iter()
                    .flat_map(|scale| {
                        alternatives(dir)
                            .map(move |d| d * air.length().max(c.speed * 0.2) * scale + wind)
                    })
                    .find(|&v| safe(v))
                    .unwrap_or(wind - wind.clamp_length_max(c.speed));
                next[i].velocity = candidate;
                next[i].settled = 0.;
                changed = true;
            }
            if !changed {
                break;
            }
        }
    }

    pub fn step(&mut self) {
        let mut next = self.agents.clone();
        let obs: Vec<_> = self.agents.iter().map(|a| self.observe(a)).collect();
        let mut neighbors = vec![Vec::new(); next.len()];
        let axis = widest(obs.iter().map(|o| o.0));
        let mut order: Vec<_> = next
            .iter()
            .enumerate()
            .filter(|(_, a)| a.state != Terminated)
            .map(|(i, _)| i)
            .collect();
        order.sort_unstable_by(|&i, &j| obs[i].0[axis].total_cmp(&obs[j].0[axis]));
        for (i, a) in next.iter_mut().enumerate() {
            if a.state == Terminated {
                continue;
            }
            let g = &self.groups[a.group];
            let radius = g.config.neighbor_radius;
            let x = obs[i].0[axis];
            let first = order.partition_point(|&j| x - obs[j].0[axis] > radius.next_up());
            for &j in &order[first..] {
                if obs[j].0[axis] - x > radius.next_up() {
                    break;
                }
                if j != i
                    && g.interaction(self.agents[j].group) != Interaction::Ignore
                    && obs[i].0.distance(obs[j].0) <= radius
                {
                    neighbors[i].push(j);
                }
            }
            // Preserve the original floating-point summation order.
            neighbors[i].sort_unstable();
            self.steer(i, &obs, &neighbors[i], a);
        }
        self.reconcile(&obs, &neighbors, &mut next);
        self.resolve(&mut next);
        self.agents = next;
        self.steps += 1;
    }

    fn resolve(&mut self, next: &mut [Agent]) {
        let mut hits = Vec::new();
        let axis = widest(next.iter().map(|a| a.position));
        let mut spans = Vec::with_capacity(next.len());
        for (i, a) in next.iter().enumerate() {
            if a.state == Terminated {
                continue;
            }
            let r = self.groups[a.group].config.body_radius;
            if a.velocity != V::ZERO
                && let Some(t) = self.impact(a.position, a.velocity * self.dt, r)
            {
                hits.push((t, i, None));
            }
            let end = a.position + a.velocity * self.dt;
            let pad = V::splat(r) + (a.position.abs().max(end.abs()) + V::ONE) * 1e-12;
            spans.push((a.position.min(end) - pad, a.position.max(end) + pad, i));
        }
        spans.sort_unstable_by(|a, b| a.0[axis].total_cmp(&b.0[axis]));
        for (k, &(lo, hi, left)) in spans.iter().enumerate() {
            for &(start, end, right) in &spans[k + 1..] {
                if start[axis] > hi[axis] {
                    break;
                }
                if start.cmpgt(hi).any() || end.cmplt(lo).any() {
                    continue;
                }
                let (i, j) = (left.min(right), left.max(right));
                let (a, b) = (&next[i], &next[j]);
                if let Some(t) = pair_hit(
                    a.position - b.position,
                    (a.velocity - b.velocity) * self.dt,
                    self.groups[a.group].config.body_radius
                        + self.groups[b.group].config.body_radius,
                ) {
                    hits.push((t, i, Some(j)));
                }
            }
        }
        // Earlier contacts remove bodies. Equal-time events remain simultaneous.
        hits.sort_by(|a, b| {
            a.0.total_cmp(&b.0)
                .then_with(|| (a.1, a.2).cmp(&(b.1, b.2)))
        });
        let mut stop = vec![f64::INFINITY; next.len()];
        for (t, i, j) in hits {
            if stop[i] < t - 1e-10 || j.is_some_and(|k| stop[k] < t - 1e-10) {
                continue;
            }
            stop[i] = t;
            if let Some(k) = j {
                stop[k] = t;
            }
            self.contacts.push(Contact {
                time: self.time() + t * self.dt,
                uid: next[i].uid,
                other: j.map(|k| next[k].uid),
            });
        }
        for (a, t) in next.iter_mut().zip(stop) {
            a.position += a.velocity * (self.dt * t.min(1.));
            if t.is_finite() {
                a.state = Terminated;
                a.velocity = V::ZERO;
            }
        }
    }
}
