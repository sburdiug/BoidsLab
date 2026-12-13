//! Experimental right-handed, Z-up Boids model. SI units throughout.
use crate::simulation::{AgentState, Config, Interaction};
pub use glam::DVec3 as V;
use rand::{RngExt, SeedableRng, rngs::StdRng};
mod motion;
mod surface;
mod terrain;
pub use terrain::Terrain;

#[derive(Clone, Debug, PartialEq)]
pub enum Command {
    Flock,
    Hold,
    Move(V),
    Gather { center: V, radius: f64 },
    Spread(f64),
    Route { points: Vec<V>, width: f64 },
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Spawn {
    pub center: V,
    pub radius: f64,
    pub count: usize,
    pub seed: u64,
}

pub struct Group {
    pub uid: u64,
    pub config: Config,
    pub spawn: Spawn,
    pub command: Command,
    enclosed_goal: Option<V>,
    policies: Vec<Interaction>,
}

impl Group {
    pub fn enclosed_goal(&self) -> Option<V> {
        self.enclosed_goal
    }

    pub fn interaction(&self, id: usize) -> Interaction {
        self.policies[id]
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Agent {
    pub uid: u64,
    pub group: usize,
    pub position: V,
    pub velocity: V,
    pub state: AgentState,
    pub waypoint: usize,
    /// Change to the requested heading due to nearby terrain and altitude limits.
    pub avoidance: V,
    start: V,
    heading: V,
    home: V,
    settled: f64,
    station: Option<V>,
    approach: Option<surface::Approach>,
    braking: bool,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Field {
    pub center: V,
    pub size: V,
    pub wind: V,
    pub noise: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Contact {
    pub time: f64,
    pub uid: u64,
    /// None for terrain and altitude boundaries.
    pub other: Option<u64>,
}

pub struct World {
    terrain: Option<Terrain>,
    floor: f64,
    ceiling: f64,
    dt: f64,
    steps: u64,
    agents: Vec<Agent>,
    groups: Vec<Group>,
    fields: Vec<Field>,
    contacts: Vec<Contact>,
    next_group: u64,
    next_agent: u64,
}

impl World {
    pub fn new(terrain: Option<Terrain>) -> Self {
        let floor = terrain.as_ref().map_or(0., |t| t.min.z.min(0.));
        let ceiling = terrain.as_ref().map_or(10., |t| (t.max.z + 5.).max(10.));
        Self {
            terrain,
            floor,
            ceiling,
            dt: 0.1,
            steps: 0,
            agents: vec![],
            groups: vec![],
            fields: vec![],
            contacts: vec![],
            next_group: 0,
            next_agent: 0,
        }
    }

    pub fn demo_settings() -> (Config, Spawn, Command) {
        let c = Config {
            speed: 1.6,
            neighbor_radius: 2.5,
            separation_radius: 0.48,
            dt: 0.05,
            ..Config::default()
        };
        (
            c,
            Spawn {
                center: V::new(-7., 0., 1.6),
                radius: 1.35,
                count: 18,
                seed: 42,
            },
            Command::Gather {
                center: V::new(7., 0., 1.6),
                radius: 1.6,
            },
        )
    }

    pub fn demo() -> Self {
        let mut world = Self::new(Some(Terrain::plain()));
        let (c, s, cmd) = Self::demo_settings();
        world.add_group(c, s).unwrap();
        world.command(0, cmd).unwrap();
        world
    }

    pub fn terrain(&self) -> Option<&Terrain> {
        self.terrain.as_ref()
    }
    pub fn floor(&self) -> f64 {
        self.floor
    }
    pub fn ceiling(&self) -> f64 {
        self.ceiling
    }
    pub fn agents(&self) -> &[Agent] {
        &self.agents
    }
    pub fn groups(&self) -> &[Group] {
        &self.groups
    }
    pub fn fields(&self) -> &[Field] {
        &self.fields
    }
    pub fn steps(&self) -> u64 {
        self.steps
    }
    pub fn dt(&self) -> f64 {
        self.dt
    }
    pub fn time(&self) -> f64 {
        self.steps as f64 * self.dt
    }
    pub fn contacts(&self) -> &[Contact] {
        &self.contacts
    }

    pub fn set_ceiling(&mut self, z: f64) -> Result<(), String> {
        if !z.is_finite() || z > 1e7 || z <= self.floor {
            return Err("Invalid ceiling".into());
        }
        let old = self.ceiling;
        self.ceiling = z;
        for (id, g) in self.groups.iter().enumerate() {
            if self.check_profile(id, g.config).is_err() {
                self.ceiling = old;
                return Err("Ceiling intersects a body, start or target".into());
            }
        }
        for id in 0..self.groups.len() {
            self.assign_stations(id);
        }
        Ok(())
    }

    pub fn add_field(&mut self, f: Field) -> Result<(), String> {
        if !f.center.is_finite()
            || !f.size.is_finite()
            || f.size.min_element() <= 0.
            || !f.wind.is_finite()
            || !f.noise.is_finite()
            || !(0.0..=1e4).contains(&f.noise)
            || f.wind.abs().max_element() > 1e4
            || f.size.max_element() > 1e6
            || f.center.abs().max_element() > 1e7
        {
            return Err("Invalid wind or noise volume".into());
        }
        self.fields.push(f);
        Ok(())
    }

    pub fn undo_field(&mut self) {
        self.fields.pop();
    }

    fn validate_config(&self, c: Config) -> Result<(), String> {
        c.validate().map_err(|e| e.to_string())?;
        if (!self.groups.is_empty() || self.steps > 0) && self.dt != c.dt {
            return Err("time step belongs to the scene".into());
        }
        if !(0.0001..=10.).contains(&c.dt)
            || c.body_radius < 1e-5
            || [
                c.speed,
                c.neighbor_radius,
                c.separation_weight,
                c.alignment_weight,
                c.cohesion_weight,
                c.command_weight,
                c.body_radius,
                c.obstacle_clearance,
                c.route_centering,
                c.route_cohesion,
            ]
            .iter()
            .any(|&v| v > 1e6)
        {
            return Err("Invalid 3D profile".into());
        }
        Ok(())
    }

    pub fn add_group(&mut self, config: Config, spawn: Spawn) -> Result<usize, String> {
        self.validate_config(config)?;
        let r = config.body_radius;
        if spawn.count == 0
            || !spawn.radius.is_finite()
            || !(0.0..=1e6).contains(&spawn.radius)
            || !self.fits(spawn.center, r)
        {
            return Err("Check spawn position, size and altitude".into());
        }
        let id = self.groups.len();
        let mut rng = StdRng::seed_from_u64(spawn.seed);
        let mut agents = Vec::<Agent>::new();
        agents
            .try_reserve(spawn.count)
            .map_err(|_| "agent count cannot be allocated")?;
        for i in 0..spawn.count {
            let p = (0..400)
                .map(|_| {
                    if spawn.count == 1 {
                        return spawn.center;
                    }
                    spawn.center
                        + random_direction(&mut rng) * rng.random::<f64>().cbrt() * spawn.radius
                })
                .find(|&p| {
                    self.fits(p, r)
                        && self.agents.iter().all(|a| {
                            let gap = r + self.groups[a.group].config.body_radius;
                            (a.state == AgentState::Terminated || p.distance(a.position) > gap)
                                && p.distance(a.start) > gap
                        })
                        && agents.iter().all(|a| p.distance(a.position) > 2. * r)
                })
                .ok_or(
                    "cannot place agents without overlap; reduce count or increase spawn radius",
                )?;
            let heading = random_direction(&mut rng);
            agents.push(Agent {
                uid: self.next_agent + i as u64,
                group: id,
                position: p,
                velocity: heading * config.speed,
                state: AgentState::Moving,
                waypoint: 0,
                start: p,
                heading,
                home: p,
                settled: 0.,
                station: None,
                approach: None,
                braking: false,
                avoidance: V::ZERO,
            });
        }
        self.dt = config.dt;
        self.next_agent += spawn.count as u64;
        self.agents.extend(agents);
        for g in &mut self.groups {
            g.policies.push(Interaction::React);
        }
        self.groups.push(Group {
            uid: self.next_group,
            config,
            spawn,
            command: Command::Flock,
            enclosed_goal: None,
            policies: vec![Interaction::React; id + 1],
        });
        self.next_group += 1;
        Ok(id)
    }

    pub fn remove_group(&mut self, id: usize) {
        if id >= self.groups.len() {
            return;
        }
        self.groups.remove(id);
        for g in &mut self.groups {
            g.policies.remove(id);
        }
        self.agents.retain(|a| a.group != id);
        for a in &mut self.agents {
            if a.group > id {
                a.group -= 1;
            }
        }
    }

    fn check_profile(&self, id: usize, c: Config) -> Result<(), String> {
        self.validate_config(c)?;
        let group = self.groups.get(id).ok_or("unknown group")?;
        self.validate_command(&group.command, c)?;
        let r = c.body_radius;
        for a in self.agents.iter().filter(|a| a.group == id) {
            if !self.fits(a.start, r)
                || (a.state != AgentState::Terminated && !self.fits(a.position, r))
                || self.agents.iter().any(|b| {
                    let gap = r + if b.group == id {
                        r
                    } else {
                        self.groups[b.group].config.body_radius
                    };
                    a.uid != b.uid
                        && (a.start.distance(b.start) <= gap
                            || (a.state != AgentState::Terminated
                                && b.state != AgentState::Terminated
                                && a.position.distance(b.position) <= gap))
                })
            {
                return Err("Body overlaps terrain or another agent".into());
            }
        }
        Ok(())
    }

    pub fn profile(&mut self, id: usize, c: Config) -> Result<(), String> {
        self.check_profile(id, c)?;
        self.groups[id].config = c;
        self.assign_stations(id);
        Ok(())
    }

    pub fn interaction(
        &mut self,
        from: usize,
        to: usize,
        policy: Interaction,
    ) -> Result<(), String> {
        if from == to || from >= self.groups.len() || to >= self.groups.len() {
            return Err("unknown target group".into());
        }
        self.groups[from].policies[to] = policy;
        Ok(())
    }

    fn validate_command(&self, cmd: &Command, c: Config) -> Result<(), String> {
        let target = |p| self.fits(p, c.body_radius) || self.enclosed(p);
        let size = |n: f64| n > 0. && n <= 1e6;
        let ok = match cmd {
            Command::Hold | Command::Flock => true,
            Command::Move(d) => d.try_normalize().is_some(),
            Command::Gather { center, radius } => size(*radius) && target(*center),
            Command::Spread(gap) => *gap >= 2.6 * c.body_radius && *gap <= c.neighbor_radius,
            Command::Route { points, width } => {
                points.len() >= 2
                    && size(*width)
                    && points[..points.len() - 1]
                        .iter()
                        .all(|&p| self.fits(p, c.body_radius))
                    && target(points[points.len() - 1])
                    && points.windows(2).all(|p| p[0] != p[1])
            }
        };
        if !ok {
            return Err("Check target, altitude or spacing".into());
        }
        Ok(())
    }

    pub fn command(&mut self, id: usize, command: Command) -> Result<(), String> {
        let group = self.groups.get(id).ok_or("unknown group")?;
        self.validate_command(&command, group.config)?;
        let enclosed = match &command {
            Command::Gather { center, .. } => Some(*center),
            Command::Route { points, .. } => points.last().copied(),
            _ => None,
        }
        .filter(|&p| self.enclosed(p));
        for a in self
            .agents
            .iter_mut()
            .filter(|a| a.group == id && a.state != AgentState::Terminated)
        {
            a.waypoint = 0;
            a.home = a.position;
            a.avoidance = V::ZERO;
            a.settled = 0.;
            a.station = None;
            a.approach = None;
            a.braking = false;
            if command == Command::Hold {
                a.state = AgentState::Arrived;
                a.velocity = V::ZERO;
            } else {
                a.state = AgentState::Moving;
                if a.velocity == V::ZERO {
                    a.velocity = if let Command::Move(d) = command {
                        d.normalize()
                    } else {
                        a.heading
                    } * group.config.speed;
                }
            }
        }
        self.groups[id].command = command;
        self.groups[id].enclosed_goal = enclosed;
        self.assign_stations(id);
        Ok(())
    }

    pub fn restart(&mut self) {
        self.steps = 0;
        self.contacts.clear();
        for a in &mut self.agents {
            let g = &self.groups[a.group];
            a.position = a.start;
            a.home = a.start;
            a.avoidance = V::ZERO;
            a.velocity = a.heading * g.config.speed;
            a.waypoint = 0;
            a.settled = 0.;
            a.approach = None;
            a.braking = false;
            a.state = AgentState::Moving;
            if g.command == Command::Hold {
                a.velocity = V::ZERO;
                a.state = AgentState::Arrived;
            }
        }
        for id in 0..self.groups.len() {
            self.assign_stations(id);
        }
    }
}

fn random_direction(rng: &mut StdRng) -> V {
    let z: f64 = rng.random_range(-1.0..1.0);
    let r = (1. - z * z).sqrt();
    let (sin, cos) = (rng.random::<f64>() * std::f64::consts::TAU).sin_cos();
    V::new(r * cos, r * sin, z)
}
