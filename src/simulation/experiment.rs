use super::{Command, Config, Simulation, SpawnConfig};
use std::{
    fs::OpenOptions,
    io::{Read, Write},
    path::Path,
};

pub const MODEL_VERSION: &str = "boids-2d-v14";
const MAX_BYTES: u64 = 8192;

/// A restart recipe for one seeded Free Boids group in an otherwise empty scene.
#[derive(Debug, Clone, PartialEq)]
pub struct Experiment {
    pub name: String,
    pub steps: u64,
    pub spawn: SpawnConfig,
    pub config: Config,
}

impl Experiment {
    pub fn capture(world: &Simulation, name: String, steps: u64) -> Result<Self, String> {
        let [group] = world.groups() else {
            return Err("An experiment requires one seeded Free Boids group".into());
        };
        if !group.is_seeded()
            || group.command() != Command::Flock
            || !world.obstacles().is_empty()
            || !world.wind_zones().is_empty()
            || !world.noise_zones().is_empty()
            || !world.paths().is_empty()
        {
            return Err(
                "An experiment requires one seeded Free Boids group in an empty scene".into(),
            );
        }
        Ok(Self {
            name,
            steps,
            spawn: group.spawn(),
            config: group.config(),
        })
    }

    pub fn build(&self) -> Result<Simulation, String> {
        if self.name.trim().is_empty()
            || self.name.len() > 160
            || self.name.contains(['\r', '\n'])
            || !((self.steps as f64) * self.config.dt).is_finite()
        {
            return Err("Invalid experiment name or horizon".into());
        }
        let mut world = Simulation::empty(self.config).map_err(|e| e.to_string())?;
        world
            .add_group(self.config, self.spawn, Command::Flock)
            .map_err(|e| e.to_string())?;
        Ok(world)
    }

    pub fn load(path: impl AsRef<Path>) -> Result<Self, String> {
        let mut text = String::new();
        std::fs::File::open(path)
            .and_then(|file| file.take(MAX_BYTES + 1).read_to_string(&mut text))
            .map_err(|e| e.to_string())?;
        if text.len() as u64 > MAX_BYTES {
            return Err("Experiment file is too large".into());
        }
        Self::parse(&text)
    }

    pub fn parse(text: &str) -> Result<Self, String> {
        let mut lines = text.lines();
        if lines.next() != Some(format!("BOIDSLAB_EXPERIMENT 1 {MODEL_VERSION}").as_str()) {
            return Err("Unsupported experiment format or model version".into());
        }
        let name = lines
            .next()
            .and_then(|s| s.strip_prefix("name "))
            .ok_or("Missing experiment name")?
            .to_owned();
        let steps = lines
            .next()
            .and_then(|s| s.strip_prefix("steps "))
            .ok_or("Missing experiment steps")?
            .parse::<u64>()
            .map_err(|_| "Invalid experiment steps")?;
        if lines.next() != Some("command flock") {
            return Err("Expected command flock".into());
        }
        let mut spawn = lines
            .next()
            .and_then(|s| s.strip_prefix("spawn "))
            .ok_or("Missing spawn")?
            .split_whitespace();
        let spawn_config = SpawnConfig {
            count: number(&mut spawn)?,
            center: [number(&mut spawn)?, number(&mut spawn)?],
            radius: number(&mut spawn)?,
            seed: number(&mut spawn)?,
        };
        let mut profile = lines
            .next()
            .and_then(|s| s.strip_prefix("profile "))
            .ok_or("Missing profile")?
            .split_whitespace();
        let config = Config {
            dt: number(&mut profile)?,
            speed: number(&mut profile)?,
            turn_response: number(&mut profile)?,
            neighbor_radius: number(&mut profile)?,
            separation_radius: number(&mut profile)?,
            body_radius: number(&mut profile)?,
            separation_weight: number(&mut profile)?,
            alignment_weight: number(&mut profile)?,
            cohesion_weight: number(&mut profile)?,
            command_weight: number(&mut profile)?,
            obstacle_clearance: number(&mut profile)?,
            obstacle_weight: number(&mut profile)?,
            route_centering: number(&mut profile)?,
            route_cohesion: number(&mut profile)?,
        };
        if spawn.next().is_some() || profile.next().is_some() || lines.next().is_some() {
            return Err("Unexpected experiment fields".into());
        }
        Ok(Self {
            name,
            steps,
            spawn: spawn_config,
            config,
        })
    }

    pub fn save_new(&self, path: impl AsRef<Path>) -> Result<(), String> {
        self.build()?;
        let c = self.config;
        let s = self.spawn;
        let profile = [
            c.dt,
            c.speed,
            c.turn_response,
            c.neighbor_radius,
            c.separation_radius,
            c.body_radius,
            c.separation_weight,
            c.alignment_weight,
            c.cohesion_weight,
            c.command_weight,
            c.obstacle_clearance,
            c.obstacle_weight,
            c.route_centering,
            c.route_cohesion,
        ]
        .map(|v| v.to_string())
        .join(" ");
        let text = format!(
            "BOIDSLAB_EXPERIMENT 1 {MODEL_VERSION}\nname {}\nsteps {}\ncommand flock\nspawn {} {} {} {} {}\nprofile {profile}\n",
            self.name, self.steps, s.count, s.center[0], s.center[1], s.radius, s.seed
        );
        OpenOptions::new()
            .create_new(true)
            .write(true)
            .open(path)
            .and_then(|mut file| file.write_all(text.as_bytes()))
            .map_err(|e| e.to_string())
    }
}

fn number<T: std::str::FromStr>(parts: &mut std::str::SplitWhitespace<'_>) -> Result<T, String> {
    parts
        .next()
        .and_then(|v| v.parse().ok())
        .ok_or_else(|| "Missing or invalid experiment number".into())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn recipe_roundtrips_complete_profile_and_restart_state() {
        let text = include_str!("../../analysis/experiments/paired-b.boids");
        let recipe = Experiment::parse(text).unwrap();
        let original = recipe.build().unwrap();
        let captured = Experiment::capture(&original, recipe.name.clone(), recipe.steps).unwrap();
        let path =
            std::env::temp_dir().join(format!("boidslab-{}-roundtrip.boids", std::process::id()));
        captured.save_new(&path).unwrap();
        let saved = Experiment::load(&path);
        let duplicate = captured.save_new(&path);
        std::fs::remove_file(path).unwrap();
        assert!(duplicate.is_err());
        let saved = saved.unwrap();
        assert_eq!(recipe, saved);
        assert_eq!(original.agents(), saved.build().unwrap().agents());
        assert!(Experiment::parse(&text.replace("EXPERIMENT 1", "EXPERIMENT 2")).is_err());
        assert!(Experiment::parse(text.trim_end_matches('\n').trim_end_matches(" 1")).is_err());
    }
}
