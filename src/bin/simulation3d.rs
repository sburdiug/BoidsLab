//! Single-group XYZ experiments with a distinct versioned trace.
use rust_playground::{
    flight3d::{Command, Terrain, V, World},
    simulation::AgentState,
};
use std::{
    env,
    error::Error,
    fs::File,
    io::{self, BufWriter, Write},
    path::Path,
    process::ExitCode,
};

const HELP: &str = "simulation3d [--obj FILE [--z-up] [--scale M_PER_UNIT] | --flat]
  [--steps N] [--trace NEW.jsonl] [--seed N] [--agents N] [--spawn-radius R]
  [--start X Y Z] [--ceiling Z] [--speed M_S] [--view R] [--avoid WEIGHT]
  [--free | --gather X Y Z R | --waypoint X Y Z ... --route-width W]
Default: Blender plain, 18 agents, seed 42, 400 steps. Coordinates in metres, Z up.
Use --z-up for Z-up OBJ files. Blender's default OBJ export is Y-up.
A target inside a solid requests a stop on the exterior. Try --gather 0 0 1.2 0.35.";

fn snapshot(out: &mut impl Write, w: &World, end: u64, from: usize) -> io::Result<()> {
    let g = &w.groups()[0];
    let c = g.config;
    write!(
        out,
        r#"{{"model":"boids-3d-v1","dimension":3,"schema_version":1,"steps":{},"horizon":{end},"time":{},"dt":{},"floor":{},"ceiling":{},"seed":{},"speed":{},"view":{},"avoid":{},"radius":{},"command":"#,
        w.steps(),
        w.time(),
        w.dt(),
        w.floor(),
        w.ceiling(),
        g.spawn.seed,
        c.speed,
        c.neighbor_radius,
        c.obstacle_weight,
        c.body_radius
    )?;
    match &g.command {
        Command::Gather { center, radius } => write!(
            out,
            r#"{{"type":"gather","center":{:?},"radius":{radius}}}"#,
            center.to_array()
        )?,
        Command::Route { points, width } => {
            let xyz: Vec<_> = points.iter().map(|p| p.to_array()).collect();
            write!(
                out,
                r#"{{"type":"route","points":{xyz:?},"width":{width}}}"#
            )?;
        }
        Command::Flock => write!(out, r#"{{"type":"free"}}"#)?,
        _ => unreachable!("only static CLI commands"),
    }
    if g.enclosed_goal().is_some() {
        write!(out, r#","enclosed_goal":true"#)?;
    }
    write!(out, r#","agents":["#)?;
    for (i, a) in w.agents().iter().enumerate() {
        if i > 0 {
            write!(out, ",")?;
        }
        let state = match a.state {
            AgentState::Moving => "moving",
            AgentState::Terminated => "terminated",
            AgentState::Arrived => "arrived",
        };
        write!(
            out,
            r#"{{"uid":{},"position":{:?},"velocity":{:?},"state":"{state}","clearance":{}}}"#,
            a.uid,
            a.position.to_array(),
            a.velocity.to_array(),
            w.clearance(a.position) - c.body_radius
        )?;
    }
    write!(out, r#"],"contacts":["#)?;
    for (i, e) in w.contacts()[from..].iter().enumerate() {
        if i > 0 {
            write!(out, ",")?;
        }
        let other = e.other.map_or_else(|| "null".into(), |id| id.to_string());
        write!(
            out,
            r#"{{"time":{},"uid":{},"other":{other}}}"#,
            e.time, e.uid
        )?;
    }
    writeln!(out, "]}}")
}

fn run() -> Result<(), Box<dyn Error>> {
    let mut args = env::args().skip(1);
    let (mut c, mut spawn, mut command) = World::demo_settings();
    let mut steps = 400;
    let (mut obj, mut trace, mut ceiling) = (None, None, None);
    let (mut y_up, mut scale, mut flat) = (true, 1., false);
    let mut points = vec![];
    let mut width = 1.5;
    let mut explicit = false;
    while let Some(flag) = args.next() {
        let mut next = || {
            args.next()
                .ok_or_else(|| format!("missing argument to {flag}"))
        };
        let mut xyz = || -> Result<V, Box<dyn Error>> {
            Ok(V::new(next()?.parse()?, next()?.parse()?, next()?.parse()?))
        };
        match flag.as_str() {
            "-h" | "--help" => {
                println!("{HELP}");
                return Ok(());
            }
            "--steps" => steps = next()?.parse()?,
            "--trace" => trace = Some(next()?),
            "--obj" => obj = Some(next()?),
            "--flat" => flat = true,
            "--z-up" => y_up = false,
            "--scale" => scale = next()?.parse()?,
            "--ceiling" => ceiling = Some(next()?.parse()?),
            "--start" => spawn.center = xyz()?,
            "--agents" => spawn.count = next()?.parse()?,
            "--spawn-radius" => spawn.radius = next()?.parse()?,
            "--seed" => spawn.seed = next()?.parse()?,
            "--speed" => c.speed = next()?.parse()?,
            "--view" => c.neighbor_radius = next()?.parse()?,
            "--avoid" => c.obstacle_weight = next()?.parse()?,
            "--free" | "--gather" => {
                if explicit {
                    return Err("choose one command".into());
                }
                explicit = true;
                command = if flag == "--free" {
                    Command::Flock
                } else {
                    Command::Gather {
                        center: xyz()?,
                        radius: next()?.parse()?,
                    }
                };
            }
            "--waypoint" => points.push(xyz()?),
            "--route-width" => width = next()?.parse()?,
            _ => return Err(format!("unknown option {flag}").into()),
        }
    }
    if !points.is_empty() {
        if explicit {
            return Err("choose one command".into());
        }
        command = Command::Route { points, width };
    }
    if flat && obj.is_some() || obj.is_none() && (!y_up || scale != 1.) {
        return Err(HELP.into());
    }
    let terrain = if flat {
        None
    } else if let Some(path) = obj {
        Some(Terrain::load(Path::new(&path), y_up, scale)?)
    } else {
        Some(Terrain::plain())
    };
    let mut w = World::new(terrain);
    if let Some(z) = ceiling {
        w.set_ceiling(z)?;
    }
    w.add_group(c, spawn)?;
    w.command(0, command)?;
    let mut trace = trace.map(File::create_new).transpose()?.map(BufWriter::new);
    let mut from = 0;
    for step in 0..=steps {
        if step != 0 {
            w.step();
        }
        if let Some(out) = &mut trace {
            snapshot(out, &w, steps, from)?;
            from = w.contacts().len();
        }
    }
    if let Some(out) = &mut trace {
        out.flush()?;
    }
    snapshot(&mut io::stdout().lock(), &w, steps, 0)?;
    Ok(())
}

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("simulation3d: {e}");
            ExitCode::FAILURE
        }
    }
}
