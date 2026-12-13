use rust_playground::simulation::{
    Agent, AgentState, Command, Config, Rectangle, ScenePreset, Simulation, SpawnConfig,
};

fn barrier(path: &[[f64; 2]]) -> Vec<Rectangle> {
    path.windows(2)
        .map(|p| {
            let [a, b] = [p[0], p[1]];
            let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
            Rectangle::new(
                [(a[0] + b[0]) / 2., (a[1] + b[1]) / 2.],
                0.2,
                dx.hypot(dy) + 0.2,
            )
            .unwrap()
            .rotated(dy.atan2(dx))
            .unwrap()
        })
        .collect()
}

fn trial(obstacles: &[Rectangle], count: usize, seed: u64, avoid: bool) -> Simulation {
    let config = Config {
        obstacle_weight: if avoid { 1. } else { 0. },
        ..Default::default()
    };
    let mut scene = Simulation::empty(config).unwrap();
    for &wall in obstacles {
        scene.add_obstacle(wall).unwrap();
    }
    scene
        .add_group(
            config,
            SpawnConfig {
                center: [-4., 0.],
                radius: 1.,
                seed,
                count,
            },
            Command::Gather {
                center: [12., 0.],
                radius: 1.5,
            },
        )
        .unwrap();
    for _ in 0..600 {
        scene.step().unwrap();
    }
    scene
}

fn outcome(scene: &Simulation) -> (usize, usize) {
    let count = |state| scene.agents().iter().filter(|a| a.state() == state).count();
    (count(AgentState::Arrived), count(AgentState::Terminated))
}

#[test]
fn joined_sections_do_not_provide_false_exits() {
    let single = barrier(&[[4., -3.], [4., 3.]]);
    let split = barrier(
        &(0..=24)
            .map(|i| [4., -3. + 0.25 * i as f64])
            .collect::<Vec<_>>(),
    );
    let bend = barrier(&[[4.4, -3.], [4., -1.], [4.2, 0.2], [4., 1.5], [4.4, 3.]]);
    let corner = barrier(&[[3., -3.], [4., -3.], [4., 3.]]);
    let jitter = barrier(
        &(0..=24)
            .map(|i| [4. + 0.025 * (i as f64 * 1.7).sin(), -3. + 0.25 * i as f64])
            .collect::<Vec<_>>(),
    );
    for count in [1, 20] {
        for seed in [42, 7, 619] {
            for (name, wall) in [
                ("single", &single),
                ("split", &split),
                ("bend", &bend),
                ("corner", &corner),
                ("jitter", &jitter),
            ] {
                let scene = trial(wall, count, seed, true);
                let result = outcome(&scene);
                assert_eq!(result, (count, 0), "{name} count={count} seed={seed}");
                assert!(scene.agents().iter().all(|a| a.position()[0] > 5.));
            }
        }
    }
}

#[test]
fn flush_sections_join_even_when_loaded_out_of_order() {
    let parts = [0., 2., -2.].map(|y| Rectangle::new([4., y], 2., 0.2).unwrap());
    assert_eq!(outcome(&trial(&parts, 20, 42, true)), (20, 0));
}

#[test]
fn free_motion_can_follow_the_face_past_a_join() {
    let segments = barrier(
        &(0..=24)
            .map(|i| [0., -3. + 0.25 * i as f64])
            .collect::<Vec<_>>(),
    );
    for command in [Command::Flock, Command::Move([1., 0.])] {
        let mut scene = Simulation::new(
            Config::default(),
            vec![Agent::new([-2., 0.], [1., 0.]).unwrap()],
        )
        .unwrap();
        for &wall in &segments {
            scene.add_obstacle(wall).unwrap();
        }
        scene.set_command(command).unwrap();
        for _ in 0..120 {
            scene.step().unwrap();
        }
        let agent = scene.agents()[0];
        assert_eq!(agent.state(), AgentState::Moving);
        assert!(
            agent.position()[0] > 0.5 || agent.position()[1].abs() > 3.5,
            "{command:?} {agent:?}"
        );
    }
}

#[test]
fn a_real_gap_between_walls_stays_open() {
    let mut scene = Simulation::new(
        Config::default(),
        vec![Agent::new([-2., 0.], [1., 0.]).unwrap()],
    )
    .unwrap();
    for sign in [-1., 1.] {
        for wall in barrier(&[[0., 0.6 * sign], [0., 2. * sign], [0., 4. * sign]]) {
            scene.add_obstacle(wall).unwrap();
        }
    }
    scene
        .set_command(Command::Gather {
            center: [3., 0.],
            radius: 0.6,
        })
        .unwrap();
    for _ in 0..100 {
        scene.step().unwrap();
        assert!(scene.agents()[0].position()[1].abs() < 0.1);
    }
    assert_eq!(outcome(&scene), (1, 0));
}

#[test]
fn disabled_avoidance_still_registers_physical_contacts() {
    let parts = barrier(&[[4., -3.], [4., 0.], [4., 3.]]);
    assert_eq!(outcome(&trial(&parts, 1, 42, false)), (0, 1));
}

#[test]
fn edited_wall_and_changed_clearance_survive_reload_and_restart() {
    let walls = barrier(&[[4., -3.], [4., 0.], [4., 3.]]);
    let mut scene = trial(&walls, 1, 42, true).restarted().unwrap();
    for _ in 0..64 {
        scene.step().unwrap();
    }
    let mut config = scene.config();
    config.obstacle_clearance = 0.25;
    scene.set_group_config(0, config).unwrap();
    scene.step().unwrap();
    let preset = ScenePreset::capture(&scene);
    scene
        .replace_obstacle(0, Rectangle::new([0., -8.], 0.2, 3.).unwrap())
        .unwrap();
    scene.step().unwrap();
    ScenePreset::parse(&preset.to_text())
        .unwrap()
        .apply(&mut scene)
        .unwrap();
    let mut restarted = scene.restarted().unwrap();
    for _ in 0..600 {
        restarted.step().unwrap();
    }
    assert_eq!(restarted.obstacles(), walls);
    assert_eq!(outcome(&restarted), (1, 0));
}
