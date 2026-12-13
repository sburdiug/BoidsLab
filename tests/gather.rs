use rust_playground::simulation::{
    Agent, AgentState, Command, Config, Rectangle, Route, Simulation, SpawnConfig, WindZone,
};

#[test]
fn blocked_parking_targets_do_not_trap_agents_in_repeated_motion() {
    for scenario in 0..3 {
        for seed in [7, 42, 99] {
            let config = Config::default();
            let mut world = Simulation::empty(config).unwrap();
            if scenario == 1 {
                world
                    .add_obstacle(Rectangle::new([0.0, 0.0], 1.0, 3.0).unwrap())
                    .unwrap();
            }
            world
                .add_group(
                    config,
                    SpawnConfig {
                        count: 20,
                        center: [-4.0, 0.0],
                        radius: 1.0,
                        seed,
                    },
                    Command::Flock,
                )
                .unwrap();
            if scenario == 2 {
                world
                    .set_route(Route::new(vec![[-4.0, 0.0], [0.0, 0.0], [3.0, 3.0]], 1.0).unwrap())
                    .unwrap();
            } else {
                world
                    .set_command(Command::Gather {
                        center: [4.0, 0.0],
                        radius: 1.0,
                    })
                    .unwrap();
            }
            for _ in 0..1000 {
                world.step().unwrap();
            }
            assert!(
                world
                    .agents()
                    .iter()
                    .all(|a| a.state() == AgentState::Arrived && a.velocity() == [0.0; 2]),
                "scenario={scenario}, seed={seed}: {:?}",
                world.agents()
            );
            for (i, a) in world.agents().iter().enumerate() {
                for b in &world.agents()[i + 1..] {
                    let d = (a.position()[0] - b.position()[0])
                        .hypot(a.position()[1] - b.position()[1]);
                    assert!(
                        d > 2.0 * config.body_radius,
                        "scenario={scenario}, seed={seed}, distance={d}"
                    );
                }
            }
        }
    }
}

fn parked(config: Config, positions: &[[f64; 2]]) -> Simulation {
    let agents = positions
        .iter()
        .map(|p| Agent::new(*p, [1.0, 0.0]).unwrap())
        .collect();
    let mut world = Simulation::new(config, agents).unwrap();
    world.set_command(Command::Hold).unwrap();
    world
}

#[test]
fn gather_reconsiders_a_parking_spot_after_the_center_is_vacated() {
    let config = Config::default();
    let mut world = parked(config, &[[-0.5, 0.0]]);
    let blocker = world
        .add_group(
            config,
            SpawnConfig {
                center: [0.0; 2],
                count: 1,
                radius: 0.001,
                seed: 42,
            },
            Command::Hold,
        )
        .unwrap();
    world
        .set_group_command(
            0,
            Command::Gather {
                center: [0.0; 2],
                radius: 0.05,
            },
        )
        .unwrap();
    world.step().unwrap();
    world.remove_group(blocker).unwrap();
    for _ in 0..50 {
        world.step().unwrap();
    }
    let agent = world.agents()[0];
    assert_eq!(agent.state(), AgentState::Arrived, "{agent:?}");
    assert!(agent.position()[0].hypot(agent.position()[1]) <= 0.05);
}

#[test]
fn resting_gather_advances_time_and_responds_to_commands_and_wind() {
    let config = Config::default();
    let mut world = parked(config, &[[0.0; 2]]);
    world
        .set_command(Command::Gather {
            center: [0.0; 2],
            radius: 0.5,
        })
        .unwrap();
    for _ in 0..4 {
        world.step().unwrap();
    }
    let resting = world.agents()[0];
    assert_eq!(resting.state(), AgentState::Arrived);
    let events = world.events().len();
    for _ in 0..100 {
        world.step().unwrap();
    }
    assert_eq!(world.steps(), 104);
    assert_eq!(world.time(), 104.0 * config.dt);
    assert_eq!(world.agents(), &[resting]);
    assert_eq!(world.events().len(), events);

    world
        .set_command(Command::Gather {
            center: [1.0, 0.0],
            radius: 0.5,
        })
        .unwrap();
    world.step().unwrap();
    assert!(world.agents()[0].position()[0] > 0.0);
    for _ in 0..30 {
        world.step().unwrap();
    }
    assert_eq!(world.agents()[0].state(), AgentState::Arrived);
    world.add_wind(
        WindZone::new(Rectangle::new([1.0, 0.0], 2.0, 2.0).unwrap(), [0.0, 2.0]).unwrap(),
    );
    world.step().unwrap();
    assert_eq!(world.agents()[0].state(), AgentState::Moving);
    assert!(world.agents()[0].position()[1] > 0.0);
}

#[test]
fn fly_target_is_the_center_of_the_area_from_every_direction() {
    for start in [[-4.0, 0.0], [4.0, 0.0], [0.0, -4.0], [0.0, 4.0]] {
        let mut world = parked(Config::default(), &[start]);
        world
            .set_command(Command::Gather {
                center: [0.0, 0.0],
                radius: 1.0,
            })
            .unwrap();
        for _ in 0..200 {
            world.step().unwrap();
        }
        let agent = world.agents()[0];
        assert_eq!(agent.state(), AgentState::Arrived);
        assert!(
            agent.position()[0].hypot(agent.position()[1]) < 0.05,
            "start={start:?}, position={:?}",
            agent.position()
        );
    }
}

#[test]
fn a_small_region_is_accepted_without_fitting_a_preassigned_formation() {
    let mut world = parked(
        Config {
            body_radius: 0.025,
            ..Config::default()
        },
        &[[-4.0, 0.0], [-3.9, 0.0], [4.0, 0.0]],
    );
    world
        .set_command(Command::Gather {
            center: [0.0, 0.0],
            radius: 0.5,
        })
        .unwrap();
    assert_eq!(
        world.command(),
        Command::Gather {
            center: [0.0, 0.0],
            radius: 0.5
        }
    );
}

#[test]
fn a_gather_region_is_a_soft_goal_and_copters_can_park_outside_it() {
    let mut world = parked(Config::default(), &[[-1.0, 0.0], [0.0, 0.0], [1.0, 0.0]]);
    world
        .set_command(Command::Gather {
            center: [0.0, 0.0],
            radius: 0.05,
        })
        .unwrap();
    for _ in 0..400 {
        world.step().unwrap();
    }
    assert!(
        world
            .agents()
            .iter()
            .all(|a| a.state() == AgentState::Arrived),
        "{:?}",
        world.agents()
    );
    assert!(
        world
            .agents()
            .iter()
            .any(|a| a.position()[0].hypot(a.position()[1]) > 0.05)
    );
    for (i, a) in world.agents().iter().enumerate() {
        for b in &world.agents()[..i] {
            assert!(
                (a.position()[0] - b.position()[0]).hypot(a.position()[1] - b.position()[1]) > 0.05
            );
        }
    }
}

#[test]
fn nearby_gather_centers_do_not_cause_collisions_in_the_default_swarm() {
    for seed in [0, 42, 99] {
        for x in [0.0, 0.0875, 0.1] {
            let mut world = Simulation::seeded(Config::default(), 10, 3.0, seed).unwrap();
            world.set_command(Command::Hold).unwrap();
            world
                .set_command(Command::Gather {
                    center: [x, 0.0],
                    radius: 1.0,
                })
                .unwrap();
            for _ in 0..600 {
                world.step().unwrap();
            }
            assert!(
                world
                    .agents()
                    .iter()
                    .all(|a| a.state() == AgentState::Arrived),
                "seed={seed}, center=[{x}, 0]: {:?}",
                world.agents()
            );
        }
    }
}

#[test]
fn a_stationary_center_agent_leaves_free_space_for_another_arrival() {
    let mut world = parked(Config::default(), &[[0.0, 0.0], [-2.0, 0.0]]);
    world
        .set_command(Command::Gather {
            center: [0.0, 0.0],
            radius: 1.0,
        })
        .unwrap();
    for _ in 0..400 {
        world.step().unwrap();
    }
    assert!(
        world
            .agents()
            .iter()
            .all(|a| a.state() == AgentState::Arrived),
        "{:?}",
        world.agents()
    );
    let a = world.agents()[0].position();
    let b = world.agents()[1].position();
    assert!(a[0].hypot(a[1]) < 0.05);
    assert!(b[0].hypot(b[1]) <= 0.975);
    assert!((a[0] - b[0]).hypot(a[1] - b[1]) > 0.05);
}
