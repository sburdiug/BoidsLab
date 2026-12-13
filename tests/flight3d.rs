#![cfg(feature = "flight3d")]
use rust_playground::{
    flight3d::{Command, Field, Spawn, Terrain, V, World},
    simulation::{Agent, AgentState::*, Config, Interaction, Simulation},
};

fn single(w: &mut World, pos: V, d: V, c: Config) -> usize {
    let id = w
        .add_group(
            c,
            Spawn {
                center: pos,
                radius: 0.,
                count: 1,
                seed: 42,
            },
        )
        .unwrap();
    w.command(id, Command::Hold).unwrap();
    w.command(id, Command::Move(d)).unwrap();
    id
}

fn straight() -> Config {
    Config {
        speed: 4.,
        dt: 1.,
        obstacle_weight: 0.,
        turn_response: 1.,
        ..Config::default()
    }
}

fn cube() -> World {
    World::new(Some(
        Terrain::obj(include_bytes!("../assets/cube.obj"), false, 1.).unwrap(),
    ))
}

#[test]
fn enclosed_goal_covers_the_five_exposed_faces_and_restarts() {
    let mut w = cube();
    let (c, spawn, _) = World::demo_settings();
    assert!(w.enclosed(V::Z));
    assert!(!w.fits(V::Z, c.body_radius));
    assert!(
        w.add_group(
            c,
            Spawn {
                center: V::Z,
                ..spawn
            }
        )
        .is_err()
    );
    w.add_group(c, spawn).unwrap();
    w.command(
        0,
        Command::Gather {
            center: V::Z,
            radius: 0.35,
        },
    )
    .unwrap();
    assert_eq!(w.groups()[0].enclosed_goal(), Some(V::Z));
    for _ in 0..400 {
        w.step();
    }
    let first = w.agents().to_vec();
    assert!(w.contacts().is_empty());
    for a in &first {
        assert_eq!(a.state, Arrived);
        assert!(w.fits(a.position, c.body_radius));
        assert!((w.clearance(a.position) - c.body_radius - c.obstacle_clearance).abs() < 1e-5);
        assert!(a.velocity.length() < 1e-8);
    }
    for normal in [V::X, -V::X, V::Y, -V::Y, V::Z] {
        assert!(first.iter().any(|a| (a.position - V::Z).dot(normal) > 1.24));
    }
    w.restart();
    for _ in 0..400 {
        w.step();
    }
    assert_eq!(w.agents(), first);
    w.command(0, Command::Flock).unwrap();
    assert_eq!(w.groups()[0].enclosed_goal(), None);
    assert!(w.agents().iter().all(|a| a.state == Moving));
}

#[test]
fn hidden_goal_brakes_on_sight_or_collides_at_the_body_radius() {
    for (speed, view, weight, expected) in [
        (1., 1., 1., Arrived),
        (3., 4., 1., Arrived),
        (3., 1., 1., Terminated),
        (1., 1., 0.1, Terminated),
        (1., 4., 0., Terminated),
    ] {
        let mut w = cube();
        let config = Config {
            speed,
            neighbor_radius: view,
            obstacle_weight: weight,
            dt: 0.05,
            ..Config::default()
        };
        single(&mut w, V::new(-7., 0., 1.), V::X, config);
        w.command(
            0,
            Command::Gather {
                center: V::Z,
                radius: 3.,
            },
        )
        .unwrap();
        let mut slowed = false;
        for _ in 0..200 {
            w.step();
            let a = w.agents()[0];
            if a.position.x < -1. - view {
                assert!((a.velocity.x - speed).abs() < 1e-8);
            }
            slowed |= a.velocity.x > 0.01 && a.velocity.x < 0.99 * speed;
        }
        let a = w.agents()[0];
        assert_eq!(a.state, expected, "{a:?}");
        if expected == Arrived {
            assert!(slowed && w.contacts().is_empty());
            assert!((a.position.x + 1.25).abs() < 1e-6);
        } else {
            assert_eq!(w.contacts().len(), 1);
            assert!((a.position.x + 1.1).abs() < 1e-6);
        }
    }
}

#[test]
fn only_the_route_end_can_be_inside_the_cube() {
    let mut w = cube();
    let p = V::new(-5., 0., 1.);
    single(&mut w, p, V::X, Config::default());
    let route = |points| Command::Route { points, width: 0.5 };
    w.command(0, route(vec![p, p + V::X, V::Z])).unwrap();
    assert!(w.command(0, route(vec![p, V::Z, -p + 2. * V::Z])).is_err());
    assert!(w.command(0, route(vec![p, V::ZERO])).is_err());
    assert!(w.command(0, route(vec![p, V::Z * 100.])).is_err());
    for _ in 0..120 {
        w.step();
    }
    let a = w.agents()[0];
    assert_eq!(a.state, Arrived);
    assert_eq!(a.waypoint, 2);
    assert!((a.position.x + 1.25).abs() < 1e-6);
    assert!(w.contacts().is_empty());
}

#[test]
fn spheres_cross_only_at_matching_altitude() {
    for dz in [0., 0.4] {
        let mut w = World::new(None);
        single(&mut w, V::new(-2., 0., 2.), V::X, straight());
        single(&mut w, V::new(2., 0., 2. + dz), -V::X, straight());
        for (i, j) in [(0, 1), (1, 0)] {
            w.interaction(i, j, Interaction::Ignore).unwrap();
        }
        w.step();
        if dz == 0. {
            assert_eq!(w.contacts().len(), 1);
            assert!((w.contacts()[0].time - 0.475).abs() < 1e-8);
            assert!(w.agents().iter().all(|a| a.state == Terminated));
        } else {
            assert!(w.contacts().is_empty());
            assert_eq!(w.agents()[0].position.x, 2.);
        }
    }
}

#[test]
fn boundaries_and_mesh_sweep() {
    for (p, d, end) in [
        (V::new(0., 0., 2.), -V::Z, 0.1),
        (V::new(0., 0., 8.), V::Z, 9.9),
    ] {
        let mut w = World::new(None);
        single(&mut w, p, d, straight());
        assert!(w.set_ceiling(p.z).is_err());
        w.step();
        assert_eq!(w.agents()[0].state, Terminated);
        assert!((w.agents()[0].position.z - end).abs() < 1e-8);
    }
    let mut w = World::demo();
    w.remove_group(0);
    assert!(!w.fits(V::Z, 0.1));
    single(&mut w, V::new(-2., 0., 1.5), V::X, straight());
    w.step();
    assert_eq!(w.agents()[0].state, Terminated);
    assert!((w.agents()[0].position.x + 0.9).abs() < 1e-5);
}

#[test]
fn obj_axes_scale_and_inclined_surface() {
    let slope = b"v -4 -4 0\nv 4 -4 0\nv 0 4 2\nf -3 -2 -1\n";
    let t = Terrain::obj(slope, false, 2.).unwrap();
    assert_eq!(t.max, V::new(8., 8., 4.));
    assert!((t.distance(V::Z * 2.)).abs() < 1e-8);
    let mut w = World::new(Some(t));
    single(&mut w, V::Z * 4., -V::Z, straight());
    w.step();
    assert!((w.agents()[0].position.z - (2. + 0.1 * 1.0625_f64.sqrt())).abs() < 1e-5);
    for invalid in [
        b"SWARM_SCENE_V1".as_slice(),
        b"v 1 1 1\nf 1 1 2",
        b"v nan 0 0\nv 1 2 3\nv 2 3 4\nf 1 2 3",
    ] {
        assert!(Terrain::obj(invalid, true, 1.).is_err());
    }
}

#[test]
fn demo_restarts_and_climbs() {
    let mut w = World::demo();
    let mut peak = f64::NEG_INFINITY;
    for _ in 0..400 {
        w.step();
        for a in w.agents() {
            peak = peak.max(a.position.z);
        }
    }
    let first = w.agents().to_vec();
    let n = first.iter().filter(|a| a.state == Arrived).count();
    let inside = first
        .iter()
        .filter(|a| a.position.distance(V::new(7., 0., 1.6)) <= 1.6)
        .count();
    eprintln!(
        "peak {peak}, arrived {n}, inside {inside}, contacts {:?}",
        w.contacts()
    );
    assert!(peak > 2.5);
    assert!(w.contacts().is_empty());
    assert_eq!(n, 18);
    assert_eq!(inside, 18);
    w.restart();
    for _ in 0..400 {
        w.step();
    }
    assert_eq!(w.agents(), first);
}

#[test]
fn route_climbs_then_descends_and_stops() {
    let mut w = World::new(None);
    single(&mut w, V::Z, V::X, Config::default());
    let points = vec![V::Z, V::new(1., 0., 6.), V::new(3., 0., 1.)];
    w.command(0, Command::Route { points, width: 0.6 }).unwrap();
    let mut peak = 1.0_f64;
    for _ in 0..200 {
        w.step();
        peak = peak.max(w.agents()[0].position.z);
    }
    assert!(peak > 5.6);
    let a = w.agents()[0];
    assert_eq!(a.state, Arrived);
    assert_eq!(a.waypoint, 2);
    assert!(a.position.distance(V::new(3., 0., 1.)) < 0.3);
}

#[test]
fn planar_flock_matches_2d_and_vertical_separation_works() {
    let c = Config {
        turn_response: 0.3,
        ..Config::default()
    };
    let mut w = World::new(None);
    let mut init = vec![];
    for (x, y, dx, dy) in [(0., 0., 1., 0.), (0.25, 0., 0., 1.), (0.4, 0.5, -1., 0.)] {
        let id = single(&mut w, V::new(x, y, 5.), V::new(dx, dy, 0.), c);
        w.command(id, Command::Flock).unwrap();
        init.push(Agent::new([x, y], [dx, dy]).unwrap());
    }
    let mut baseline = Simulation::new(c, init).unwrap();
    for _ in 0..10 {
        w.step();
        baseline.step().unwrap();
        for (a, b) in w.agents().iter().zip(baseline.agents()) {
            let [x, y] = b.position();
            assert!(a.position.distance(V::new(x, y, 5.)) < 1e-9);
        }
    }
    let mut w = World::new(None);
    for z in [3., 3.25] {
        let id = single(&mut w, V::Z * z, V::X, c);
        w.command(id, Command::Spread(0.7)).unwrap();
    }
    for _ in 0..20 {
        w.step();
    }
    assert!((w.agents()[0].position.z - 2.775).abs() < 1e-6);
    assert!(w.agents().iter().all(|a| a.state == Arrived));
}

#[test]
fn wind_has_vertical_drift_even_in_hold() {
    let mut w = World::new(None);
    single(&mut w, V::Z, V::X, Config::default());
    w.command(0, Command::Hold).unwrap();
    w.add_field(Field {
        center: V::Z,
        size: V::splat(1.),
        wind: V::Z * 3.,
        noise: 0.,
    })
    .unwrap();
    w.step();
    assert!((w.agents()[0].position.z - 1.2).abs() < 1e-9);
}

#[test]
fn visible_ground_does_not_cause_permanent_climb() {
    for (z, climbs) in [(0.8, false), (0.14, true)] {
        let mut world = World::new(None);
        single(&mut world, V::Z * z, V::X, Config::default());
        world.step();
        let a = world.agents()[0];
        assert_eq!(a.velocity.z > 0., climbs);
        assert_eq!(a.avoidance.z > 0., climbs);
        if !climbs {
            for _ in 0..50 {
                world.step();
            }
            assert_eq!(world.agents()[0].position.z, z);
        }
    }
}

fn guided(terrain: Terrain, start: V, target: V, ceiling: f64) -> World {
    let mut world = World::new(Some(terrain));
    world.set_ceiling(ceiling).unwrap();
    single(
        &mut world,
        start,
        V::X,
        Config {
            neighbor_radius: 2.5,
            ..Config::default()
        },
    );
    world
        .command(
            0,
            Command::Gather {
                center: target,
                radius: 0.2,
            },
        )
        .unwrap();
    world
}

#[test]
fn detour_under_low_ceiling_must_pass_to_the_side() {
    let terrain = Terrain::obj(include_bytes!("../assets/plain.obj"), true, 1.).unwrap();
    let mut w = guided(terrain, V::new(-5., 0., 1.), V::new(5., 0., 1.), 2.);
    let mut lateral = 0_f64;
    for _ in 0..350 {
        w.step();
        let p = w.agents()[0].position;
        lateral = lateral.max(p.y.abs());
        assert!((0.1..1.9).contains(&p.z));
    }
    assert_eq!(w.agents()[0].state, Arrived, "{:?}", w.agents()[0]);
    assert!(lateral > 3.1 && w.contacts().is_empty());
}

#[test]
fn climb_slope_and_return_to_target_altitude() {
    let t = Terrain::obj(
        b"v -4 -6 0\nv -4 6 0\nv 0 -6 3\nv 0 6 3\nv 4 -6 0\nv 4 6 0\nf 1 3 4 2\nf 3 5 6 4",
        false,
        1.,
    )
    .unwrap();
    let mut w = guided(t, V::new(-5., 0., 1.), V::new(5., 0., 1.), 6.);
    let mut peak = 0_f64;
    for _ in 0..200 {
        w.step();
        peak = peak.max(w.agents()[0].position.z);
    }
    let a = w.agents()[0];
    assert_eq!(a.state, Arrived, "{a:?}");
    assert!((a.position.z - 1.).abs() < 0.11 && peak > 3.1 && w.contacts().is_empty());
}

#[test]
fn passage_checks_sphere_against_both_edges() {
    for (half, expected) in [(0.12, Moving), (0.08, Terminated)] {
        let obj = format!(
            "v 0 -3 0\nv 0 -{half} 0\nv 0 -{half} 2\nv 0 -3 2\nv 0 {half} 0\nv 0 3 0\nv 0 3 2\nv 0 {half} 2\nf 1 2 3 4\nf 5 6 7 8"
        );
        let mut w = World::new(Some(Terrain::obj(obj.as_bytes(), false, 1.).unwrap()));
        single(&mut w, V::new(-2., 0., 1.), V::X, straight());
        w.step();
        assert_eq!(w.agents()[0].state, expected);
    }
}

#[test]
fn vertical_rules_obey_directional_policies_and_route_weight_is_inactive_in_free_flight() {
    for (weight, sign) in [(0, -1.), (1, 1.), (2, 1.)] {
        let c = Config {
            turn_response: 1.,
            separation_radius: 0.9,
            separation_weight: if weight == 0 { 1. } else { 0. },
            alignment_weight: if weight == 1 { 1. } else { 0. },
            cohesion_weight: if weight == 2 { 1. } else { 0. },
            route_cohesion: 100.,
            ..Config::default()
        };
        for policy in [Interaction::React, Interaction::Avoid, Interaction::Ignore] {
            let mut w = World::new(None);
            single(&mut w, V::Z * 4., V::X, c);
            single(&mut w, V::Z * 4.5, V::Z, c);
            w.interaction(0, 1, policy).unwrap();
            w.interaction(1, 0, Interaction::Ignore).unwrap();
            w.command(0, Command::Flock).unwrap();
            w.step();
            let reacts =
                policy == Interaction::React || (policy == Interaction::Avoid && weight == 0);
            assert_eq!(
                w.agents()[0].velocity,
                if reacts { V::Z * sign } else { V::X }
            );
            assert_eq!(w.agents()[1].velocity, V::Z);
        }
    }
}

#[test]
fn noisy_observations_repeat_and_invalid_edits_are_atomic() {
    let mut w = World::demo();
    w.add_field(Field {
        center: V::Z * 2.,
        size: V::splat(22.),
        wind: V::ZERO,
        noise: 0.015,
    })
    .unwrap();
    for _ in 0..15 {
        w.step();
    }
    let first = w.agents().to_vec();
    let original = w.groups()[0].command.clone();
    assert!(
        w.command(
            0,
            Command::Gather {
                center: V::NEG_Z,
                radius: 1.
            }
        )
        .is_err()
    );
    assert!(
        w.profile(
            0,
            Config {
                body_radius: 4.,
                ..w.groups()[0].config
            }
        )
        .is_err()
    );
    assert_eq!(w.agents(), first);
    assert_eq!(w.groups()[0].command, original);
    w.restart();
    for _ in 0..15 {
        w.step();
    }
    assert_eq!(w.agents(), first);
}
