use super::super::App;
use super::*;
use rust_playground::{playback::PlaybackState, simulation::Simulation};

#[test]
fn hidden_centers_survive_gestures_and_only_end_a_route() {
    let mut lab = Lab::demo();
    let outside = V::new(-5., 0., 1.);
    lab.choose(Tool::Gather);
    lab.finish_gesture(V::Z, outside, true).unwrap();
    assert_eq!(lab.world.groups()[0].enclosed_goal(), Some(V::Z));
    lab.choose(Tool::Follow);
    lab.place(outside).unwrap();
    assert!(lab.world.groups()[0].enclosed_goal().is_none());
    lab.place(V::Z).unwrap();
    assert_eq!(lab.world.groups()[0].enclosed_goal(), Some(V::Z));
    lab.choose(Tool::Route);
    assert!(lab.place(V::Z).is_err());
    lab.place(outside).unwrap();
    lab.place(V::Z).unwrap();
    assert!(lab.place(-outside + V::Z * 2.).is_err());
    lab.finish_route().unwrap();
    assert_eq!(lab.world.groups()[0].enclosed_goal(), Some(V::Z));
}

#[test]
fn switching_pauses_both_worlds_and_preserves_state() {
    let mut app = App::from_world(
        Settings::default(),
        Simulation::empty(Default::default()).unwrap(),
        Vec2::ZERO,
    );
    app.add_group_at([-3., 2.]);
    app.playback.toggle();
    app.advance_playback(0.11);
    let original = app.world.agents().to_vec();
    app.toggle_dimension();
    assert!(app.in_3d);
    assert_eq!(app.playback.state(), PlaybackState::Paused);
    let lab = app.flight.get_or_insert_with(Lab::demo);
    lab.running = true;
    lab.advance(0.065);
    assert_eq!(lab.world.steps(), 1);
    lab.change_z(0.25);
    app.toggle_dimension();
    assert!(!app.in_3d);
    assert_eq!(app.world.agents(), original);
    app.toggle_dimension();
    let lab = app.flight.unwrap();
    assert!(!lab.running);
    assert_eq!(lab.world.steps(), 1);
    assert_eq!(lab.altitude, "1.850");
}

#[test]
fn invalid_obj_keeps_scene_then_valid_file_allows_placement() {
    let mut lab = Lab::demo();
    let original = lab.world.agents().to_vec();
    lab.path = "Cargo.toml".into();
    assert!(lab.import_obj().is_err());
    assert_eq!(lab.world.agents(), original);
    lab.path = "assets/plain.obj".into();
    lab.scale = "2".into();
    lab.import_obj().unwrap();
    assert!(lab.world.groups().is_empty());
    assert_eq!(lab.world.terrain().unwrap().max.z, 9.);
    assert_eq!(
        lab.meshes
            .terrain
            .iter()
            .map(|m| m.indices.len())
            .sum::<usize>(),
        150
    );
    assert!(lab.place(V::Z).is_err());
    lab.place(V::new(-8., 0., 3.)).unwrap();
    assert_eq!(lab.world.agents().len(), 10);
    assert_eq!(lab.world.groups()[0].command, Command::Flock);
}

#[test]
fn gestures_preserve_xyz_and_use_the_correct_endpoint() {
    let mut lab = Lab::demo();
    let from = V::new(-3., 0., 1.);
    let to = V::new(-3., 0., 2.);
    lab.choose(Tool::Fly);
    lab.finish_gesture(from, to, true).unwrap();
    assert_eq!(
        lab.world.groups()[0].command,
        Command::Gather {
            center: to,
            radius: 1.6
        }
    );
    lab.choose(Tool::Gather);
    lab.finish_gesture(from, to, true).unwrap();
    assert_eq!(
        lab.world.groups()[0].command,
        Command::Gather {
            center: from,
            radius: 1.
        }
    );
    lab.choose(Tool::Spread);
    lab.finish_gesture(from, to, true).unwrap();
    assert_eq!(lab.world.groups()[0].command, Command::Spread(1.));
    lab.choose(Tool::Follow);
    lab.place(from).unwrap();
    lab.place(to).unwrap();
    assert_eq!(
        lab.world.groups()[0].command,
        Command::Gather {
            center: to,
            radius: 1.
        }
    );
    lab.choose(Tool::Route);
    lab.place(from).unwrap();
    lab.place(to).unwrap();
    lab.finish_route().unwrap();
    assert_eq!(
        lab.world.groups()[0].command,
        Command::Route {
            points: vec![from, to],
            width: 1.5
        }
    );
}
