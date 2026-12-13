use super::{
    Tool,
    camera::*,
    glyphs::{agent_outline, movement_direction},
    objects::ObjectProperties,
    settings::Settings,
};
use macroquad::prelude::*;
use rust_playground::simulation::Route;

#[test]
fn coursework_maps_match_seed_42_results_and_fit_the_smallest_view() {
    use rust_playground::{playback::PlaybackState, simulation::AgentState};
    let mut app = empty_app();
    let area = Rect::new(
        super::PANEL,
        super::HEADER,
        1000. - super::PANEL,
        688. - super::HEADER - super::FOOTER,
    );
    let mut initial = None;
    for (map, weight, avoid, arrived, inside) in [
        (0, 5, true, 20, 5),
        (0, 15, true, 20, 20),
        (1, 15, true, 20, 20),
        (2, 15, true, 20, 19),
        (3, 15, true, 20, 20),
        (1, 15, false, 0, 0),
        (2, 15, false, 0, 0),
        (3, 15, false, 12, 12),
    ] {
        app.demo_weight = weight;
        app.demo_avoid = avoid;
        app.open_gather(map, area).unwrap();
        assert_eq!(app.playback.state(), PlaybackState::Paused);
        assert_eq!(app.selected_group, Some(0));
        assert_eq!(app.world.group(0).unwrap().spawn().seed, 42);
        let positions: Vec<_> = app
            .world
            .agents()
            .iter()
            .map(|a| (a.position(), a.velocity()))
            .collect();
        assert_eq!(&positions, initial.get_or_insert_with(|| positions.clone()));
        for p in positions
            .iter()
            .map(|(p, _)| *p)
            .chain([[13.5, 0.], [12., 1.5], [12., -1.5]])
            .chain(app.world.obstacles().iter().flat_map(|o| o.vertices()))
        {
            assert!(area.contains(screen_point(p, app.camera, app.zoom, area)));
        }
        let steps = if map == 0 { 2000 } else { 600 };
        assert_eq!(app.experiment_horizon, None);
        for _ in 0..steps {
            app.world.step().unwrap();
        }
        assert_eq!(
            app.world
                .agents()
                .iter()
                .filter(|a| a.state() == AgentState::Arrived)
                .count(),
            arrived
        );
        assert!(
            app.group_counts().contains(&format!("У крузі {inside}/20")),
            "{}",
            app.group_counts()
        );
        super::locale::toggle();
        let info = app.group_counts();
        assert!(
            info.contains(&format!("Arrived {arrived}/20    Inside {inside}/20")),
            "{info}"
        );
        super::locale::toggle();
        assert_eq!(app.world.steps(), steps);
    }
}

#[test]
fn built_in_examples_run_past_the_coursework_checkpoints() {
    use rust_playground::playback::PlaybackState;
    let area = Rect::new(super::PANEL, super::HEADER, 660., 486.);
    let mut app = empty_app();
    for (scene, steps) in [(0, 2000), (3, 600), (4, 600)] {
        if scene == 4 {
            app.open_free_demo(
                include_str!("../../../analysis/experiments/paired-a.boids"),
                area,
            )
            .unwrap();
        } else {
            app.open_gather(scene, area).unwrap();
        }
        app.playback.toggle();
        for _ in 0..=steps {
            app.advance_playback(0.1);
        }
        assert_eq!(app.world.steps(), steps + 1);
        assert_eq!(app.playback.state(), PlaybackState::Running);
        app.playback.toggle();
    }
}

#[test]
fn new_scene_leaves_an_empty_editor_after_a_coursework_example() {
    let mut app = empty_app();
    assert!(app.scene_empty());
    assert_eq!(app.settings_tab, 0);
    app.open_gather(2, Rect::new(super::PANEL, super::HEADER, 660., 486.))
        .unwrap();
    assert_eq!(app.settings_tab, 5);
    assert!(!app.scene_empty());
    app.new_scene();
    assert!(app.scene_empty());
    assert_eq!(app.settings_tab, 0);
    assert!(app.demo_map.is_none());
    assert!(app.experiment_horizon.is_none());
    assert!(app.tool == Tool::Inspect);
}

#[test]
fn running_demo_cannot_be_replaced_and_restart_keeps_gather() {
    let mut app = empty_app();
    let area = Rect::new(300., 74., 970., 626.);
    app.open_gather(1, area).unwrap();
    app.playback.toggle();
    assert!(app.open_gather(0, area).is_err());
    assert_eq!(app.world.obstacles().len(), 1);
    app.world.step().unwrap();
    let restarted = app.world.restarted().unwrap();
    assert_eq!(restarted.steps(), 0);
    assert_eq!(restarted.obstacles(), app.world.obstacles());
    assert_eq!(
        restarted.group(0).unwrap().command(),
        app.world.group(0).unwrap().command()
    );
}

#[test]
fn experiment_open_preserves_current_world_on_error_and_uses_the_recipe_horizon() {
    use rust_playground::simulation::Experiment;
    let mut recipe =
        Experiment::parse(include_str!("../../../analysis/experiments/paired-a.boids")).unwrap();
    recipe.spawn.center = [12.0, -7.0];
    let settings = Settings::default();
    let mut app = super::App::from_world(settings, recipe.build().unwrap(), Vec2::ZERO);
    app.world.step().unwrap();
    let mut invalid = recipe.clone();
    invalid.config.speed = f64::NAN;
    assert!(app.open_experiment(invalid).is_err());
    assert_eq!(app.world.steps(), 1);
    assert_eq!(app.experiment_horizon, None);

    let expected = recipe.build().unwrap();
    app.open_experiment(recipe.clone()).unwrap();
    assert_eq!(app.world.agents(), expected.agents());
    assert_eq!(app.settings.config().unwrap(), recipe.config);
    assert_eq!(app.experiment_horizon, Some(recipe.steps));
    assert_eq!(app.camera, recipe.spawn.center);
    assert_eq!(app.recipe_name.as_deref(), Some(recipe.name.as_str()));
    app.experiment_horizon = Some(2);
    app.playback.toggle();
    app.advance_playback(1.0);
    assert_eq!(app.world.steps(), 2);
    assert_eq!(
        app.playback.state(),
        rust_playground::playback::PlaybackState::Paused
    );
    app.playback.toggle();
    app.advance_playback(0.1);
    assert_eq!(app.world.steps(), 3);
}

#[test]
fn scene_tools_validate_properties_and_restart_preserves_the_scene_and_route() {
    let settings = Settings::default();
    let mut world = settings.build().unwrap();
    assert_eq!(world.config().body_radius, 0.1);
    let mut properties = ObjectProperties::default();
    properties
        .create(Tool::Rectangle, [5.0, 0.0], None)
        .unwrap()
        .apply(&mut world, None)
        .unwrap();
    properties
        .create(Tool::Wind, [0.0, 0.0], None)
        .unwrap()
        .apply(&mut world, None)
        .unwrap();
    properties
        .create(Tool::Noise, [0.0, 0.0], None)
        .unwrap()
        .apply(&mut world, None)
        .unwrap();
    world
        .set_route(Route::new(vec![[0.0, 0.0], [8.0, 0.0]], 0.5).unwrap())
        .unwrap();
    properties.values[10] = "-1".into();
    assert!(properties.create(Tool::Noise, [0.0, 0.0], None).is_err());
    assert_eq!(world.noise_zones().len(), 1);
    let recreated = settings.build_with_scene(Some(&world)).unwrap();
    assert_eq!(recreated.obstacle(), world.obstacle());
    assert_eq!(recreated.wind_zones(), world.wind_zones());
    assert_eq!(recreated.noise_zones(), world.noise_zones());
    assert_eq!(recreated.route(), world.route());
}

#[test]
fn coordinates_round_trip_with_y_up_and_a_panned_camera() {
    let area = Rect::new(300.0, 74.0, 900.0, 704.0);
    let camera = [2.0, -3.0];
    let point = [4.0, 5.0];
    let screen = screen_point(point, camera, 80.0, area);
    let recovered = world_point(screen, camera, 80.0, area);
    assert_eq!(point, recovered);
    assert!(screen.y < area.y + area.h / 2.0);
}

#[test]
fn pending_settings_are_validated_before_replacing_a_run() {
    let mut settings = Settings::default();
    let world = settings.build().unwrap();
    settings.values[4] = "0".into();
    assert!(settings.build().is_err());
    assert_eq!(world.agents().len(), 10);
    assert_eq!(world.steps(), 0);
}

#[test]
fn wheel_zoom_is_reversible_and_keeps_the_center_fixed() {
    let delta = if cfg!(target_os = "windows") {
        120.0
    } else {
        1.0
    };
    let area = Rect::new(300.0, 74.0, 900.0, 704.0);
    let center = vec2(area.x + area.w / 2.0, area.y + area.h / 2.0);
    let camera = [2.0, -3.0];
    let mut steps = 0.0;
    change_zoom(&mut steps, wheel_steps(delta));
    assert!((zoom_at(steps) - 88.0).abs() < 1e-10);
    assert_eq!(world_point(center, camera, zoom_at(steps), area), camera);
    change_zoom(&mut steps, wheel_steps(-delta));
    assert_eq!(zoom_at(steps), 80.0);
    change_zoom(&mut steps, 10000.0);
    assert!((zoom_at(steps) - 500.0).abs() < 1e-10);
}

#[test]
fn movement_marker_follows_velocity_and_remembers_direction_while_stopped() {
    let east = movement_direction(vec2(0.0, -1.0), [1.0, 0.0]);
    assert_eq!(east, vec2(1.0, 0.0));
    assert_eq!(movement_direction(east, [0.0, 0.0]), east);
    let west = movement_direction(east, [-1.0, 0.0]);
    assert_eq!(west, vec2(-1.0, 0.0));
    let outline = agent_outline(vec2(30.0, 20.0), west);
    assert_eq!(outline[0], vec2(22.0, 20.0));
    assert_eq!(outline.len(), 5);
}

#[test]
fn route_weights_are_editable_and_validated_with_other_settings() {
    let mut settings = Settings::default();
    settings.values[14] = "0.7".into();
    settings.values[15] = "0".into();
    let world = settings.build().unwrap();
    assert_eq!(world.config().route_centering, 0.7);
    assert_eq!(world.config().route_cohesion, 0.0);
    settings.values[15] = "-1".into();
    assert!(settings.build().is_err());
}

fn empty_app() -> super::App {
    super::App::from_world(
        Settings::default(),
        rust_playground::simulation::Simulation::empty(Default::default()).unwrap(),
        vec2(0.0, 0.0),
    )
}

#[test]
fn group_deletion_requires_pause_and_clears_selection() {
    let mut app = empty_app();
    app.settings.values[0] = "1".into();
    app.add_group_at([-3.0, 0.0]);
    app.add_group_at([3.0, 0.0]);
    app.select_group(Some(0));
    app.playback.toggle();
    app.remove_selected_group();
    assert_eq!(app.world.groups().len(), 2);
    app.playback.toggle();
    app.remove_selected_group();
    assert_eq!(app.world.groups().len(), 1);
    assert_eq!(app.world.agents().len(), 1);
    assert_eq!(app.markers.len(), 1);
    assert!(app.selected_group.is_none());
}

#[test]
fn viewer_accepts_more_than_a_thousand_agents() {
    let mut app = empty_app();
    app.settings.values[0] = "1001".into();
    app.settings.values[2] = "60".into();
    app.add_group_at([0.0, 0.0]);
    assert_eq!(app.world.agents().len(), 1001, "{:?}", app.notice);
    app.settings.values[0] = "1".into();
    app.add_group_at([200.0, 0.0]);
    assert_eq!(app.world.agents().len(), 1002, "{:?}", app.notice);
    app.settings.values[0] = "0".into();
    assert!(app.settings.spawn([0.0, 0.0]).is_err());
}
#[test]
fn empty_scene_adds_groups_live_and_finishes_commands_after_assignment() {
    use rust_playground::{playback::PlaybackState, simulation::Command};
    let mut app = empty_app();
    assert!(app.world.agents().is_empty());
    app.settings.values[0] = "2".into();
    app.settings.values[2] = "0.5".into();
    app.choose_tool(Tool::AddAgents);
    app.add_group_at([-3.0, 0.0]);
    assert_eq!(app.world.groups().len(), 1);
    assert!(app.tool == Tool::Inspect);
    assert_eq!(app.markers.len(), 2);
    app.playback.toggle();
    app.add_group_at([3.0, 0.0]);
    assert_eq!(app.playback.state(), PlaybackState::Running);
    assert_eq!(app.world.group(1).unwrap().command(), Command::Flock);
    app.select_group(Some(0));
    app.choose_tool(Tool::Fly);
    app.issue_target(Tool::Fly, [0.0, 4.0], None);
    assert!(app.tool == Tool::Inspect);
    assert!(matches!(
        app.world.group(0).unwrap().command(),
        Command::Gather { .. }
    ));
    assert_eq!(app.world.group(1).unwrap().command(), Command::Flock);
    let hash = app.world.group(0).unwrap().profile_hash();
    app.settings.values[3] = "0.5".into();
    app.apply_profile();
    assert_eq!(app.world.group(0).unwrap().profile_hash(), hash);
    app.playback.toggle();
    app.apply_profile();
    assert_ne!(app.world.group(0).unwrap().profile_hash(), hash);
    app.choose_tool(Tool::Route);
    app.draft_route = vec![[-3.0, 0.0], [-3.0, 5.0]];
    app.save_path();
    assert!(app.tool == Tool::Inspect);
    assert_eq!(app.world.paths().len(), 1);
    assert_eq!(app.world.group(0).unwrap().command(), Command::FollowRoute);
    app.new_scene();
    assert!(app.world.groups().is_empty());
    assert!(app.world.agents().is_empty());
}

#[test]
fn new_groups_default_to_free_boids_even_after_selecting_a_hovering_group() {
    use rust_playground::simulation::Command;
    let mut app = empty_app();
    app.settings.values[0] = "1".into();
    app.add_group_at([-3.0, 0.0]);
    assert_eq!(app.world.group(0).unwrap().command(), Command::Flock);
    app.command_group(Command::Hold).unwrap();
    app.select_group(Some(0));
    app.add_group_at([3.0, 0.0]);
    assert_eq!(app.world.group(1).unwrap().command(), Command::Flock);
}

#[test]
fn presets_restore_environment_without_replacing_groups() {
    use rust_playground::simulation::Rectangle;
    let mut app = empty_app();
    app.settings.values[0] = "1".into();
    app.add_group_at([0.0, 0.0]);
    let path = std::env::temp_dir().join(format!(
        "viewer-scene-{}-{}.swarm",
        std::process::id(),
        std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap()
            .as_nanos()
    ));
    app.preset_path = path.to_string_lossy().into_owned();
    let obstacle = Rectangle::new([10.0, 0.0], 1.0, 2.0).unwrap();
    app.world.add_obstacle(obstacle).unwrap();
    app.save_preset();
    assert!(path.exists(), "{}", app.preset_status);
    app.world
        .add_obstacle(Rectangle::new([15.0, 0.0], 1.0, 2.0).unwrap())
        .unwrap();
    let agents = app.world.agents().to_vec();
    app.playback.toggle();
    app.load_preset();
    assert_eq!(app.world.obstacles().len(), 2);
    app.playback.toggle();
    app.load_preset();
    assert_eq!(app.world.obstacles(), &[obstacle], "{}", app.preset_status);
    assert_eq!(app.world.agents(), agents);
    assert_eq!(app.world.groups().len(), 1);
    std::fs::remove_file(path).unwrap();
}
#[test]
fn rectangle_width_and_height_are_independent_before_rotation() {
    let draft = super::placement::RectangleDraft {
        anchor: [0.0, 0.0],
        width: 4.0,
    };
    let shape = draft.shape([4.0, 2.0]).unwrap();
    assert_eq!(shape.length(), 4.0);
    assert_eq!(shape.width(), 2.0);
    assert_eq!(shape.center(), [2.0, 1.0]);
    let rotated = shape.rotated(std::f64::consts::FRAC_PI_2).unwrap();
    assert_eq!(rotated.length(), 4.0);
    assert_eq!(rotated.width(), 2.0);
}
