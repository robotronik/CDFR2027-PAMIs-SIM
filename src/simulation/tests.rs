use super::*;
use crate::firmware::{Obstacle, RobotPose};
use crate::game::{ATTACK_START_S, BLUE_STABLES, MATCH_S, PAMI_RADIUS, YELLOW_MOATS};

const ALL: Players = [true; 4];

fn ticks(seconds: f32) -> usize {
    (seconds / TICK_S).round() as usize
}

fn current_drive(world: &World) -> Drive {
    Drive::measure(world.history().move_of(world.history().now()), 0)
}

fn new_match(players: Players) -> World {
    let mut world = World::new();
    world.execute(Command::StartMatch(players));
    world
}

// The whole chain: path.cpp, the control law and the body
#[test]
fn every_moat_is_reached_without_a_collision() {
    // 85 with the Brain's safety margin, 32 without
    const MIN_CLEARANCE_MM: f32 = 50.0;
    for stable in &BLUE_STABLES {
        for moat in &YELLOW_MOATS {
            let mut world = World::new();
            world.execute(Command::PlaceRobot { robot: 0, pose: stable.center() });
            world.execute(Command::SendGoal(moat.center()));
            world.advance(ticks(15.0));
            let drive = current_drive(&world);
            let label = format!("{} to {}", stable.name, moat.name);
            println!(
                "{label}: {:?} s, {:.0} mm, {:.0} mm from stones, {:.0} mm/s, {} targets",
                drive.arrival_s,
                drive.travel_mm,
                drive.clearance_mm,
                drive.top_speed,
                drive.next_point_changes
            );
            assert!(world.is_settled(), "{label} never stops");
            assert!(drive.arrival_s.is_some(), "{label} never arrives");
            assert!(drive.clearance_mm > MIN_CLEARANCE_MM, "{label} grazes a stone");
            assert!(drive.border_clearance_mm > 0.0, "{label} hits the border");
        }
    }
}

#[test]
fn a_new_goal_while_driving_is_reached_and_the_clock_goes_on() {
    for uses_pathfinding in [true, false] {
        let mut world = World::new();
        world.execute(Command::UsePathfinding(uses_pathfinding));
        world.execute(Command::SendGoal(YELLOW_MOATS[1].center()));
        world.advance(ticks(1.0));
        assert!(world.history().now().robots[0].speed() > 200.0, "should still be driving");

        world.execute(Command::SendGoal(YELLOW_MOATS[2].center()));
        assert_eq!(world.history().now().time_s, 1.0);
        world.advance(ticks(8.0));
        assert!(current_drive(&world).arrival_s.is_some(), "{uses_pathfinding}");
        // No two snapshots share a time
        let times = |index| world.history().at(index as f32 * TICK_S).time_s;
        assert!((1..ticks(4.0)).all(|index| times(index) > times(index - 1)));
    }
}

#[test]
fn an_opponent_dropped_on_the_path_is_avoided() {
    let mut world = World::new();
    world.advance(ticks(1.0));
    let now = world.history().now();
    let next_point = now.robots[0].target.expect("it is driving");
    let mut obstacles = now.obstacles.to_vec();
    obstacles.push(Obstacle::robot(next_point.x, next_point.y, PAMI_RADIUS));
    world.execute(Command::SetObstacles(obstacles));
    world.advance(ticks(8.0));
    let drive = current_drive(&world);
    assert!(drive.arrival_s.is_some(), "never arrived");
    assert!(drive.clearance_mm > 0.0, "hit by {} mm", -drive.clearance_mm);
}

#[test]
fn the_past_is_not_changed_by_a_command() {
    let mut world = World::new();
    world.advance(ticks(1.0));
    let old_goal = world.history().now().robots[0].goal;
    world.advance(ticks(0.5));
    world.execute(Command::SendGoal(YELLOW_MOATS[0].center()));
    world.execute(Command::SetObstacles(vec![]));
    world.advance(ticks(0.5));
    let past = world.history().at(1.0);
    assert_eq!((past.time_s, past.move_start_s), (1.0, 0.0));
    assert_eq!(past.robots[0].goal, old_goal);
    assert!(!past.obstacles.is_empty());
    // The new goal, at 1.5 s, starts another move
    let last_of_the_move = world.history().move_of(past).last().unwrap();
    assert!((last_of_the_move.time_s - 1.49).abs() < 0.001);
}

#[test]
fn a_match_lasts_100_s_with_the_players_chosen() {
    let mut world = new_match([true, false, true, true]);
    let ids: Vec<_> = world.history().now().robots.iter().map(|robot| robot.id).collect();
    assert_eq!(ids, [1, 3, 4]);
    world.execute(Command::SkipToAttack);
    assert_eq!(world.history().now().time_s, ATTACK_START_S);
    world.advance(ticks(2.0 * MATCH_S));
    assert_eq!(world.history().now().time_s, MATCH_S);
    assert!(world.history().now().score.is_some());
}

#[test]
fn a_pami_in_a_moat_scores_and_one_out_too_early_is_removed() {
    let moat = YELLOW_MOATS[0].center();
    let mut world = new_match(ALL);
    let place = |world: &mut World, pose: RobotPose| {
        world.execute(Command::PlaceRobot { robot: 1, pose });
    };
    let points = |world: &World| world.history().now().score.unwrap().total();
    place(&mut world, moat);
    world.advance(1);
    assert!(!world.history().now().robots[1].is_in_play());
    assert_eq!(points(&world), 0);

    world.execute(Command::Restart);
    world.execute(Command::SkipToAttack);
    place(&mut world, moat);
    world.advance(ticks(MATCH_S));
    assert!(world.history().now().robots.iter().all(RobotState::is_in_play));
    assert_eq!(points(&world), 5);

    // The final score can't be changed
    place(&mut world, BLUE_STABLES[0].center());
    assert_eq!(points(&world), 5);
}

#[test]
fn a_goal_sent_while_driving_keeps_the_start() {
    let mut world = World::new();
    let start = world.history().now().robots[0].pose;
    world.advance(ticks(1.0));
    world.execute(Command::SendGoal(YELLOW_MOATS[0].center()));
    world.execute(Command::Restart);
    assert_eq!(world.history().now().robots[0].pose, start);
}

#[test]
fn a_new_drive_begins_at_0_s_with_its_start_and_goal() {
    let mut world = World::new();
    world.advance(ticks(1.0));
    let (start, goal) = (BLUE_STABLES[0].center(), YELLOW_MOATS[1].center());
    world.execute(Command::StartDrive(FreeDrive { start, goal }));
    let now = world.history().now();
    assert_eq!((now.time_s, now.robots[0].pose), (0.0, start));
    world.advance(ticks(8.0));
    assert_eq!(world.history().now().robots[0].goal, Some(goal));
    assert!(current_drive(&world).arrival_s.is_some());
}

#[test]
fn the_lidar_stops_a_pami_in_both_modes_and_nothing_does_without_it() {
    for is_match in [false, true] {
        for uses_lidar in [false, true] {
            let mut world = if is_match { new_match(ALL) } else { World::new() };
            world.execute(Command::UseLidar(uses_lidar));
            world.advance(ticks(5.0));
            let robot = &world.history().now().robots[0];
            assert_eq!(!robot.seen.is_empty(), uses_lidar);
            if !is_match {
                assert_eq!(robot.is_emergency_stop, uses_lidar);
                assert_eq!(current_drive(&world).arrival_s.is_some(), !uses_lidar);
            }
        }
    }
}
