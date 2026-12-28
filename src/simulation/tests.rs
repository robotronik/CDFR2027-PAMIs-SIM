use super::*;
use crate::firmware::{Obstacle, RobotPose, TABLE};
use crate::game::{
    ATTACK_START_S, BLUE_STABLES, MAIN_ROBOT_RADIUS, MATCH_S, PAMI_RADIUS, YELLOW_MOATS,
};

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
    world.advance(1);
    assert!(world.history().now().robots.iter().all(RobotState::is_in_play));
    assert_eq!(points(&world), 5);

    world.advance(ticks(MATCH_S));
    let final_score = points(&world);
    place(&mut world, BLUE_STABLES[0].center());
    assert_eq!(points(&world), final_score, "the final score can't be changed");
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
            // With it, the stones aren't obstacles, and little else is in sight
            world.execute(Command::UseMast(false));
            world.advance(ticks(5.0));
            let robot = &world.history().now().robots[0];
            assert_eq!(!robot.seen.is_empty(), uses_lidar);
        }
    }
}

// Where the default free drive starts, a PAMI that stands in the way of its first move
// aside: from the line of the move to its centre
fn drive_at_an_opponent(uses_lidar: bool, uses_mast: bool, aside: f32) -> World {
    let mut world = World::new();
    world.execute(Command::UseLidar(uses_lidar));
    world.execute(Command::UseMast(uses_mast));
    world.execute(Command::UsePathfinding(false));
    let goal = world.history().now().robots[0].pose;
    let goal = RobotPose { x: 0.0, ..goal };
    world.execute(Command::SendGoal(goal));
    let mut obstacles = TABLE.quarries.to_vec();
    obstacles.push(Obstacle::robot(400.0, goal.y - aside, PAMI_RADIUS));
    world.execute(Command::SetObstacles(obstacles));
    world.advance(ticks(5.0));
    world
}

#[test]
fn an_opposing_pami_in_its_lane_stops_it_with_or_without_the_mast() {
    for uses_mast in [false, true] {
        let world = drive_at_an_opponent(true, uses_mast, 100.0);
        let robot = &world.history().now().robots[0];
        assert!(robot.is_emergency_stop && robot.clearance_mm > 0.0, "mast {uses_mast}");
        let taken_for_opponents =
            robot.opponents.iter().any(|o| (o.center.x - 400.0).abs() < 100.0);
        assert!(taken_for_opponents, "mast {uses_mast}");
    }
}

#[test]
fn one_beside_the_lane_lets_it_pass_after_a_while() {
    let world = drive_at_an_opponent(true, true, 300.0);
    assert!(current_drive(&world).arrival_s.is_some());
}

#[test]
fn a_parked_opponent_on_the_route_holds_it_half_a_second_then_it_goes_around() {
    let mut world = World::new();
    let start = world.history().now().robots[0].pose;
    let goal = YELLOW_MOATS[2].center();
    let mut obstacles = TABLE.quarries.to_vec();
    let (x, y) = ((start.x + goal.x) / 2.0, (start.y + goal.y) / 2.0);
    obstacles.push(Obstacle::robot(x, y, PAMI_RADIUS));
    world.execute(Command::SetObstacles(obstacles));
    world.advance(ticks(10.0));
    let drive = current_drive(&world);
    let snapshots = world.history().move_of(world.history().now());
    let stopped = snapshots.iter().filter(|s| s.robots[0].is_emergency_stop).count();
    let stopped_s = stopped as f32 * TICK_S;
    println!("parked: stopped {stopped_s} s, arrival {:?}", drive.arrival_s);
    assert!((0.4..1.5).contains(&stopped_s), "stopped {stopped_s} s");
    assert!(drive.arrival_s.is_some() && drive.clearance_mm > 0.0);
}

#[test]
fn without_lidar_data_it_does_not_move() {
    let world = drive_at_an_opponent(false, true, 300.0);
    let robot = &world.history().now().robots[0];
    assert!(robot.is_emergency_stop && current_drive(&world).travel_mm == 0.0);
}

// The 4 PAMIs play their roles from 85 s, with one more robot on the table. uses_mast: still there at 85 s
fn attack(uses_mast: bool, opponent: Obstacle) -> World {
    let mut world = new_match(ALL);
    let mut obstacles = TABLE.quarries.to_vec();
    obstacles.push(opponent);
    world.execute(Command::SetObstacles(obstacles));
    world.execute(Command::SkipToAttack);
    let starts = &world.history().now().robots;
    let is_home = |robot: &RobotState| BLUE_STABLES.iter().any(|s| s.contains_all_of(robot.pose));
    assert!(starts.iter().all(is_home), "left early");
    world.execute(Command::UseMast(uses_mast));
    world.advance(ticks(MATCH_S));
    world
}

fn assert_nobody_hit_anything(world: &World) {
    for index in 0..ALL.len() {
        let drive = Drive::measure(world.history().move_of(world.history().now()), index);
        let robot = &world.history().now().robots[index];
        assert!(robot.is_in_play(), "PAMI {} removed", robot.id);
        assert!(drive.clearance_mm > 0.0, "PAMI {} hits something", robot.id);
    }
}

#[test]
fn the_attackers_take_the_3_moats_around_a_main_robot() {
    let world = attack(true, Obstacle::robot(0.0, 0.0, MAIN_ROBOT_RADIUS));
    assert_nobody_hit_anything(&world);
    assert_eq!(world.history().now().score.unwrap().total(), 15);
}

// The lidar takes the stones for opponents, and their discs close the paths
#[test]
fn if_the_mast_is_lost_they_hit_nothing_even_if_they_do_not_arrive() {
    let world = attack(false, Obstacle::robot(0.0, 0.0, MAIN_ROBOT_RADIUS));
    println!("{:?} moats", world.history().now().score.map(|score| score.moats));
    assert_nobody_hit_anything(&world);
}

#[test]
fn an_opposing_pami_on_its_spot_sends_an_attacker_to_another_one() {
    // Wider, the Brain finds no way to either end of the moat
    const RADIUS: f32 = 75.0;
    let moat = YELLOW_MOATS[1].center();
    let world = attack(true, Obstacle::robot(moat.x, moat.y, RADIUS));
    assert_nobody_hit_anything(&world);
    assert_eq!(world.history().now().score.unwrap().total(), 15);
}

#[test]
fn the_defender_faces_an_opposing_pami_in_our_moats_without_touching_it() {
    // What the arm may have to reach
    const MAX_GAP_MM: f32 = 90.0;
    for (x, y) in [(0.0, 450.0), (571.0, 679.0), (-571.0, 679.0)] {
        let world = attack(true, Obstacle::robot(x, y, PAMI_RADIUS));
        let defender = &world.history().now().robots[3];
        let direction = (y - defender.pose.y).atan2(x - defender.pose.x);
        assert_nobody_hit_anything(&world);
        println!("({x}, {y}): {:.0} mm away", defender.clearance_mm);
        assert!(defender.clearance_mm < MAX_GAP_MM, "far from ({x}, {y})");
        assert!((direction - defender.pose.theta).cos() > 0.95, "looks away from ({x}, {y})");
    }
}

#[test]
fn once_the_mast_is_silent_the_paths_still_avoid_the_last_stones_it_gave() {
    let mut world = new_match(ALL);
    // A pile moved to the middle of an empty part of the table
    let mut obstacles = TABLE.quarries.to_vec();
    obstacles[0] = Obstacle::stones(0.0, -1000.0);
    world.execute(Command::SetObstacles(obstacles));
    world.advance(ticks(1.0));
    world.execute(Command::UseMast(false));
    world.advance(ticks(2.0));
    let grid = world.history().now().robots[0].known_grid.clone().expect("it has planned");
    let tile = TABLE.half_width * 2.0 / TABLE.lines as f32;
    let line = (TABLE.half_width / tile) as usize;
    let column = ((TABLE.half_length - 1000.0) / tile) as usize;
    assert_eq!(grid[line * TABLE.columns + column], TABLE.blocked);
}

#[test]
fn a_match_with_noise_plays_the_same_way_every_time() {
    let poses = |world: &World| -> Vec<_> {
        world.history().now().robots.iter().map(|robot| robot.pose).collect()
    };
    let play = || attack(true, Obstacle::robot(0.0, 0.0, MAIN_ROBOT_RADIUS));
    assert_eq!(poses(&play()), poses(&play()));
}
