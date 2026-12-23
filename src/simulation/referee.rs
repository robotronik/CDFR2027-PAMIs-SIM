// Applies the rules of the match to the PAMIs

use super::robot::{Robot, RobotState};
use crate::firmware::{Obstacle, TABLE};
use crate::game::{ATTACK_START_S, BLUE_STABLES, Finisher, MATCH_S, Score};

pub fn watch(robots: &mut [Robot], obstacles: &[Obstacle], time_s: f32) {
    for robot in robots.iter_mut().filter(|robot| robot.state.is_in_play()) {
        if time_s < ATTACK_START_S && !is_in_a_stable(&robot.state) {
            robot.remove(time_s);
        }
        // An opponent that drives into a still PAMI is not its fault
        if robot.state.is_moving() && is_touching_an_opponent(&robot.state, obstacles) {
            robot.state.has_hit_an_opponent = true;
        }
    }
}

// If the match ended at that time
pub fn score(robots: &[Robot], time_s: f32) -> Score {
    let in_play = robots.iter().map(|robot| &robot.state).filter(|state| state.is_in_play());
    let finishers = in_play.map(|state| Finisher {
        pose: state.pose,
        is_moving: time_s >= MATCH_S && state.is_moving(),
        has_hit_an_opponent: state.has_hit_an_opponent,
    });
    Score::of(&finishers.collect::<Vec<_>>())
}

fn is_in_a_stable(state: &RobotState) -> bool {
    BLUE_STABLES.iter().any(|stable| stable.contains_all_of(state.pose))
}

fn is_touching_an_opponent(state: &RobotState, obstacles: &[Obstacle]) -> bool {
    let mut opponents = obstacles.iter().filter(|obstacle| obstacle.is_robot());
    opponents.any(|opponent| opponent.distance(state.pose) < TABLE.robot_radius)
}
