// What the mast knows of the simulated table, as the messages say it

use super::PAMI_IDS;
use crate::firmware::{MAX_STONES, Obstacle, Point, RobotPose, StoneMessage};
use crate::game::{MAIN_ROBOT_RADIUS, MATCH_S};
use crate::simulation::{Snapshot, World};
use std::f32::consts::FRAC_PI_2;

#[derive(Default)]
pub struct Table {
    // None: no match runs
    pub elapsed_ms: Option<u32>,
    pub stones: Vec<StoneMessage>,
    // The main robot: the opposing PAMIs have no tag, the real mast can't see them
    pub opponent: Option<Point>,
    // By id, from 1. None outside a match
    pub simulated_pamis: [Option<Point>; PAMI_IDS],
}

impl Table {
    pub fn of(world: &World, is_playing: bool) -> Self {
        let now = world.history().now();
        let is_match_running = world.is_match() && is_playing && now.time_s < MATCH_S;
        let main_robot = now.obstacles.iter().find(|o| o.radius == MAIN_ROBOT_RADIUS);
        let piles = now.obstacles.iter().filter(|obstacle| !obstacle.is_robot());
        Self {
            elapsed_ms: is_match_running.then(|| (now.time_s * 1000.0).round() as u32),
            stones: piles.take(MAX_STONES).map(stone).collect(),
            opponent: main_robot.map(|robot| Point { x: robot.x, y: robot.y }),
            simulated_pamis: if world.is_match() { pamis(now) } else { Default::default() },
        }
    }
}

// The whole pile is one entry, its length along its long side
fn stone(pile: &Obstacle) -> StoneMessage {
    let is_long_along_y = pile.half_length > pile.half_width;
    let theta = if is_long_along_y { FRAC_PI_2 } else { 0.0 };
    StoneMessage {
        pose: RobotPose { x: pile.x, y: pile.y, theta }.into(),
        length: 2.0 * pile.half_width.max(pile.half_length),
        width: 2.0 * pile.half_width.min(pile.half_length),
    }
}

fn pamis(now: &Snapshot) -> [Option<Point>; PAMI_IDS] {
    let mut pamis = [None; PAMI_IDS];
    for robot in now.robots.iter().filter(|robot| robot.is_in_play()) {
        pamis[robot.id as usize - 1] = Some(robot.pose.into());
    }
    pamis
}
