// What the vision mast knows of the simulated table, for the simulated PAMIs and the real ones

use super::history::Snapshot;
use super::noise::Noise;
use crate::firmware::{
    MAX_STONES, Obstacle, PLAYER_COUNT, PROTOCOL, Point, RobotPose, StoneMessage, TableMessage,
};
use crate::game::MAIN_ROBOT_RADIUS;
use std::f32::consts::FRAC_PI_2;

// Standard deviation of where it sees a stone or the opposing main robot
const NOISE_MM: f32 = 9.0;

#[derive(Clone, Default)]
pub struct MastImage {
    stones: Vec<StoneMessage>,
    // The main robot: the opposing PAMIs have no tag, the real mast can't see them
    opponent: Option<Point>,
    // By id, from 1. None outside a match
    pub pamis: [Option<Point>; PLAYER_COUNT],
}

impl MastImage {
    // The exact table of that time
    pub fn of(table: &Snapshot, is_match: bool) -> Self {
        let main_robot = table.obstacles.iter().find(|o| o.radius == MAIN_ROBOT_RADIUS);
        let piles = table.obstacles.iter().filter(|obstacle| !obstacle.is_robot());
        let mut pamis = [None; PLAYER_COUNT];
        let in_play = table.robots.iter().filter(|robot| robot.is_in_play());
        for robot in in_play.filter(|_| is_match) {
            pamis[robot.id as usize - 1] = Some(robot.pose.into());
        }
        Self {
            stones: piles.take(MAX_STONES).map(stone).collect(),
            opponent: main_robot.map(|robot| Point { x: robot.x, y: robot.y }),
            pamis,
        }
    }

    pub fn with_noise(mut self, noise: &mut Noise) -> Self {
        let stones = self.stones.iter_mut().map(|stone| &mut stone.pose);
        for pose in stones {
            let mut noisy = RobotPose::from(*pose);
            noisy.x += noise.gaussian(NOISE_MM);
            noisy.y += noise.gaussian(NOISE_MM);
            *pose = noisy.into();
        }
        if let Some(opponent) = &mut self.opponent {
            opponent.x += noise.gaussian(NOISE_MM);
            opponent.y += noise.gaussian(NOISE_MM);
        }
        self
    }

    // Its answer to the PAMI with this id
    pub fn message_for(&self, asking: u8) -> TableMessage {
        let mut message = TableMessage {
            version: PROTOCOL.version,
            message_type: PROTOCOL.table_type,
            ..Default::default()
        };
        let mut allies = self.pamis;
        allies[usize::from(asking) - 1] = None;
        for (slot, ally) in message.ally_pamis.iter_mut().zip(allies.into_iter().flatten()) {
            *slot = ally;
            message.ally_pami_count += 1;
        }
        if let Some(opponent) = self.opponent {
            message.opponents[0] = opponent;
            message.opponent_count = 1;
        }
        for (slot, &stone) in message.stones.iter_mut().zip(&self.stones) {
            *slot = stone;
            message.stone_count += 1;
        }
        message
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
