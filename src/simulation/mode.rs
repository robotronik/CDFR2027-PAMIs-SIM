// Free drive or match: which PAMIs are on the table, and what they know of it

use super::robot::{Driver, Robot};
use crate::firmware::{
    self, ControlParams, Logic, Obstacle, PLAYER_COUNT, RobotPose, TABLE, make_grid,
};
use crate::game::{BLUE_STABLES, YELLOW_MOATS};

#[derive(Clone, Copy)]
pub enum Mode {
    // One PAMI goes where the mouse sends it
    FreeDrive(FreeDrive),
    // Each PAMI follows the Brain's logic, from the start signal to the end
    Match(Players),
}

#[derive(Clone, Copy)]
pub struct FreeDrive {
    pub start: RobotPose,
    pub goal: RobotPose,
}

// Which lines of the Brain's PAMI_CONFIGS play
pub type Players = [bool; PLAYER_COUNT];

impl Mode {
    pub fn across_the_table() -> Self {
        let [_, stable] = BLUE_STABLES;
        let [.., moat] = YELLOW_MOATS;
        Self::FreeDrive(FreeDrive { start: stable.center(), goal: moat.center() })
    }

    pub fn line_up(self, gains: ControlParams) -> Vec<Robot> {
        match self {
            Self::FreeDrive(FreeDrive { start, goal }) => {
                vec![Robot::new(1, Driver::Mouse(goal), start, gains)]
            }
            Self::Match(players) => {
                let playing = (0..PLAYER_COUNT).filter(|&player| players[player]);
                playing.map(|player| new_player(player, gains)).collect()
            }
        }
    }

    // Free drive plans on it. In a match, only drawn until a PAMI knows better: where the stones start
    pub fn known_grid(self, obstacles: &[Obstacle]) -> Vec<u8> {
        match self {
            Self::FreeDrive(_) => make_grid(obstacles),
            Self::Match(_) => make_grid(TABLE.quarries),
        }
    }
}

fn new_player(player: usize, gains: ControlParams) -> Robot {
    let config = firmware::player(player);
    Robot::new(config.id, Driver::Logic(Logic::new(player)), config.start, gains)
}
