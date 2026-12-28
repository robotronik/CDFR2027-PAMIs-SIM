// The code that runs on the boards, included from their repos by build.rs

mod brain;
mod control;
mod protocol;

pub use brain::{Logic, Obstacle, PLAYER_COUNT, Point, Square, TABLE};
pub use brain::{
    find_objects, lidar_to_table, make_grid, must_stop, phase_name, plan_path, player,
};
pub use control::{CONTROL_PERIOD, ControlLoop, ControlParams, FULL_DUTY, WHEEL_ANGLES};
pub use control::{RobotPose, RobotVel, wrap_angle};
pub use protocol::{MAX_ALLY_PAMIS, MAX_STONES, PROTOCOL};
pub use protocol::{ReportMessage, StartMessage, StoneMessage, TableMessage};
