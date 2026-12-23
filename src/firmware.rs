// The code that runs on the boards, included from their repos by build.rs

mod brain;
mod control;

pub use brain::{Logic, Obstacle, PLAYER_COUNT, Point, ScanPoint, TABLE, Trajectory};
pub use brain::{
    find_objects, is_blocked, lidar_to_table, make_grid, phase_name, plan_path, player,
};
pub use control::{CONTROL_PERIOD, ControlLoop, ControlParams, FULL_DUTY, WHEEL_ANGLES};
pub use control::{RobotPose, RobotVel, wrap_angle};
