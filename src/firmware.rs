// The code that runs on the boards, included from their repos by build.rs

mod brain;
mod control;
mod knowledge;
mod protocol;

pub use brain::{Goal, Logic, Obstacle, PLAYER_COUNT, Point, Square, TABLE};
pub use brain::{emergency_stop, lidar_to_table, make_grid, phase_name, player};
pub use control::{CONTROL_PERIOD, ControlLoop, ControlParams, FULL_DUTY, WHEEL_ANGLES};
pub use control::{RobotPose, RobotVel, wrap_angle};
pub use knowledge::{Knowledge, Objects, known_grid, plan_path, plan_path_on, publish_objects};
pub use protocol::{MAX_STONES, PROTOCOL};
pub use protocol::{ReportMessage, StartMessage, StoneMessage, TableMessage};
