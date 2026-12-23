// The ControlBoard's control law

include!(concat!(env!("OUT_DIR"), "/control.rs"));

pub use control_law::{CONTROL_PERIOD, ControlLoop, ControlParams, FULL_DUTY, WHEEL_ANGLES};
pub use robot_state::{RobotPose, RobotVel, wrap_angle};
