// The BrainBoard's side: its real pathfinding, compiled from C++ by build.rs, and when its targets arrive

use crate::firmware::robot_state::RobotPose;
use std::slice;
use std::sync::{LazyLock, Mutex};

// Period of the Brain's pathfinding task
pub const PLAN_PERIOD_S: f64 = 0.1;
// Pose read to target received: up to 10 ms of SPI, 25 ms of A*, 20 ms of logic cycle, then SPI again
pub const LATENCY_S: f64 = 0.06;

const MAX_POINTS: usize = 64;

// Same layout as the C++ Pose
#[repr(C)]
#[derive(Clone, Copy, Default)]
struct Pose {
    x: f32,
    y: f32,
    theta: f32,
}

// Same layout as the C++ Box: aligned with the table, in mm, rounded by its radius
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Obstacle {
    pub x: f32,
    pub y: f32,
    pub half_width: f32,
    pub half_length: f32,
    pub radius: f32,
}

#[repr(C)]
struct RawTable {
    lines: usize,
    columns: usize,
    quarries: *const Obstacle,
    quarry_count: usize,
    half_width: f32,
    half_length: f32,
    robot_radius: f32,
    blocked: u8,
}

unsafe extern "C" {
    safe fn brainTable() -> RawTable;
    fn brainGrid(objects: *const Obstacle, count: usize, costs: *mut u8);
    fn brainPlan(
        costs: *const u8, pose: *const Pose, goal: *const Pose, points: *mut Pose,
        max_points: usize,
    ) -> usize;
}

pub struct Table {
    // Grid size. Lines go along x, columns along y
    pub lines: usize,
    pub columns: usize,
    // Cost of a tile the robot can't enter
    pub blocked: u8,
    pub half_width: f32,
    pub half_length: f32,
    // The stones at the start of the match
    pub quarries: &'static [Obstacle],
    pub robot_radius: f32,
}

pub static TABLE: LazyLock<Table> = LazyLock::new(|| {
    let raw = brainTable();
    Table {
        lines: raw.lines,
        columns: raw.columns,
        blocked: raw.blocked,
        half_width: raw.half_width,
        half_length: raw.half_length,
        // SAFETY: a constant C++ array of this size
        quarries: unsafe { slice::from_raw_parts(raw.quarries, raw.quarry_count) },
        robot_radius: raw.robot_radius,
    }
});

// One cost per tile, line by line
pub fn grid(obstacles: &[Obstacle]) -> Vec<u8> {
    let mut costs = vec![0; TABLE.lines * TABLE.columns];
    // SAFETY: costs has the size of the C++ grid
    unsafe { brainGrid(obstacles.as_ptr(), obstacles.len(), costs.as_mut_ptr()) };
    costs
}

// costs: from grid(). Empty when there is no path
pub fn plan_path(costs: &[u8], pose: RobotPose, goal: RobotPose) -> Vec<RobotPose> {
    assert_eq!(costs.len(), TABLE.lines * TABLE.columns);
    // The C++ works in static arrays: one call at a time
    static LOCK: Mutex<()> = Mutex::new(());
    let _guard = LOCK.lock().unwrap();
    let to_c = |pose: RobotPose| Pose { x: pose.x, y: pose.y, theta: pose.theta };
    let mut points = [Pose::default(); MAX_POINTS];
    // SAFETY: costs has the size of the C++ grid, and brainPlan writes at most MAX_POINTS poses
    let count = unsafe {
        brainPlan(costs.as_ptr(), &to_c(pose), &to_c(goal), points.as_mut_ptr(), MAX_POINTS)
    };
    points[..count].iter().map(|p| RobotPose { x: p.x, y: p.y, theta: p.theta }).collect()
}
