// The BrainBoard's pathfinding, lidar and logic, compiled from C++ through brain.cpp. The structs have the same layout there

use super::control::RobotPose;
use super::protocol::TableMessage;
use std::ffi::{CStr, c_char};
use std::ptr::{self, NonNull};
use std::slice;
use std::sync::LazyLock;

pub const PLAYER_COUNT: usize = 4;

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct Pose {
    x: f32,
    y: f32,
    theta: f32,
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct Point {
    pub x: f32,
    pub y: f32,
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct Square {
    pub center: Point,
    pub length: f32,
}

// The C++ Box, in mm, rounded by its radius. Its methods are in game/table.rs
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Obstacle {
    pub x: f32,
    pub y: f32,
    pub half_width: f32,
    pub half_length: f32,
    pub radius: f32,
    // Always 0 here: a pile is turned by swapping its halves
    pub theta: f32,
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

#[repr(C)]
struct RawPlayer {
    id: i32,
    role: *const c_char,
    start: Pose,
}

#[repr(C)]
struct RawLogic {
    _private: [u8; 0],
}

#[repr(C)]
struct RawGoal {
    has_pose: bool,
    pose: Pose,
    is_direct: bool,
    is_attacking: bool,
    attacked: Point,
}

unsafe extern "C" {
    safe fn brainTable() -> RawTable;
    fn brainMakeGrid(objects: *const Obstacle, count: usize, costs: *mut u8);
    fn brainLidarToTable(degrees: f32, distance: f32, pose: *const Pose) -> Point;
    fn brainEmergencyStop(
        pose: *const Pose, target: *const Pose, seen: *const Square, seen_count: usize,
        attacked: *const Point, close_cycles: *mut i32,
    ) -> bool;
    fn brainPlayer(index: usize) -> RawPlayer;
    safe fn brainPhaseName(elapsed_ms: i64) -> *const c_char;
    fn brainCreateLogic(player: usize) -> *mut RawLogic;
    fn brainDestroyLogic(logic: *mut RawLogic);
    fn brainRunRole(
        logic: *mut RawLogic, elapsed_ms: i64, pose: *const Pose, message: *const TableMessage,
        opponents: *const Square, opponent_count: usize,
    ) -> RawGoal;
}

pub fn pointer_to<T>(value: Option<&T>) -> *const T {
    value.map_or(ptr::null(), ptr::from_ref)
}

impl From<RobotPose> for Pose {
    fn from(RobotPose { x, y, theta }: RobotPose) -> Self {
        Self { x, y, theta }
    }
}

impl From<RobotPose> for Point {
    fn from(RobotPose { x, y, .. }: RobotPose) -> Self {
        Self { x, y }
    }
}

impl From<Pose> for RobotPose {
    fn from(Pose { x, y, theta }: Pose) -> Self {
        Self { x, y, theta }
    }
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
pub fn make_grid(obstacles: &[Obstacle]) -> Vec<u8> {
    let mut costs = vec![0; TABLE.lines * TABLE.columns];
    // SAFETY: costs has the size of the C++ grid
    unsafe { brainMakeGrid(obstacles.as_ptr(), obstacles.len(), costs.as_mut_ptr()) };
    costs
}

// degrees: clockwise from the front of the PAMI, as the lidar measures them
pub fn lidar_to_table(degrees: f32, distance: f32, pose: RobotPose) -> Point {
    // SAFETY: only reads the pose
    unsafe { brainLidarToTable(degrees, distance, &pose.into()) }
}

// target: None for a move that is a stop. seen: the obstacles, None without lidar data. attacked: the PAMI it
// ignores. close_cycles: kept from one call to the next
pub fn emergency_stop(
    pose: RobotPose, target: Option<RobotPose>, seen: Option<&[Square]>, attacked: Option<&Point>,
    close_cycles: &mut i32,
) -> bool {
    let (seen, count) = seen.map_or((ptr::null(), 0), |seen| (seen.as_ptr(), seen.len()));
    let target = target.map(Pose::from);
    let target = pointer_to(target.as_ref());
    let attacked = pointer_to(attacked);
    // SAFETY: reads the poses, the squares and the point, and writes the counter
    unsafe { brainEmergencyStop(&pose.into(), target, seen, count, attacked, close_cycles) }
}

// One line of PAMI_CONFIGS
pub struct Player {
    pub id: i32,
    pub role: &'static str,
    pub start: RobotPose,
}

pub fn player(index: usize) -> Player {
    assert!(index < PLAYER_COUNT);
    // SAFETY: PAMI_CONFIGS has PLAYER_COUNT lines
    let raw = unsafe { brainPlayer(index) };
    Player { id: raw.id, role: constant_text(raw.role), start: raw.start.into() }
}

pub fn phase_name(elapsed_ms: i64) -> &'static str {
    constant_text(brainPhaseName(elapsed_ms))
}

fn constant_text(text: *const c_char) -> &'static str {
    // SAFETY: only called on string literals of the Brain
    unsafe { CStr::from_ptr(text) }.to_str().expect("the Brain's names are in ASCII")
}

// The logic of one PAMI, with the role PAMI_CONFIGS gives it
pub struct Logic(NonNull<RawLogic>);

#[derive(Default)]
pub struct Goal {
    // None: it wants to stay there
    pub pose: Option<RobotPose>,
    // Without the pathfinding
    pub is_direct: bool,
    // The opposing PAMI it no longer avoids
    pub attacked: Option<Point>,
}

impl Logic {
    pub fn new(player: usize) -> Self {
        assert!(player < PLAYER_COUNT);
        // SAFETY: PAMI_CONFIGS has PLAYER_COUNT lines
        let logic = unsafe { brainCreateLogic(player) };
        Self(NonNull::new(logic).expect("new never returns null"))
    }

    // message: the last one from the mast, None if it is too old
    pub fn goal(
        &mut self, elapsed_ms: i64, pose: RobotPose, message: Option<&TableMessage>,
        opponents: &[Square],
    ) -> Goal {
        let (message, count) = (pointer_to(message), opponents.len());
        // SAFETY: the logic lives as long as self. Reads the pose, the message and the squares
        let raw = unsafe {
            let logic = self.0.as_ptr();
            brainRunRole(logic, elapsed_ms, &pose.into(), message, opponents.as_ptr(), count)
        };
        Goal {
            pose: raw.has_pose.then(|| raw.pose.into()),
            is_direct: raw.is_direct,
            attacked: raw.is_attacking.then_some(raw.attacked),
        }
    }
}

impl Drop for Logic {
    fn drop(&mut self) {
        // SAFETY: made by brainCreateLogic, and freed only here
        unsafe { brainDestroyLogic(self.0.as_ptr()) };
    }
}
