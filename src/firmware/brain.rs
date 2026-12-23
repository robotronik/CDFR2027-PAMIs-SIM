// The BrainBoard's pathfinding, lidar and logic, compiled from C++ through brain.cpp. The structs have the same layout there

use super::control::RobotPose;
use std::ffi::{CStr, c_char};
use std::ptr::{self, NonNull};
use std::slice;
use std::sync::{LazyLock, Mutex};

pub const PLAYER_COUNT: usize = 4;
const MAX_POINTS: usize = 64;
const MAX_OBJECTS: usize = 64;

#[repr(C)]
#[derive(Clone, Copy, Default)]
struct Pose {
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

// One measure of the lidar. distance: from the lidar
#[repr(C)]
#[derive(Clone, Copy)]
pub struct ScanPoint {
    pub table: Point,
    pub distance: f32,
}

// The C++ Box: aligned with the table, in mm, rounded by its radius. Its methods are in game/table.rs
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

#[repr(C)]
struct RawPlayer {
    id: i32,
    role: *const c_char,
    start: Pose,
}

#[repr(C)]
struct RawDecision {
    has_goal: bool,
    is_stopped: bool,
    is_blocked: bool,
    goal: Pose,
    target: Pose,
}

#[repr(C)]
struct RawLogic {
    _private: [u8; 0],
}

unsafe extern "C" {
    safe fn brainTable() -> RawTable;
    fn brainMakeGrid(objects: *const Obstacle, count: usize, costs: *mut u8);
    fn brainPlanPath(
        costs: *const u8, pose: *const Pose, goal: *const Pose, points: *mut Pose,
        max_points: usize,
    ) -> usize;
    fn brainLidarToTable(degrees: f32, distance: f32, pose: *const Pose) -> Point;
    fn brainFindObjects(
        rotation: *const ScanPoint, count: usize, objects: *mut Point, max_objects: usize,
    ) -> usize;
    fn brainIsBlocked(
        pose: *const Pose, target: *const Pose, seen: *const Point, seen_count: usize,
    ) -> bool;
    fn brainPlayer(index: usize) -> RawPlayer;
    safe fn brainPhaseName(elapsed_ms: i64) -> *const c_char;
    fn brainCreateLogic(player: usize) -> *mut RawLogic;
    fn brainDestroyLogic(logic: *mut RawLogic);
    fn brainDecide(
        logic: *mut RawLogic, elapsed_ms: i64, pose: *const Pose, planned_goal: *const Pose,
        points: *const Pose, point_count: usize, seen: *const Point, seen_count: usize,
    ) -> RawDecision;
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

// grid: from make_grid, or None for what the robot knows of the table. Empty when there is no path
pub fn plan_path(grid: Option<&[u8]>, pose: RobotPose, goal: RobotPose) -> Vec<RobotPose> {
    assert!(grid.is_none_or(|costs| costs.len() == TABLE.lines * TABLE.columns));
    let costs = grid.map_or(ptr::null(), <[u8]>::as_ptr);
    let mut points = [Pose::default(); MAX_POINTS];
    // The C++ works in static arrays: one call at a time
    static LOCK: Mutex<()> = Mutex::new(());
    let _guard = LOCK.lock().unwrap();
    // SAFETY: costs is null or a whole grid, and at most MAX_POINTS poses are written
    let count = unsafe {
        brainPlanPath(costs, &pose.into(), &goal.into(), points.as_mut_ptr(), MAX_POINTS)
    };
    points[..count].iter().map(|&point| point.into()).collect()
}

// degrees: clockwise from the front of the PAMI, as the lidar measures them
pub fn lidar_to_table(degrees: f32, distance: f32, pose: RobotPose) -> Point {
    // SAFETY: only reads the pose
    unsafe { brainLidarToTable(degrees, distance, &pose.into()) }
}

pub fn find_objects(rotation: &[ScanPoint]) -> Vec<Point> {
    let mut objects = vec![Point::default(); MAX_OBJECTS];
    // SAFETY: reads the whole rotation and writes at most MAX_OBJECTS points
    let count = unsafe {
        brainFindObjects(rotation.as_ptr(), rotation.len(), objects.as_mut_ptr(), MAX_OBJECTS)
    };
    objects.truncate(count);
    objects
}

// The emergency stop, for a PAMI that drives without the logic
pub fn is_blocked(pose: RobotPose, target: RobotPose, seen: &[Point]) -> bool {
    // SAFETY: only reads the poses and the points
    unsafe { brainIsBlocked(&pose.into(), &target.into(), seen.as_ptr(), seen.len()) }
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

#[derive(Clone)]
pub struct Trajectory {
    pub goal: RobotPose,
    // Empty when there is no path
    pub points: Vec<RobotPose>,
}

pub struct Decision {
    pub goal: Option<RobotPose>,
    // None: stop
    pub target: Option<RobotPose>,
    pub is_emergency_stop: bool,
}

// The logic of one PAMI, with the role PAMI_CONFIGS gives it
pub struct Logic(NonNull<RawLogic>);

impl Logic {
    pub fn new(player: usize) -> Self {
        assert!(player < PLAYER_COUNT);
        // SAFETY: PAMI_CONFIGS has PLAYER_COUNT lines
        let logic = unsafe { brainCreateLogic(player) };
        Self(NonNull::new(logic).expect("new never returns null"))
    }

    // seen: the objects around, that it stops in front of
    pub fn decide(
        &mut self, elapsed_ms: i64, pose: RobotPose, trajectory: Option<&Trajectory>,
        seen: &[Point],
    ) -> Decision {
        // Without a point the logic stops, whatever the goal
        let (planned_goal, points) =
            trajectory.map_or((pose, &[][..]), |trajectory| (trajectory.goal, &trajectory.points));
        let points: Vec<Pose> = points.iter().map(|&point| point.into()).collect();
        // SAFETY: the logic lives as long as self, and each pointer comes with its length
        let raw = unsafe {
            brainDecide(
                self.0.as_ptr(),
                elapsed_ms,
                &pose.into(),
                &planned_goal.into(),
                points.as_ptr(),
                points.len(),
                seen.as_ptr(),
                seen.len(),
            )
        };
        Decision {
            goal: raw.has_goal.then(|| raw.goal.into()),
            target: (!raw.is_stopped).then(|| raw.target.into()),
            is_emergency_stop: raw.is_blocked,
        }
    }
}

impl Drop for Logic {
    fn drop(&mut self) {
        // SAFETY: made by brainCreateLogic, and freed only here
        unsafe { brainDestroyLogic(self.0.as_ptr()) };
    }
}
