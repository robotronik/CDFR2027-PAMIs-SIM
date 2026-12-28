// What one PAMI makes of the table: from its lidar and the mast to its obstacles and its path

use super::brain::{Point, Pose, Square, TABLE};
use super::control::RobotPose;
use super::protocol::TableMessage;
use std::ptr;
use std::sync::Mutex;

const MAX_POINTS: usize = 64;
const MAX_OBJECTS: usize = 64;
// The C++ plans in static arrays: one call at a time
static PLANNER: Mutex<()> = Mutex::new(());

#[repr(C)]
struct ObjectCounts {
    obstacles: usize,
    opponents: usize,
}

unsafe extern "C" {
    fn brainKnownGrid(
        message: *const TableMessage, opponents: *const Square, opponent_count: usize,
        costs: *mut u8,
    );
    fn brainPlanPath(
        message: *const TableMessage, opponents: *const Square, opponent_count: usize,
        pose: *const Pose, goal: *const Pose, points: *mut Pose, max_points: usize,
    ) -> usize;
    fn brainPlanPathOnGrid(
        costs: *const u8, pose: *const Pose, goal: *const Pose, points: *mut Pose,
        max_points: usize,
    ) -> usize;
    fn brainPublishObjects(
        rotation: *const Point, count: usize, lidar: *const Point, message: *const TableMessage,
        obstacles: *mut Square, opponents: *mut Square, max_objects: usize,
    ) -> ObjectCounts;
}

// What the lidar task writes
#[derive(Default)]
pub struct Objects {
    // All but the stones: the emergency stop
    pub obstacles: Vec<Square>,
    // What the mast doesn't know
    pub opponents: Vec<Square>,
}

fn pointer_to(message: Option<&TableMessage>) -> *const TableMessage {
    message.map_or(ptr::null(), ptr::from_ref)
}

// rotation: its points in the table frame. message: the last one from the mast
pub fn publish_objects(
    rotation: &[Point], lidar: Point, message: Option<&TableMessage>,
) -> Objects {
    let mut obstacles = vec![Square::default(); MAX_OBJECTS];
    let mut opponents = vec![Square::default(); MAX_OBJECTS];
    // SAFETY: reads the whole rotation and writes at most MAX_OBJECTS squares in each
    let counts = unsafe {
        brainPublishObjects(
            rotation.as_ptr(),
            rotation.len(),
            &lidar,
            pointer_to(message),
            obstacles.as_mut_ptr(),
            opponents.as_mut_ptr(),
            MAX_OBJECTS,
        )
    };
    obstacles.truncate(counts.obstacles);
    opponents.truncate(counts.opponents);
    Objects { obstacles, opponents }
}

// The costs the next path is planned on, one per tile
pub fn known_grid(message: Option<&TableMessage>, opponents: &[Square]) -> Vec<u8> {
    let mut costs = vec![0; TABLE.lines * TABLE.columns];
    let message = pointer_to(message);
    // SAFETY: costs has the size of the C++ grid
    unsafe { brainKnownGrid(message, opponents.as_ptr(), opponents.len(), costs.as_mut_ptr()) };
    costs
}

// With what the PAMI knows. Empty when there is no path
pub fn plan_path(
    message: Option<&TableMessage>, opponents: &[Square], pose: RobotPose, goal: RobotPose,
) -> Vec<RobotPose> {
    let mut points = [Pose::default(); MAX_POINTS];
    let _guard = PLANNER.lock().unwrap();
    // SAFETY: reads the message and the squares, and writes at most MAX_POINTS poses
    let count = unsafe {
        brainPlanPath(
            pointer_to(message),
            opponents.as_ptr(),
            opponents.len(),
            &pose.into(),
            &goal.into(),
            points.as_mut_ptr(),
            MAX_POINTS,
        )
    };
    points[..count].iter().map(|&point| point.into()).collect()
}

// On a grid from make_grid instead: free drive
pub fn plan_path_on(grid: &[u8], pose: RobotPose, goal: RobotPose) -> Vec<RobotPose> {
    assert_eq!(grid.len(), TABLE.lines * TABLE.columns);
    let mut points = [Pose::default(); MAX_POINTS];
    let _guard = PLANNER.lock().unwrap();
    // SAFETY: a whole grid, and at most MAX_POINTS poses are written
    let count = unsafe {
        let poses = points.as_mut_ptr();
        brainPlanPathOnGrid(grid.as_ptr(), &pose.into(), &goal.into(), poses, MAX_POINTS)
    };
    points[..count].iter().map(|&point| point.into()).collect()
}
