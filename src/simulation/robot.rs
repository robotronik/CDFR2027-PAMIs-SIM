// One PAMI: the Brain that picks a target, the control law that drives to it, the body that moves

use super::body::Body;
use super::lidar;
use super::world::TICK_MS;
use crate::firmware::{
    self, CONTROL_PERIOD, ControlLoop, ControlParams, Logic, Obstacle, Point, RobotPose, RobotVel,
    Trajectory,
};

// Periods of the Brain's tasks, and one rotation of the lidar
const LOGIC_TICKS: usize = 20 / TICK_MS;
const LIDAR_TICKS: usize = 100 / TICK_MS;
const PLAN_TICKS: usize = 100 / TICK_MS;
// Pose read to path followed: 10 ms of SPI, 25 ms of A*, a logic cycle, then SPI again
const PLAN_LATENCY_TICKS: usize = 60 / TICK_MS;

const MOVING_MM_S: f32 = 5.0;
const MOVING_RAD_S: f32 = 0.05;

// Who picks the goal
pub enum Driver {
    Mouse(RobotPose),
    Logic(Logic),
}

pub struct Surroundings<'a> {
    pub tick: usize,
    // None: only what the robot knows of the table
    pub grid: Option<&'a [u8]>,
    pub uses_pathfinding: bool,
    pub uses_lidar: bool,
    // The other robots too
    pub obstacles: &'a [Obstacle],
}

#[derive(Clone)]
pub struct RobotState {
    pub id: i32,
    pub pose: RobotPose,
    pub velocity: RobotVel,
    // None: its logic wants to stay there
    pub goal: Option<RobotPose>,
    // None until the first one is planned
    pub trajectory: Option<Trajectory>,
    // What the control law drives to. None: stopped
    pub target: Option<RobotPose>,
    pub commands: [i16; 3],
    // What its lidar finds, nothing without it
    pub seen: Vec<Point>,
    // From its edge to the closest obstacle or robot: negative when they touch, infinite without one
    pub clearance_mm: f32,
    pub is_emergency_stop: bool,
    pub has_hit_an_opponent: bool,
    // By the referee
    pub removed_at_s: Option<f32>,
}

impl RobotState {
    fn at_rest(id: i32, pose: RobotPose) -> Self {
        Self {
            id,
            pose,
            velocity: RobotVel::default(),
            goal: None,
            trajectory: None,
            target: None,
            commands: [0; 3],
            seen: vec![],
            clearance_mm: f32::INFINITY,
            is_emergency_stop: false,
            has_hit_an_opponent: false,
            removed_at_s: None,
        }
    }

    pub fn is_in_play(&self) -> bool {
        self.removed_at_s.is_none()
    }

    pub fn is_moving(&self) -> bool {
        self.speed() > MOVING_MM_S || self.velocity.omega.abs() > MOVING_RAD_S
    }

    pub fn speed(&self) -> f32 {
        self.velocity.vx.hypot(self.velocity.vy)
    }

    pub fn distance_to(&self, pose: RobotPose) -> f32 {
        (pose.x - self.pose.x).hypot(pose.y - self.pose.y)
    }
}

pub struct Robot {
    pub state: RobotState,
    driver: Driver,
    control: ControlLoop,
    body: Body,
    path_on_its_way: Option<Trajectory>,
    held_pose: RobotPose,
}

impl Robot {
    pub fn new(id: i32, driver: Driver, start: RobotPose, gains: ControlParams) -> Self {
        let mut control = ControlLoop::default();
        control.params = gains;
        Self {
            state: RobotState::at_rest(id, start),
            driver,
            control,
            body: Body::at_rest(start),
            path_on_its_way: None,
            held_pose: start,
        }
    }

    pub fn set_gains(&mut self, gains: ControlParams) {
        self.control.params = gains;
    }

    pub fn send_to(&mut self, goal: RobotPose) {
        self.driver = Driver::Mouse(goal);
    }

    // Everything starts over from there: a PAMI that was removed is back in the match
    pub fn place(&mut self, pose: RobotPose) {
        self.state = RobotState::at_rest(self.state.id, pose);
        self.body = Body::at_rest(pose);
        self.path_on_its_way = None;
        self.set_target(None);
    }

    pub fn remove(&mut self, time_s: f32) {
        self.place(self.state.pose);
        self.state.removed_at_s = Some(time_s);
    }

    // One control period
    pub fn tick(&mut self, around: &Surroundings) {
        // Before the logic, that needs them
        let is_path_arriving = around.tick % PLAN_TICKS == PLAN_LATENCY_TICKS;
        if is_path_arriving && self.path_on_its_way.is_some() {
            self.state.trajectory = self.path_on_its_way.take();
        }
        if around.tick.is_multiple_of(LIDAR_TICKS) {
            self.look(around);
        }
        if around.tick.is_multiple_of(LOGIC_TICKS) {
            self.decide(around);
        }
        if around.tick.is_multiple_of(PLAN_TICKS) {
            self.plan(around);
        }
        self.drive();
    }

    fn look(&mut self, around: &Surroundings) {
        self.state.seen =
            if around.uses_lidar { lidar::scan(self.state.pose, around.obstacles) } else { vec![] };
    }

    fn decide(&mut self, around: &Surroundings) {
        let trajectory = self.state.trajectory.as_ref();
        let target = match &mut self.driver {
            Driver::Mouse(goal) => {
                self.state.goal = Some(*goal);
                let next = trajectory.and_then(|trajectory| trajectory.points.first()).copied();
                let is_blocked = next.is_some_and(|target| {
                    firmware::is_blocked(self.state.pose, target, &self.state.seen)
                });
                self.state.is_emergency_stop = is_blocked;
                if is_blocked { None } else { next }
            }
            Driver::Logic(logic) => {
                let elapsed_ms = (around.tick * TICK_MS) as i64;
                let decision =
                    logic.decide(elapsed_ms, self.state.pose, trajectory, &self.state.seen);
                self.state.goal = decision.goal;
                self.state.is_emergency_stop = decision.is_emergency_stop;
                decision.target
            }
        };
        // Like LogicTask, only a new move is sent
        if target != self.state.target {
            self.set_target(target);
        }
    }

    fn plan(&mut self, around: &Surroundings) {
        self.path_on_its_way = self.state.goal.map(|goal| {
            let points = if around.uses_pathfinding {
                firmware::plan_path(around.grid, self.state.pose, goal)
            } else {
                vec![goal]
            };
            Trajectory { goal, points }
        });
    }

    // Like the ControlBoard, a stop holds the pose it came at
    fn set_target(&mut self, target: Option<RobotPose>) {
        self.state.target = target;
        self.held_pose = target.unwrap_or(self.state.pose);
        self.control.reset();
    }

    fn drive(&mut self) {
        let RobotState { pose, velocity, .. } = self.state;
        let error = self.held_pose - pose;
        self.state.commands =
            self.control.calculate_motor_commands(error, velocity, pose.theta, CONTROL_PERIOD);
        self.body.drive(self.state.commands);
        self.state.pose = self.body.pose();
        self.state.velocity = self.body.velocity();
    }
}
