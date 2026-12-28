// One PAMI: the Brain that picks a target, the control law that drives to it, the body that moves

use super::body::Body;
use super::lidar;
use super::mast_image::MastImage;
use super::noise::Noise;
use super::world::{MAST_TICKS, TICK_MS};
use crate::firmware::{
    self, CONTROL_PERIOD, ControlLoop, ControlParams, Goal, Knowledge, Logic, Objects, Obstacle,
    PROTOCOL, Point, RobotPose, RobotVel, Square, TableMessage,
};
use std::rc::Rc;

// Periods of the Brain's tasks, and one rotation of the lidar
const LOGIC_TICKS: usize = 20 / TICK_MS;
const LIDAR_TICKS: usize = 100 / TICK_MS;
const PLAN_TICKS: usize = 100 / TICK_MS;
// Pose read to path followed: 10 ms of SPI, 25 ms of A*, a logic cycle, then SPI again
const PLAN_LATENCY_TICKS: usize = 60 / TICK_MS;

// driveTo of logicTask.cpp follows a path that ends this close to the goal
const GOAL_TOLERANCE_MM: f32 = 200.0;

const MOVING_MM_S: f32 = 5.0;
const MOVING_RAD_S: f32 = 0.05;

// Its lidar noise, one sequence per PAMI
const NOISE_SEED: u64 = 2027;

// Who picks the goal
pub enum Driver {
    Mouse(RobotPose),
    Logic(Logic),
}

pub struct Surroundings<'a> {
    pub tick: usize,
    // The perfect grid of free drive. None: only what the robot knows of the table
    pub grid: Option<&'a [u8]>,
    pub uses_pathfinding: bool,
    pub uses_lidar: bool,
    // The other robots too
    pub obstacles: &'a [Obstacle],
    // What the mast tells them. None: it is silent
    pub mast: Option<&'a MastImage>,
}

#[derive(Clone)]
pub struct RobotState {
    pub id: i32,
    pub pose: RobotPose,
    pub velocity: RobotVel,
    // None: its logic wants to stay there
    pub goal: Option<RobotPose>,
    // None until the first one is planned, empty when there is no path. Its last point is the goal
    pub path: Option<Vec<RobotPose>>,
    // What the control law drives to. None: stopped
    pub target: Option<RobotPose>,
    pub commands: [i16; 3],
    // What its lidar takes for an obstacle, nothing without it
    pub seen: Vec<Square>,
    // A rotation was published: without one, it doesn't move
    pub has_lidar_data: bool,
    // Of those, the ones it takes for opposing PAMIs
    pub opponents: Vec<Square>,
    // What it plans on, from what it knows. None: the snapshot's grid
    pub known_grid: Option<Rc<[u8]>>,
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
            path: None,
            target: None,
            commands: [0; 3],
            seen: vec![],
            has_lidar_data: false,
            opponents: vec![],
            known_grid: None,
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
    path_on_its_way: Option<Vec<RobotPose>>,
    held_pose: RobotPose,
    noise: Noise,
    // Of the emergency stop
    close_cycles: i32,
    // The last table from the mast, and when it came
    heard: Option<(TableMessage, usize)>,
    // The PAMI its role attacks
    attacked: Option<Point>,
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
            noise: Noise::new(NOISE_SEED + id as u64),
            heard: None,
            attacked: None,
            close_cycles: 0,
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
        self.close_cycles = 0;
        self.attacked = None;
        self.set_target(None);
    }

    pub fn remove(&mut self, time_s: f32) {
        self.place(self.state.pose);
        self.state.removed_at_s = Some(time_s);
    }

    // One control period
    pub fn tick(&mut self, around: &Surroundings) {
        self.hear(around);
        // Before the logic, that needs them
        let is_path_arriving = around.tick % PLAN_TICKS == PLAN_LATENCY_TICKS;
        if is_path_arriving && self.path_on_its_way.is_some() {
            self.state.path = self.path_on_its_way.take();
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

    fn hear(&mut self, around: &Surroundings) {
        if let Some(image) = around.mast
            && around.tick.is_multiple_of(MAST_TICKS)
        {
            self.heard = Some((image.message_for(self.state.id as u8), around.tick));
        }
    }

    // What the logic still takes from the mast: nothing older than the Brain's MAX_AGE
    fn fresh_message(&self, tick: usize) -> Option<TableMessage> {
        let is_fresh = |heard: usize| ((tick - heard) * TICK_MS) as u64 <= PROTOCOL.max_age_ms;
        self.heard.filter(|&(_, heard)| is_fresh(heard)).map(|(message, _)| message)
    }

    // What the lidar task and the pathfinding take: once the mast is silent, only the last stones it gave
    fn remembered_message(&self, tick: usize) -> Option<TableMessage> {
        let stones_only = |(message, _): (TableMessage, usize)| TableMessage {
            ally_main_robot_count: 0,
            ally_pami_count: 0,
            opponent_count: 0,
            ..message
        };
        self.fresh_message(tick).or_else(|| self.heard.map(stones_only))
    }

    fn look(&mut self, around: &Surroundings) {
        let Objects { obstacles, opponents } = if around.uses_lidar {
            let pose = self.state.pose;
            let rotation = lidar::scan(pose, around.obstacles, &mut self.noise);
            let lidar = firmware::lidar_to_table(0.0, 0.0, pose);
            firmware::publish_objects(
                &rotation,
                lidar,
                self.remembered_message(around.tick).as_ref(),
            )
        } else {
            Objects::default()
        };
        self.state.seen = obstacles;
        self.state.has_lidar_data = around.uses_lidar;
        self.state.opponents = opponents;
    }

    // Follows cycle of logicTask.cpp, that can't be compiled here
    fn decide(&mut self, around: &Surroundings) {
        let (pose, tick) = (self.state.pose, around.tick);
        let message = self.fresh_message(tick);
        let goal = match &mut self.driver {
            Driver::Mouse(goal) => Goal { pose: Some(*goal), ..Goal::default() },
            Driver::Logic(logic) => {
                let elapsed_ms = (tick * TICK_MS) as i64;
                logic.goal(elapsed_ms, pose, message.as_ref(), &self.state.opponents)
            }
        };
        self.state.goal = goal.pose;
        self.attacked = goal.attacked;
        // It waits until the path to this goal, or one next to it, is planned
        let is_near = |end: &RobotPose, goal: RobotPose| {
            (end.x - goal.x).hypot(end.y - goal.y) < GOAL_TOLERANCE_MM
        };
        let is_to_goal = |path: &&Vec<RobotPose>| {
            path.last().zip(goal.pose).is_some_and(|(end, goal)| is_near(end, goal))
        };
        let path = self.state.path.as_ref().filter(is_to_goal);
        let next = path.and_then(|path| path.first()).copied();
        let next = if goal.is_direct { goal.pose } else { next };
        let seen = self.state.has_lidar_data.then_some(&self.state.seen[..]);
        let is_blocked = firmware::emergency_stop(
            pose,
            next,
            seen,
            self.attacked.as_ref(),
            &mut self.close_cycles,
        );
        self.state.is_emergency_stop = is_blocked;
        let target = if is_blocked { None } else { next };
        // Only a new move is sent
        if target != self.state.target {
            self.set_target(target);
        }
    }

    fn plan(&mut self, around: &Surroundings) {
        let message = self.remembered_message(around.tick);
        let known = Knowledge {
            message: message.as_ref(),
            opponents: &self.state.opponents,
            attacked: self.attacked.as_ref(),
        };
        if around.grid.is_none() {
            let costs = firmware::known_grid(known);
            if self.state.known_grid.as_deref() != Some(&costs[..]) {
                self.state.known_grid = Some(costs.into());
            }
        }
        let pose = self.state.pose;
        self.path_on_its_way = self.state.goal.map(|goal| {
            if !around.uses_pathfinding {
                return vec![goal];
            }
            match around.grid {
                Some(grid) => firmware::plan_path_on(grid, pose, goal),
                None => firmware::plan_path(known, pose, goal),
            }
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
