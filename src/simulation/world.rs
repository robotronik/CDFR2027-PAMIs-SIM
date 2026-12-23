// The table, the PAMIs on it and the time. The window sends it commands and draws its snapshots

use super::history::{History, Snapshot};
use super::mode::{FreeDrive, Mode, Players};
use super::referee;
use super::robot::{Robot, Surroundings};
use crate::firmware::{CONTROL_PERIOD, ControlParams, Obstacle, RobotPose, TABLE};
use crate::game::{ATTACK_START_S, MATCH_S};
use std::rc::Rc;

// The time advances by one control period at a time
pub const TICK_MS: usize = CONTROL_PERIOD.as_millis() as usize;
pub const TICK_S: f32 = TICK_MS as f32 / 1000.0;

const TICKS_PER_S: usize = 1000 / TICK_MS;
const MATCH_TICKS: usize = MATCH_S as usize * TICKS_PER_S;
const ATTACK_START_TICK: usize = ATTACK_START_S as usize * TICKS_PER_S;
// The time stops once nothing has moved for this long
const SETTLED_TICKS: usize = 2 * TICKS_PER_S;

pub enum Command {
    SendGoal(RobotPose),
    PlaceRobot { robot: usize, pose: RobotPose },
    SetObstacles(Vec<Obstacle>),
    SetGains(ControlParams),
    UsePathfinding(bool),
    UseLidar(bool),
    DriveFreely,
    // From 0 s
    StartDrive(FreeDrive),
    StartMatch(Players),
    SkipToAttack,
    Restart,
}

// What a restart keeps
#[derive(Clone)]
struct Settings {
    obstacles: Rc<[Obstacle]>,
    gains: ControlParams,
    uses_pathfinding: bool,
    uses_lidar: bool,
}

pub struct World {
    mode: Mode,
    settings: Settings,
    robots: Vec<Robot>,
    grid: Rc<[u8]>,
    tick: usize,
    move_start_tick: usize,
    last_change_tick: usize,
    history: History,
}

impl World {
    pub fn new() -> Self {
        let settings = Settings {
            obstacles: TABLE.quarries.into(),
            gains: ControlParams::DEFAULT,
            uses_pathfinding: true,
            // Until the Brain can tell the stones from an opponent, it would stop in front of them
            uses_lidar: false,
        };
        Self::begin(Mode::across_the_table(), settings)
    }

    fn begin(mode: Mode, settings: Settings) -> Self {
        let mut world = Self {
            robots: mode.line_up(settings.gains),
            grid: mode.known_grid(&settings.obstacles).into(),
            mode,
            settings,
            tick: 0,
            move_start_tick: 0,
            last_change_tick: 0,
            history: History::default(),
        };
        world.record();
        world
    }

    pub fn mode(&self) -> Mode {
        self.mode
    }

    pub fn is_match(&self) -> bool {
        matches!(self.mode, Mode::Match(_))
    }

    pub fn gains(&self) -> ControlParams {
        self.settings.gains
    }

    pub fn uses_pathfinding(&self) -> bool {
        self.is_match() || self.settings.uses_pathfinding
    }

    pub fn uses_lidar(&self) -> bool {
        self.settings.uses_lidar
    }

    pub fn history(&self) -> &History {
        &self.history
    }

    // Nothing more happens without a command
    pub fn is_settled(&self) -> bool {
        if self.is_match() {
            self.tick >= MATCH_TICKS
        } else {
            self.tick - self.last_change_tick >= SETTLED_TICKS
        }
    }

    pub fn execute(&mut self, command: Command) {
        match command {
            Command::SendGoal(goal) => self.send_goal(goal),
            Command::PlaceRobot { robot, pose } => self.place_robot(robot, pose),
            Command::SetObstacles(obstacles) => {
                self.settings.obstacles = obstacles.into();
                self.grid = self.mode.known_grid(&self.settings.obstacles).into();
            }
            Command::SetGains(gains) => {
                self.settings.gains = gains;
                self.robots.iter_mut().for_each(|robot| robot.set_gains(gains));
            }
            Command::UsePathfinding(is_used) => self.settings.uses_pathfinding = is_used,
            Command::UseLidar(is_used) => self.settings.uses_lidar = is_used,
            Command::DriveFreely => self.begin_again(Mode::across_the_table()),
            Command::StartDrive(drive) => self.begin_again(Mode::FreeDrive(drive)),
            Command::StartMatch(players) => self.begin_again(Mode::Match(players)),
            Command::SkipToAttack => self.advance(ATTACK_START_TICK.saturating_sub(self.tick)),
            Command::Restart => self.begin_again(self.mode),
        }
        self.last_change_tick = self.tick;
        self.measure_clearances();
        self.history.replace_now(self.snapshot());
    }

    fn begin_again(&mut self, mode: Mode) {
        *self = Self::begin(mode, self.settings.clone());
    }

    fn send_goal(&mut self, goal: RobotPose) {
        if let (Mode::FreeDrive(drive), [robot]) = (&mut self.mode, &mut self.robots[..]) {
            drive.goal = goal;
            robot.send_to(goal);
            self.move_start_tick = self.tick;
        }
    }

    fn place_robot(&mut self, robot: usize, pose: RobotPose) {
        let is_score_final = self.is_match() && self.is_settled();
        if is_score_final {
            return;
        }
        self.robots[robot].place(pose);
        self.move_start_tick = self.tick;
        if let Mode::FreeDrive(drive) = &mut self.mode {
            drive.start = pose;
        }
    }

    pub fn advance(&mut self, ticks: usize) {
        for _ in 0..ticks {
            if self.is_settled() {
                return;
            }
            self.advance_one_tick();
        }
    }

    fn advance_one_tick(&mut self) {
        let around: Vec<_> =
            (0..self.robots.len()).map(|robot| self.things_around(robot)).collect();
        // In a match, the Brain doesn't know what moved or where the opponents are (its TODO)
        let grid = (!self.is_match()).then_some(&*self.grid);
        let (tick, uses_pathfinding) = (self.tick, self.uses_pathfinding());
        let uses_lidar = self.settings.uses_lidar;
        for (robot, obstacles) in self.robots.iter_mut().zip(&around) {
            if robot.state.is_in_play() {
                robot.tick(&Surroundings { tick, grid, uses_pathfinding, uses_lidar, obstacles });
            }
        }
        self.tick += 1;
        if self.robots.iter().any(|robot| robot.state.is_moving()) {
            self.last_change_tick = self.tick;
        }
        if self.is_match() && self.tick == ATTACK_START_TICK {
            self.move_start_tick = self.tick;
        }
        self.apply_rules();
        self.record();
    }

    // The obstacles and the other PAMIs
    fn things_around(&self, robot: usize) -> Vec<Obstacle> {
        let others = self.robots.iter().enumerate().filter(|(other, _)| *other != robot);
        let in_play = others.map(|(_, other)| &other.state).filter(|state| state.is_in_play());
        let pamis =
            in_play.map(|state| Obstacle::robot(state.pose.x, state.pose.y, TABLE.robot_radius));
        self.settings.obstacles.iter().copied().chain(pamis).collect()
    }

    fn apply_rules(&mut self) {
        if self.is_match() {
            let time_s = self.time_s();
            referee::watch(&mut self.robots, &self.settings.obstacles, time_s);
        }
    }

    fn record(&mut self) {
        self.measure_clearances();
        self.history.push(self.snapshot());
    }

    fn measure_clearances(&mut self) {
        for robot in 0..self.robots.len() {
            let pose = self.robots[robot].state.pose;
            let around = self.things_around(robot);
            let closest = around.iter().map(|thing| thing.distance(pose));
            self.robots[robot].state.clearance_mm =
                closest.fold(f32::INFINITY, f32::min) - TABLE.robot_radius;
        }
    }

    fn time_s(&self) -> f32 {
        self.tick as f32 * TICK_S
    }

    fn snapshot(&self) -> Snapshot {
        Snapshot {
            time_s: self.time_s(),
            move_start_s: self.move_start_tick as f32 * TICK_S,
            robots: self.robots.iter().map(|robot| robot.state.clone()).collect(),
            obstacles: self.settings.obstacles.clone(),
            grid: self.grid.clone(),
            score: self.is_match().then(|| referee::score(&self.robots, self.time_s())),
        }
    }
}
