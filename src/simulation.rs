// One PAMI on the table: the Brain's pathfinding, the ControlBoard's control law, the motors and the OTOS

use crate::brain::{self, Obstacle};
use crate::firmware::control_law::{CONTROL_PERIOD, ControlLoop, ControlParams, FULL_DUTY};
use crate::firmware::robot_state::{RobotPose, RobotVel};
use crate::otos::{self, Otos};
use crate::plant::{Plant, Robot, STEP_S};

// Recorded samples per control tick, so slow motion stays smooth
pub const SUBSTEPS: usize = 20;

const TICK_STEPS: usize = steps_in(CONTROL_PERIOD.as_micros() as f64 * 1e-6);
const SAMPLE_STEPS: usize = TICK_STEPS / SUBSTEPS;
const OTOS_STEPS: usize = steps_in(otos::LOOP_S);
const PLAN_STEPS: usize = steps_in(brain::PLAN_PERIOD_S);
const PLAN_LATENCY_STEPS: usize = steps_in(brain::LATENCY_S);

const fn steps_in(seconds: f64) -> usize {
    (seconds / STEP_S).round() as usize
}

#[derive(Clone)]
pub struct Config {
    // Where the move starts, at rest
    pub start: RobotPose,
    pub goal: RobotPose,
    pub params: ControlParams,
    pub robot: Robot,
    // Without it, the control law gets the goal itself
    pub uses_pathfinding: bool,
    pub obstacles: Vec<Obstacle>,
    // Same seed, same sensor noise
    pub seed: u64,
}

#[derive(Clone, Copy)]
pub struct Sample {
    // Since the start of the move
    pub t: f32,
    pub pose: RobotPose,
    // From the OTOS, unwrapped heading. What the control law and the metrics use
    pub measured: RobotPose,
    pub vel: RobotVel,
    pub commands: [i16; 3],
    // What the control law drives to: the path's first point when pathfinding
    pub target: RobotPose,
    // From the robot's edge to the closest obstacle at that time: negative is a collision
    pub clearance_mm: f32,
}

pub struct Plan {
    pub t: f32,
    pub points: Vec<RobotPose>,
}

pub struct Simulation {
    config: Config,
    control: ControlLoop,
    plant: Plant,
    otos: Otos,
    grid: Vec<u8>,
    step: usize,
    move_start: usize,
    target: RobotPose,
    planned_points: Vec<RobotPose>,
    last_sent: Option<RobotPose>,
    next_commands: [i16; 3],
    commands: [i16; 3],
    // Both cover the current move. Plans come one per planning period, none without pathfinding
    pub samples: Vec<Sample>,
    pub plans: Vec<Plan>,
}

impl Simulation {
    pub fn new(config: Config) -> Self {
        let mut control = ControlLoop::default();
        control.params = config.params;
        // Holds still until the Brain's first target
        let target = if config.uses_pathfinding { config.start } else { config.goal };
        Self {
            control,
            plant: Plant::new(config.robot, config.start),
            otos: Otos::new(config.start, config.seed),
            grid: brain::grid(&config.obstacles),
            step: 0,
            move_start: 0,
            target,
            planned_points: vec![],
            last_sent: None,
            next_commands: [0; 3],
            commands: [0; 3],
            samples: vec![],
            plans: vec![],
            config,
        }
    }

    pub fn config(&self) -> &Config {
        &self.config
    }

    // One cost per tile, see brain::grid
    pub fn grid(&self) -> &[u8] {
        &self.grid
    }

    // Since the start of the move
    pub fn elapsed(&self) -> f32 {
        ((self.step - self.move_start) as f64 * STEP_S) as f32
    }

    // Starts a new move from here, without stopping the robot
    pub fn set_goal(&mut self, goal: RobotPose) {
        self.config.goal = goal;
        self.config.start = self.plant.pose();
        self.move_start = self.step;
        self.samples.clear();
        self.plans.clear();
        if !self.config.uses_pathfinding {
            self.send_target(goal);
        }
    }

    pub fn set_obstacles(&mut self, obstacles: Vec<Obstacle>) {
        self.grid = brain::grid(&obstacles);
        self.config.obstacles = obstacles;
    }

    pub fn advance(&mut self, seconds: f64) {
        for _ in 0..steps_in(seconds) {
            self.advance_one_step();
        }
    }

    fn advance_one_step(&mut self) {
        let step = self.step;
        let latency_steps = steps_in(self.config.robot.latency_ms * 1e-3).min(TICK_STEPS - 1);
        if step.is_multiple_of(OTOS_STEPS) {
            self.otos.update(&self.plant);
        }
        if self.config.uses_pathfinding {
            self.plan(step % PLAN_STEPS);
        }
        if step.is_multiple_of(TICK_STEPS) {
            let (pose, vel) = self.otos.read();
            let error = self.target - pose;
            self.next_commands =
                self.control.calculate_motor_commands(error, vel, pose.theta, CONTROL_PERIOD);
        }
        if step % TICK_STEPS == latency_steps {
            self.commands = self.next_commands;
        }
        if step.is_multiple_of(SAMPLE_STEPS) {
            self.record();
        }
        self.plant.step(self.commands.map(|command| command as f64 / FULL_DUTY as f64));
        self.step += 1;
    }

    // The path is computed from the pose at the start of the period, and its target arrives LATENCY_S later
    fn plan(&mut self, step_in_period: usize) {
        if step_in_period == 0 {
            self.planned_points =
                brain::plan_path(&self.grid, self.otos.read().0, self.config.goal);
        }
        if step_in_period == PLAN_LATENCY_STEPS {
            let next = self.planned_points.first().copied();
            // Like LogicTask, only a new target is sent. No path: stop where it is
            if self.last_sent != next {
                self.send_target(next.unwrap_or(self.otos.read().0));
                self.last_sent = next;
            }
            let points = std::mem::take(&mut self.planned_points);
            self.plans.push(Plan { t: self.elapsed(), points });
        }
    }

    fn send_target(&mut self, target: RobotPose) {
        self.target = target;
        self.control.reset();
    }

    fn record(&mut self) {
        self.samples.push(self.now());
    }

    pub fn now(&self) -> Sample {
        let pose = self.plant.pose();
        let distances = self.config.obstacles.iter().map(|obstacle| obstacle.distance(pose));
        Sample {
            t: self.elapsed(),
            pose,
            measured: RobotPose { theta: self.otos.unwrapped_heading(), ..self.otos.read().0 },
            vel: self.plant.velocity(),
            commands: self.commands,
            target: self.target,
            clearance_mm: distances.fold(f32::MAX, f32::min) - brain::TABLE.robot_radius,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::table::{self, ATTACK_S, BLUE_STABLES, YELLOW_MOATS};

    // Enough to cross the table
    const DRIVE_S: f64 = 8.0;

    #[test]
    fn a_new_goal_while_driving_is_reached() {
        for uses_pathfinding in [true, false] {
            let config = table::config(BLUE_STABLES[1].center(), YELLOW_MOATS[1].center());
            let mut simulation = Simulation::new(Config { uses_pathfinding, ..config });
            simulation.advance(1.0);
            let speed = simulation.samples.last().unwrap().vel;
            assert!(speed.vx.hypot(speed.vy) > 200.0, "should still be driving");

            simulation.set_goal(YELLOW_MOATS[2].center());
            assert_eq!(simulation.elapsed(), 0.0);
            simulation.advance(DRIVE_S);
            let trip = table::analyze(&simulation);
            assert!(trip.arrival_s.is_some_and(|t| t < ATTACK_S), "{uses_pathfinding}");
        }
    }

    #[test]
    fn an_opponent_dropped_on_the_path_is_avoided() {
        let mut simulation =
            Simulation::new(table::config(BLUE_STABLES[1].center(), YELLOW_MOATS[2].center()));
        simulation.advance(1.0);
        let next_point = simulation.plans.last().unwrap().points[0];

        let mut obstacles = simulation.config().obstacles.clone();
        obstacles.push(Obstacle::robot(next_point.x, next_point.y, table::PAMI_RADIUS));
        simulation.set_obstacles(obstacles);
        simulation.advance(DRIVE_S);
        let trip = table::analyze(&simulation);
        assert!(trip.arrival_s.is_some(), "never arrived");
        assert!(trip.clearance_mm > 0.0, "hit by {} mm", -trip.clearance_mm);
    }
}
