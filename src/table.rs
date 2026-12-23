// The 2027 table: zones from the rules (plan G.1), obstacles, and how well a drive across it went

use crate::brain::{Obstacle, TABLE};
use crate::firmware::control_law::ControlParams;
use crate::firmware::robot_state::RobotPose;
use crate::plant::Robot;
use crate::simulation::{Config, Sample, Simulation};
use std::f32::consts::FRAC_PI_4;

// The PAMIs may only leave their stable for the last 15 s
pub const ATTACK_S: f32 = 15.0;

// If the opponents are round: the rules limit the deployed perimeter to 700 and 1400 mm
pub const PAMI_RADIUS: f32 = 111.0;
pub const MAIN_ROBOT_RADIUS: f32 = 223.0;

pub const ARRIVED_MM: f32 = 10.0;

// The table at the start of the match, with the firmwares' own settings
pub fn config(start: RobotPose, goal: RobotPose) -> Config {
    Config {
        start,
        goal,
        params: ControlParams::DEFAULT,
        robot: Robot::default(),
        uses_pathfinding: true,
        obstacles: TABLE.quarries.to_vec(),
        seed: 1,
    }
}

impl Obstacle {
    // A pile of 3 stones, its long side along y
    pub fn stones(x: f32, y: f32) -> Self {
        Self { x, y, half_width: 55.0, half_length: 160.0, radius: 0.0 }
    }

    pub fn robot(x: f32, y: f32, radius: f32) -> Self {
        Self { x, y, half_width: 0.0, half_length: 0.0, radius }
    }

    pub fn turn(&mut self) {
        std::mem::swap(&mut self.half_width, &mut self.half_length);
    }

    // To its edge, negative inside a robot
    pub fn distance(&self, pose: RobotPose) -> f32 {
        let dx = ((pose.x - self.x).abs() - self.half_width).max(0.0);
        let dy = ((pose.y - self.y).abs() - self.half_length).max(0.0);
        dx.hypot(dy) - self.radius
    }
}

// angle: the long side, from the x axis
pub struct Zone {
    pub name: &'static str,
    pub x: f32,
    pub y: f32,
    pub angle: f32,
    pub half_width: f32,
    pub half_length: f32,
}

const fn stable(name: &'static str, x: f32, y: f32) -> Zone {
    Zone { name, x, y, angle: 0.0, half_width: 150.0, half_length: 100.0 }
}

const fn moat(name: &'static str, x: f32, y: f32, angle: f32) -> Zone {
    Zone { name, x, y, angle, half_width: 200.0, half_length: 100.0 }
}

pub const BLUE_STABLES: [Zone; 2] =
    [stable("top stable", -850.0, 1400.0), stable("bottom stable", 850.0, 1400.0)];
pub const YELLOW_MOATS: [Zone; 3] = [
    moat("top moat", -571.0, -679.0, FRAC_PI_4),
    moat("middle moat", 0.0, -450.0, 0.0),
    moat("bottom moat", 571.0, -679.0, -FRAC_PI_4),
];

impl Zone {
    pub fn center(&self) -> RobotPose {
        RobotPose { x: self.x, y: self.y, theta: 0.0 }
    }

    pub fn corners(&self) -> [[f64; 2]; 4] {
        let (sin, cos) = self.angle.sin_cos();
        [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)].map(|(side_x, side_y)| {
            let (dx, dy) = (side_x * self.half_width, side_y * self.half_length);
            [(self.x + cos * dx - sin * dy) as f64, (self.y + sin * dx + cos * dy) as f64]
        })
    }
}

pub struct Trip {
    // When the OTOS pose got to the goal for good: the control law can't see its drift
    pub arrival_s: Option<f32>,
    // From the real pose, drift included
    pub final_error_mm: f32,
    pub travel_mm: f32,
    // Closest the robot's edge came to an obstacle, then to the border: negative is a collision
    pub clearance_mm: f32,
    pub border_clearance_mm: f32,
    pub top_speed: f32,
    pub target_changes: usize,
}

pub fn analyze(simulation: &Simulation) -> Trip {
    let samples = &simulation.samples;
    let goal = simulation.config().goal;
    let distance_to_goal = |pose: RobotPose| (goal.x - pose.x).hypot(goal.y - pose.y);
    let arrival_s = match samples.iter().rposition(|s| distance_to_goal(s.measured) > ARRIVED_MM) {
        None => Some(0.0),
        Some(last) => samples.get(last + 1).map(|s| s.t),
    };
    let step =
        |pair: &[Sample]| (pair[1].pose.x - pair[0].pose.x).hypot(pair[1].pose.y - pair[0].pose.y);
    let lowest = |value: fn(&Sample) -> f32| samples.iter().map(value).fold(f32::MAX, f32::min);
    Trip {
        arrival_s,
        final_error_mm: samples.last().map_or(0.0, |s| distance_to_goal(s.pose)),
        travel_mm: samples.windows(2).map(step).sum(),
        clearance_mm: lowest(|s| s.clearance_mm),
        border_clearance_mm: lowest(|s| distance_to_border(s.pose)) - TABLE.robot_radius,
        top_speed: samples.iter().map(|s| s.vel.vx.hypot(s.vel.vy)).fold(0.0, f32::max),
        target_changes: samples.windows(2).filter(|pair| pair[0].target != pair[1].target).count(),
    }
}

fn distance_to_border(pose: RobotPose) -> f32 {
    (TABLE.half_width - pose.x.abs()).min(TABLE.half_length - pose.y.abs())
}

#[cfg(test)]
mod tests {
    use super::*;

    // Enough to cross the table
    const DRIVE_S: f64 = 8.0;
    // About 85 with the Brain's safety margin, 32 without
    const MIN_CLEARANCE_MM: f32 = 50.0;

    // The whole chain: path.cpp, the control law, the motors and the OTOS noise
    #[test]
    fn every_moat_is_reached_without_a_collision() {
        for stable in &BLUE_STABLES {
            for moat in &YELLOW_MOATS {
                let mut simulation = Simulation::new(config(stable.center(), moat.center()));
                simulation.advance(DRIVE_S);
                let trip = analyze(&simulation);
                let label = format!("{} to {}", stable.name, moat.name);
                println!(
                    "{label}: {:?} s, {:.0} mm, {:.0} mm from stones, {:.0} mm/s, {} targets",
                    trip.arrival_s,
                    trip.travel_mm,
                    trip.clearance_mm,
                    trip.top_speed,
                    trip.target_changes
                );
                assert!(trip.arrival_s.is_some_and(|t| t < ATTACK_S), "{label} is late");
                assert!(trip.clearance_mm > MIN_CLEARANCE_MM, "{label} grazes a stone");
                assert!(trip.border_clearance_mm > 0.0, "{label} hits the border");
            }
        }
    }
}
