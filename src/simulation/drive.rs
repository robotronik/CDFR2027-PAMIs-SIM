// How well a PAMI drove during a move

use super::history::Snapshot;
use super::robot::RobotState;
use crate::firmware::TABLE;
use std::iter::zip;

pub const ARRIVED_MM: f32 = 10.0;

pub struct Drive {
    // When it got to its goal for good, from the start of the move
    pub arrival_s: Option<f32>,
    pub travel_mm: f32,
    // Closest its edge came to an obstacle or a robot, then to the border: negative is a collision
    pub clearance_mm: f32,
    pub border_clearance_mm: f32,
    pub top_speed: f32,
    pub next_point_changes: usize,
}

impl Drive {
    // snapshots: at least one
    pub fn measure(snapshots: &[Snapshot], robot: usize) -> Self {
        let states: Vec<_> = snapshots.iter().map(|snapshot| &snapshot.robots[robot]).collect();
        let steps = || zip(&states, &states[1..]);
        Self {
            arrival_s: arrival_s(snapshots, robot),
            travel_mm: steps().map(|(before, after)| before.distance_to(after.pose)).sum(),
            clearance_mm: lowest(&states, |state| state.clearance_mm),
            border_clearance_mm: lowest(&states, border_clearance_mm),
            top_speed: states.iter().map(|state| state.speed()).fold(0.0, f32::max),
            next_point_changes: steps()
                .filter(|(before, after)| before.target != after.target)
                .count(),
        }
    }
}

fn lowest(states: &[&RobotState], value: impl Fn(&RobotState) -> f32) -> f32 {
    states.iter().map(|state| value(state)).fold(f32::INFINITY, f32::min)
}

fn border_clearance_mm(state: &RobotState) -> f32 {
    let to_side = TABLE.half_width - state.pose.x.abs();
    let to_end = TABLE.half_length - state.pose.y.abs();
    to_side.min(to_end) - TABLE.robot_radius
}

fn arrival_s(snapshots: &[Snapshot], robot: usize) -> Option<f32> {
    // The Brain's logic drops its goal at the end of the match
    let goal = snapshots.iter().rev().find_map(|snapshot| snapshot.robots[robot].goal)?;
    let is_away = |snapshot: &Snapshot| snapshot.robots[robot].distance_to(goal) > ARRIVED_MM;
    let arrival = snapshots.iter().rposition(is_away).map_or(0, |last_away| last_away + 1);
    snapshots.get(arrival).map(|snapshot| snapshot.time_s - snapshot.move_start_s)
}
