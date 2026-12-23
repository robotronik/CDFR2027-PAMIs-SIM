// What the window shows: one moment of the world, and the PAMI looked at

use super::theme;
use crate::simulation::{ARRIVED_MM, RobotState, Snapshot, World};
use eframe::egui::Color32;

pub struct Scene<'a> {
    pub world: &'a World,
    pub shown: &'a Snapshot,
    pub selected: usize,
}

impl<'a> Scene<'a> {
    pub fn robot(&self) -> &'a RobotState {
        &self.shown.robots[self.selected]
    }

    pub fn shown_move(&self) -> &'a [Snapshot] {
        self.world.history().move_of(self.shown)
    }
}

pub struct Status {
    pub icon: &'static str,
    pub text: &'static str,
    pub color: Color32,
}

impl Status {
    pub fn of(robot: &RobotState) -> Self {
        let has_no_path = robot.trajectory.as_ref().is_some_and(|path| path.points.is_empty());
        let (icon, text, color) = if !robot.is_in_play() {
            ("block", "removed", theme::BAD)
        } else if robot.clearance_mm < 0.0 {
            ("error", "touching", theme::BAD)
        } else if robot.is_emergency_stop {
            ("front_hand", "blocked", theme::WARNING)
        } else if robot.goal.is_none() {
            ("hourglass_empty", "no target", theme::NEUTRAL)
        } else if has_no_path {
            ("wrong_location", "no path", theme::BAD)
        } else if robot.goal.is_some_and(|goal| robot.distance_to(goal) < ARRIVED_MM) {
            ("check_circle", "arrived", theme::GOOD)
        } else {
            ("near_me", "driving", theme::WARNING)
        };
        Self { icon, text, color }
    }
}
