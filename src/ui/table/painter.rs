// Draws what is on the table

use super::camera::View;
use super::mouse::{Ghost, center_of, position};
use crate::firmware::{FULL_DUTY, Obstacle, RobotPose, Square, TABLE, WHEEL_ANGLES};
use crate::game::{BLUE_STABLES, PAMI_RADIUS, YELLOW_MOATS};
use crate::simulation::RobotState;
use crate::ui::scene::Scene;
use crate::ui::theme;
use eframe::egui::{
    Align2, Color32, FontId, Painter, Pos2, Shape, Stroke, StrokeKind, Vec2, pos2, vec2,
};
use std::f32::consts::FRAC_PI_2;
use std::ops::Deref;

// In screen points
pub const THIN_WIDTH: f32 = 1.5;
const LINE_WIDTH: f32 = 3.0;
const CASING_WIDTH: f32 = 5.0;
const OUTLINE_WIDTH: f32 = 2.0;
const HIGHLIGHT_WIDTH: f32 = 3.0;
const WHEEL_WIDTH: f32 = 5.0;
const DOT_RADIUS: f32 = 3.5;
const FIRST_DOT_RADIUS: f32 = 6.0;
const STONES_ROUNDING: f32 = 4.0;
const LABEL_SIZE: f32 = 12.0;

// In mm
const GOAL_CROSS: f32 = 20.0;
const GOAL_HEADING: f32 = 120.0;
const WHEEL_HALF_LENGTH: f32 = 30.0;
const FULL_DUTY_ARROW: f32 = 200.0;
const VELOCITY_ARROW_S: f32 = 0.3;

// A triangle at the front of the PAMI: angle, and distance in robot radius
const NOSE: [(f32, f32); 3] = [(0.0, 0.95), (35.0, 0.65), (-35.0, 0.65)];

// Points per mm under which the wheel arrows can't be told apart
const WHEEL_ARROWS_MIN_SCALE: f32 = 0.3;
const MAX_TRAIL_POINTS: usize = 600;

pub const GHOST_OPACITY: f32 = 0.5;
pub const DARK: Color32 = Color32::from_rgb(35, 35, 40);
const STONES_FILL: Color32 = Color32::from_rgb(200, 200, 200);

pub struct TablePainter {
    painter: Painter,
    pub view: View,
}

impl Deref for TablePainter {
    type Target = Painter;

    fn deref(&self) -> &Painter {
        &self.painter
    }
}

impl TablePainter {
    pub fn new(painter: Painter, view: View) -> Self {
        Self { painter, view }
    }

    pub fn faded(&self, opacity: f32) -> Self {
        let mut painter = self.painter.clone();
        painter.multiply_opacity(opacity);
        Self { painter, view: self.view }
    }

    pub fn ghost(&self, ghost: Ghost) {
        match ghost {
            Ghost::Robot(pose) => self.robot(pose, false),
            Ghost::Goal(goal) => self.goal(goal),
            Ghost::Obstacle(obstacle) => self.obstacle(&obstacle),
        }
    }

    pub fn zones(&self) {
        for zone in BLUE_STABLES.iter().chain(&YELLOW_MOATS) {
            let corners = zone.corners().map(|(x, y)| self.view.to_screen(pos2(x, y)));
            let outline = Stroke::new(OUTLINE_WIDTH, Color32::WHITE);
            self.add(Shape::closed_line(corners.to_vec(), outline));
        }
    }

    pub fn obstacle(&self, obstacle: &Obstacle) {
        if !obstacle.is_robot() {
            self.outlined_obstacle(obstacle, STONES_FILL, Stroke::new(OUTLINE_WIDTH, DARK));
            return;
        }
        self.outlined_obstacle(obstacle, theme::BAD, Stroke::new(OUTLINE_WIDTH, Color32::WHITE));
        let at = self.view.to_screen(center_of(obstacle));
        let label = if obstacle.radius > PAMI_RADIUS { "Robot" } else { "PAMI" };
        self.label(at, label, LABEL_SIZE, Color32::WHITE);
    }

    pub fn highlight(&self, obstacle: &Obstacle) {
        let outline = Stroke::new(HIGHLIGHT_WIDTH, theme::WARNING);
        self.outlined_obstacle(obstacle, Color32::TRANSPARENT, outline);
    }

    fn outlined_obstacle(&self, obstacle: &Obstacle, fill: Color32, outline: Stroke) {
        let center = center_of(obstacle);
        if obstacle.is_robot() {
            let radius = obstacle.radius * self.view.scale;
            self.circle(self.view.to_screen(center), radius, fill, outline);
        } else {
            let rect = self.view.rect(center, obstacle.half_width, obstacle.half_length);
            self.rect(rect, STONES_ROUNDING, fill, outline, StrokeKind::Inside);
        }
    }

    // From the start of the move to the time shown
    pub fn trail(&self, scene: &Scene, robot: usize) {
        let whole = scene.shown_move();
        let past = &whole[..whole.partition_point(|s| s.time_s <= scene.shown.time_s)];
        let step = past.len().div_ceil(MAX_TRAIL_POINTS).max(1);
        let snapshots = past.iter().step_by(step).chain([scene.shown]);
        let poses = snapshots.map(|snapshot| snapshot.robots[robot].pose);
        let points = poses.map(|pose| self.view.to_screen(position(pose))).collect();
        self.cased_line(points, theme::TRAIL);
    }

    pub fn path(&self, robot: &RobotState) {
        let Some(path) = &robot.path else {
            return;
        };
        let poses = [&robot.pose].into_iter().chain(path);
        let points: Vec<_> = poses.map(|&pose| self.view.to_screen(position(pose))).collect();
        self.cased_line(points.clone(), theme::PLAN);
        for (index, &point) in points.iter().enumerate().skip(1) {
            let radius = if index == 1 { FIRST_DOT_RADIUS } else { DOT_RADIUS };
            self.circle(point, radius, theme::PLAN, Stroke::new(THIN_WIDTH, Color32::WHITE));
        }
    }

    pub fn goal(&self, goal: RobotPose) {
        let center = position(goal);
        let at = self.view.to_screen(center);
        for (width, color) in [(CASING_WIDTH, Color32::WHITE), (LINE_WIDTH, theme::PLAN)] {
            self.circle_stroke(at, self.robot_radius(), Stroke::new(width, color));
        }
        let cross = GOAL_CROSS * self.view.scale;
        for arm in [vec2(cross, 0.0), vec2(0.0, cross)] {
            self.cased_line(vec![at - arm, at + arm], theme::PLAN);
        }
        let heading = self.view.to_screen(center + Vec2::angled(goal.theta) * GOAL_HEADING);
        self.cased_line(vec![at, heading], theme::PLAN);
    }

    pub fn robot(&self, pose: RobotPose, is_touching: bool) {
        let center = position(pose);
        let outline = if is_touching { theme::BAD } else { Color32::WHITE };
        let outline = Stroke::new(OUTLINE_WIDTH, outline);
        self.circle(self.view.to_screen(center), self.robot_radius(), DARK, outline);
        for (wheel, rolling) in wheels(pose) {
            let half = rolling * WHEEL_HALF_LENGTH;
            let ends = [wheel - half, wheel + half].map(|end| self.view.to_screen(end));
            self.line_segment(ends, Stroke::new(WHEEL_WIDTH, DARK));
        }
        let nose = NOSE.map(|(degrees, distance)| {
            let direction = Vec2::angled(pose.theta + degrees.to_radians());
            self.view.to_screen(center + direction * distance * TABLE.robot_radius)
        });
        self.add(Shape::convex_polygon(nose.to_vec(), Color32::WHITE, Stroke::NONE));
    }

    pub fn robot_number(&self, robot: &RobotState, is_selected: bool) {
        let at = self.view.to_screen(position(robot.pose));
        self.label(at, &robot.id.to_string(), self.robot_radius(), Color32::WHITE);
        if is_selected {
            let ring = Stroke::new(HIGHLIGHT_WIDTH, theme::WARNING);
            self.circle_stroke(at, self.robot_radius() + HIGHLIGHT_WIDTH, ring);
        }
    }

    // Only an outline: it isn't part of the simulated world
    pub fn real_pami(&self, id: u8, pose: RobotPose) {
        let center = position(pose);
        let at = self.view.to_screen(center);
        let nose = center + Vec2::angled(pose.theta) * TABLE.robot_radius;
        for (width, color) in [(CASING_WIDTH, Color32::WHITE), (LINE_WIDTH, theme::GOOD)] {
            let stroke = Stroke::new(width, color);
            self.circle_stroke(at, self.robot_radius(), stroke);
            self.line_segment([at, self.view.to_screen(nose)], stroke);
        }
        self.label(at, &id.to_string(), self.robot_radius(), DARK);
    }

    // Where it knows there is something, and what it takes for an opposing PAMI
    pub fn seen(&self, robot: &RobotState) {
        self.squares(&robot.seen, theme::WARNING);
        self.squares(&robot.opponents, theme::OPPONENT);
    }

    fn squares(&self, squares: &[Square], color: Color32) {
        for square in squares {
            let half = square.length / 2.0;
            let rect = self.view.rect(pos2(square.center.x, square.center.y), half, half);
            let outline = Stroke::new(OUTLINE_WIDTH, color);
            self.rect_stroke(rect, 0.0, outline, StrokeKind::Middle);
        }
    }

    // Its velocity, and what each wheel is asked
    pub fn arrows(&self, robot: &RobotState) {
        let center = position(robot.pose);
        let ahead = vec2(robot.velocity.vx, robot.velocity.vy) * VELOCITY_ARROW_S;
        self.arrow_between(center, center + ahead, theme::TRAIL);
        if self.view.scale < WHEEL_ARROWS_MIN_SCALE {
            return;
        }
        let colors = theme::series(self.ctx());
        for (index, (wheel, rolling)) in wheels(robot.pose).into_iter().enumerate() {
            let duty = f32::from(robot.commands[index]) / f32::from(FULL_DUTY);
            self.arrow_between(wheel, wheel + rolling * duty * FULL_DUTY_ARROW, colors[index]);
        }
    }

    fn robot_radius(&self) -> f32 {
        TABLE.robot_radius * self.view.scale
    }

    fn arrow_between(&self, from: Pos2, to: Pos2, color: Color32) {
        let origin = self.view.to_screen(from);
        self.arrow(origin, self.view.to_screen(to) - origin, Stroke::new(OUTLINE_WIDTH, color));
    }

    fn label(&self, at: Pos2, text: &str, size: f32, color: Color32) {
        self.text(at, Align2::CENTER_CENTER, text, FontId::proportional(size), color);
    }

    // With a white edge, to stand out on every colour of the artwork
    fn cased_line(&self, points: Vec<Pos2>, color: Color32) {
        self.line(points.clone(), Stroke::new(CASING_WIDTH, Color32::WHITE));
        self.line(points, Stroke::new(LINE_WIDTH, color));
    }
}

// Where each wheel is, and which way it rolls
fn wheels(pose: RobotPose) -> [(Pos2, Vec2); 3] {
    WHEEL_ANGLES.map(|wheel_angle| {
        let angle = wheel_angle + pose.theta;
        let wheel = position(pose) + Vec2::angled(angle) * TABLE.robot_radius;
        (wheel, Vec2::angled(angle + FRAC_PI_2))
    })
}
