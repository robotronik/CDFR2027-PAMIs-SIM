// The table seen from above, and everything the mouse does on it

use super::theme;
use crate::brain::{Obstacle, TABLE};
use crate::firmware::control_law::{FULL_DUTY, WHEEL_ANGLES};
use crate::firmware::robot_state::RobotPose;
use crate::simulation::{Plan, Sample, Simulation};
use crate::table::{BLUE_STABLES, MAIN_ROBOT_RADIUS, PAMI_RADIUS, YELLOW_MOATS};
use eframe::egui::{
    self, Align2, Color32, ColorImage, CursorIcon, FontId, Key, Painter, PointerButton, Pos2, Rect,
    Response, Sense, Shape, Stroke, StrokeKind, TextureFilter, TextureHandle, TextureOptions, Ui,
    Vec2, pos2, vec2,
};
use std::f32::consts::FRAC_PI_2;

const ARTWORK: &[u8] = include_bytes!("../../assets/table_2027.png");

const MAX_ZOOM: f32 = 8.0;
// Points per mm, when the panel leaves no room for the table
const MIN_SCALE: f32 = 0.001;
const ZOOM_PER_SCROLL_POINT: f32 = 0.002;

// In screen points
const MIN_GRAB_RADIUS: f32 = 14.0;
const MIN_ROBOT_DRAG: f32 = 4.0;
const AIM_START: f32 = 12.0;
const LINE_WIDTH: f32 = 3.0;
const CASING_WIDTH: f32 = 5.0;
const THIN_WIDTH: f32 = 1.5;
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

// Points per mm under which the wheel arrows can't be told apart
const WHEEL_ARROWS_MIN_SCALE: f32 = 0.3;
const MAX_TRAIL_POINTS: usize = 600;

const BLOCKED_ALPHA: f32 = 0.45;
const ALPHA_PER_COST: f32 = 0.1;
const MAX_COSTLY_ALPHA: f32 = 0.25;
const GHOST_OPACITY: f32 = 0.5;

const STONES_FILL: Color32 = Color32::from_rgb(200, 200, 200);
const DARK: Color32 = Color32::from_rgb(35, 35, 40);

// What the next click on an empty spot does
#[derive(Clone, Copy, Default, PartialEq)]
pub enum Tool {
    #[default]
    Drive,
    Stones,
    Pami,
    MainRobot,
}

// What is drawn on the table
pub struct Layers {
    pub grid: bool,
    pub path: bool,
    pub trail: bool,
    pub zones: bool,
    // Wheel commands and velocity
    pub arrows: bool,
}

impl Default for Layers {
    fn default() -> Self {
        Self { grid: true, path: true, trail: true, zones: false, arrows: true }
    }
}

// What the mouse asked for
pub enum Request {
    SetGoal(RobotPose),
    PlaceRobot(RobotPose),
    SetObstacles(Vec<Obstacle>),
}

#[derive(Default)]
pub struct TableView {
    pub tool: Tool,
    pub layers: Layers,
    camera: Camera,
    drag: Option<Drag>,
    // An obstacle moves while it is dragged: what Escape goes back to
    obstacles_before_drag: Vec<Obstacle>,
    is_new_pile_turned: bool,
    artwork: Option<TextureHandle>,
    // With the costs it was made from
    grid: Option<(Vec<u8>, TextureHandle)>,
}

// Table points are (x, y) in mm. Screen right is table y, screen down is table x
#[derive(Clone, Copy)]
struct View {
    center: Pos2,
    scale: f32,
}

impl View {
    fn to_screen(self, table: Pos2) -> Pos2 {
        self.center + vec2(table.y, table.x) * self.scale
    }

    fn to_table(self, screen: Pos2) -> Pos2 {
        let offset = (screen - self.center) / self.scale;
        pos2(offset.y, offset.x)
    }

    fn rect(self, center: Pos2, half_x: f32, half_y: f32) -> Rect {
        Rect::from_center_size(self.to_screen(center), 2.0 * vec2(half_y, half_x) * self.scale)
    }

    fn table_rect(self) -> Rect {
        self.rect(Pos2::ZERO, TABLE.half_width, TABLE.half_length)
    }
}

struct Camera {
    zoom: f32,
    // In screen points
    pan: Vec2,
}

impl Default for Camera {
    fn default() -> Self {
        Self { zoom: 1.0, pan: Vec2::ZERO }
    }
}

impl Camera {
    // The table fits in area at zoom 1
    fn view(&self, area: Rect) -> View {
        let fit = fit_scale(area);
        View { center: area.center() + self.pan, scale: fit * self.zoom }
    }

    // Keeps what is under the pointer where it is
    fn zoom_around(&mut self, area: Rect, pointer: Pos2, factor: f32) {
        let zoom = (self.zoom * factor).clamp(1.0, MAX_ZOOM);
        let center = area.center() + self.pan;
        self.pan = pointer + (center - pointer) * (zoom / self.zoom) - area.center();
        self.zoom = zoom;
        self.limit_pan(area);
    }

    // The table always covers what it covered at zoom 1
    fn limit_pan(&mut self, area: Rect) {
        let half = vec2(TABLE.half_length, TABLE.half_width) * fit_scale(area);
        let limit = half * (self.zoom - 1.0);
        self.pan = self.pan.clamp(-limit, limit);
    }
}

fn fit_scale(area: Rect) -> f32 {
    let along_y = area.width() / (2.0 * TABLE.half_length);
    let along_x = area.height() / (2.0 * TABLE.half_width);
    along_y.min(along_x).max(MIN_SCALE)
}

#[derive(Clone, Copy)]
enum Drag {
    // grab: from the pointer to the dragged centre, in mm. pressed: on screen
    Robot { grab: Vec2, pressed: Pos2 },
    Obstacle { index: usize, grab: Vec2 },
    Goal { at: Pos2, pressed: Pos2 },
}

#[derive(Debug, PartialEq)]
enum Target {
    Robot,
    Obstacle(usize),
}

impl TableView {
    // area: free of the floating cards and toolbars. shown and plan: at the time to draw
    pub fn show(
        &mut self, ui: &mut Ui, area: Rect, simulation: &Simulation, shown: &Sample,
        plan: Option<&Plan>,
    ) -> Option<Request> {
        let rect = ui.available_rect_before_wrap();
        let response = ui.allocate_rect(rect, Sense::click_and_drag());
        self.move_camera(ui, &response, area);
        let view = self.camera.view(area);
        let request = self.handle_input(ui, &response, view, simulation, shown);
        self.set_cursor(ui, &response, view, simulation, shown);
        let painter = ui.painter().with_clip_rect(rect);
        self.draw(&painter, &response, view, simulation, shown, plan);
        if request.is_some() {
            ui.ctx().request_repaint();
        }
        request
    }

    fn move_camera(&mut self, ui: &Ui, response: &Response, area: Rect) {
        if response.dragged_by(PointerButton::Middle) {
            self.camera.pan += response.drag_delta();
        }
        if let Some(pointer) = response.hover_pos() {
            let (scroll, pinch) = ui.input(|i| (i.smooth_scroll_delta().y, i.zoom_delta()));
            let factor = (scroll * ZOOM_PER_SCROLL_POINT).exp() * pinch;
            self.camera.zoom_around(area, pointer, factor);
        }
        self.camera.limit_pan(area);
    }

    fn handle_input(
        &mut self, ui: &Ui, response: &Response, view: View, simulation: &Simulation,
        shown: &Sample,
    ) -> Option<Request> {
        let obstacles = &simulation.config().obstacles;
        let (pointer, is_pressed, is_down, is_escaping, is_turning) = ui.input(|i| {
            (
                i.pointer.interact_pos(),
                i.pointer.primary_pressed(),
                i.pointer.primary_down(),
                i.key_pressed(Key::Escape),
                i.key_pressed(Key::R),
            )
        });
        if is_escaping {
            self.tool = Tool::Drive;
            if let Some(Drag::Obstacle { .. }) = self.drag.take() {
                return Some(Request::SetObstacles(self.obstacles_before_drag.clone()));
            }
        }
        let pointer = pointer?;
        let at = view.to_table(pointer);
        if response.secondary_clicked()
            && let Some(index) = obstacle_at(at, obstacles)
        {
            self.drag = None;
            let mut obstacles = obstacles.clone();
            obstacles.remove(index);
            return Some(Request::SetObstacles(obstacles));
        }
        if is_turning && !ui.ctx().egui_wants_keyboard_input() {
            let hovered = response.hover_pos().and_then(|_| obstacle_at(at, obstacles));
            if let Some(request) = self.turn_pile(hovered, obstacles) {
                return Some(request);
            }
        }
        if is_pressed
            && response.hovered()
            && let Some(request) = self.press(pointer, view, obstacles, shown.pose)
        {
            return Some(request);
        }
        self.follow_drag(pointer, is_down, view, simulation, shown)
    }

    // Starts a drag. Only adding an obstacle asks for something at once
    fn press(
        &mut self, pointer: Pos2, view: View, obstacles: &[Obstacle], robot: RobotPose,
    ) -> Option<Request> {
        self.obstacles_before_drag = obstacles.to_vec();
        let at = view.to_table(pointer);
        match picked(at, robot, obstacles, view.scale) {
            Some(Target::Robot) => {
                self.drag = Some(Drag::Robot { grab: position(robot) - at, pressed: pointer });
            }
            Some(Target::Obstacle(index)) => {
                let grab = center_of(&obstacles[index]) - at;
                self.drag = Some(Drag::Obstacle { index, grab });
            }
            None if !view.table_rect().contains(pointer) => {}
            None => match self.new_obstacle(at) {
                Some(added) => {
                    let grab = Vec2::ZERO;
                    self.drag = Some(Drag::Obstacle { index: obstacles.len(), grab });
                    let mut obstacles = obstacles.to_vec();
                    obstacles.push(added);
                    return Some(Request::SetObstacles(obstacles));
                }
                None => self.drag = Some(Drag::Goal { at, pressed: pointer }),
            },
        }
        None
    }

    fn follow_drag(
        &mut self, pointer: Pos2, is_down: bool, view: View, simulation: &Simulation,
        shown: &Sample,
    ) -> Option<Request> {
        let drag = self.drag?;
        if !is_down {
            self.drag = None;
        }
        match drag {
            Drag::Robot { grab, pressed } => {
                let is_moved = pointer.distance(pressed) > MIN_ROBOT_DRAG;
                let at = inside_table(view.to_table(pointer) + grab);
                (!is_down && is_moved).then(|| Request::PlaceRobot(pose_at(at, shown.pose.theta)))
            }
            Drag::Goal { at, pressed } => {
                let theta = simulation.config().goal.theta;
                let goal = aimed_goal(at, pressed, pointer, view, theta);
                (!is_down).then_some(Request::SetGoal(goal))
            }
            Drag::Obstacle { index, grab } => {
                let mut obstacles = simulation.config().obstacles.clone();
                let obstacle = obstacles.get_mut(index)?;
                let at = inside_table(view.to_table(pointer) + grab);
                if at == center_of(obstacle) {
                    return None;
                }
                (obstacle.x, obstacle.y) = (at.x, at.y);
                Some(Request::SetObstacles(obstacles))
            }
        }
    }

    // The pile dragged or under the pointer. Without one, the piles the stones tool will add
    fn turn_pile(&mut self, hovered: Option<usize>, obstacles: &[Obstacle]) -> Option<Request> {
        let dragged = match self.drag {
            Some(Drag::Obstacle { index, .. }) => Some(index),
            _ => None,
        };
        let pile = dragged.or(hovered).filter(|&i| obstacles.get(i).is_some_and(is_pile));
        let Some(index) = pile else {
            self.is_new_pile_turned = !self.is_new_pile_turned;
            return None;
        };
        let mut obstacles = obstacles.to_vec();
        obstacles[index].turn();
        Some(Request::SetObstacles(obstacles))
    }

    // What the tool adds there. None: the tool drives
    fn new_obstacle(&self, at: Pos2) -> Option<Obstacle> {
        match self.tool {
            Tool::Drive => None,
            Tool::Stones => {
                let mut pile = Obstacle::stones(at.x, at.y);
                if self.is_new_pile_turned {
                    pile.turn();
                }
                Some(pile)
            }
            Tool::Pami => Some(Obstacle::robot(at.x, at.y, PAMI_RADIUS)),
            Tool::MainRobot => Some(Obstacle::robot(at.x, at.y, MAIN_ROBOT_RADIUS)),
        }
    }

    fn set_cursor(
        &self, ui: &Ui, response: &Response, view: View, simulation: &Simulation, shown: &Sample,
    ) {
        let icon = match (self.drag, response.hover_pos()) {
            (Some(Drag::Robot { .. } | Drag::Obstacle { .. }), _) => CursorIcon::Grabbing,
            (_, Some(pointer)) => {
                let at = view.to_table(pointer);
                let obstacles = &simulation.config().obstacles;
                if picked(at, shown.pose, obstacles, view.scale).is_some() {
                    CursorIcon::Grab
                } else if view.table_rect().contains(pointer) {
                    CursorIcon::Crosshair
                } else {
                    return;
                }
            }
            _ => return,
        };
        ui.ctx().set_cursor_icon(icon);
    }

    fn draw(
        &mut self, painter: &Painter, response: &Response, view: View, simulation: &Simulation,
        shown: &Sample, plan: Option<&Plan>,
    ) {
        self.draw_artwork(painter, view);
        if self.layers.zones {
            draw_zones(painter, view);
        }
        if self.layers.grid {
            self.draw_grid(painter, view, simulation.grid());
        }
        self.draw_obstacles(painter, response, view, &simulation.config().obstacles);
        if self.layers.trail {
            draw_trail(painter, view, &simulation.samples, shown);
        }
        if self.layers.path {
            draw_path(painter, view, shown, plan);
        }
        draw_goal(painter, view, simulation.config().goal, 1.0);
        draw_robot(painter, view, shown.pose, shown.clearance_mm < 0.0, 1.0);
        if self.layers.arrows {
            draw_arrows(painter, view, shown);
        }
        self.draw_ghost(painter, response, view, simulation, shown);
    }

    fn draw_artwork(&mut self, painter: &Painter, view: View) {
        let artwork = self.artwork.get_or_insert_with(|| load_artwork(painter.ctx()));
        let uv = Rect::from_min_max(Pos2::ZERO, pos2(1.0, 1.0));
        painter.image(artwork.id(), view.table_rect(), uv, Color32::WHITE);
        let outline = Stroke::new(THIN_WIDTH, DARK);
        painter.rect_stroke(view.table_rect(), 0.0, outline, StrokeKind::Outside);
    }

    fn draw_grid(&mut self, painter: &Painter, view: View, costs: &[u8]) {
        if self.grid.as_ref().is_none_or(|(drawn, _)| drawn != costs) {
            let pixels = costs.iter().map(|&cost| cost_color(cost)).collect();
            let image = ColorImage::new([TABLE.columns, TABLE.lines], pixels);
            let texture = painter.ctx().load_texture("grid", image, TextureOptions::NEAREST);
            self.grid = Some((costs.to_vec(), texture));
        }
        if let Some((_, texture)) = &self.grid {
            let uv = Rect::from_min_max(Pos2::ZERO, pos2(1.0, 1.0));
            painter.image(texture.id(), view.table_rect(), uv, Color32::WHITE);
        }
    }

    fn draw_obstacles(
        &self, painter: &Painter, response: &Response, view: View, obstacles: &[Obstacle],
    ) {
        let highlighted = match self.drag {
            Some(Drag::Obstacle { index, .. }) => Some(index),
            _ => response.hover_pos().and_then(|p| obstacle_at(view.to_table(p), obstacles)),
        };
        for (index, obstacle) in obstacles.iter().enumerate() {
            draw_obstacle(painter, view, obstacle, highlighted == Some(index), 1.0);
        }
    }

    // What releasing or clicking would do
    fn draw_ghost(
        &self, painter: &Painter, response: &Response, view: View, simulation: &Simulation,
        shown: &Sample,
    ) {
        let Some(pointer) = painter.ctx().input(|i| i.pointer.interact_pos()) else {
            return;
        };
        match self.drag {
            Some(Drag::Robot { grab, .. }) => {
                let at = inside_table(view.to_table(pointer) + grab);
                let pose = pose_at(at, shown.pose.theta);
                draw_robot(painter, view, pose, false, GHOST_OPACITY);
            }
            Some(Drag::Goal { at, pressed }) => {
                let theta = simulation.config().goal.theta;
                let goal = aimed_goal(at, pressed, pointer, view, theta);
                draw_goal(painter, view, goal, GHOST_OPACITY);
            }
            Some(Drag::Obstacle { .. }) => {}
            None => {
                let Some(pointer) = response.hover_pos() else {
                    return;
                };
                let at = view.to_table(pointer);
                let obstacles = &simulation.config().obstacles;
                if picked(at, shown.pose, obstacles, view.scale).is_none()
                    && view.table_rect().contains(pointer)
                    && let Some(added) = self.new_obstacle(at)
                {
                    draw_obstacle(painter, view, &added, false, GHOST_OPACITY);
                }
            }
        }
    }
}

// The robot first, then the obstacle drawn on top
fn picked(at: Pos2, robot: RobotPose, obstacles: &[Obstacle], scale: f32) -> Option<Target> {
    let grab_radius = TABLE.robot_radius.max(MIN_GRAB_RADIUS / scale);
    if at.distance(position(robot)) <= grab_radius {
        Some(Target::Robot)
    } else {
        obstacle_at(at, obstacles).map(Target::Obstacle)
    }
}

fn obstacle_at(at: Pos2, obstacles: &[Obstacle]) -> Option<usize> {
    obstacles.iter().rposition(|obstacle| obstacle.distance(pose_at(at, 0.0)) <= 0.0)
}

// The heading stays theta until the pointer is far enough to aim
fn aimed_goal(at: Pos2, pressed: Pos2, pointer: Pos2, view: View, theta: f32) -> RobotPose {
    let is_aiming = pointer.distance(pressed) > AIM_START;
    let aim = view.to_table(pointer) - at;
    pose_at(at, if is_aiming { aim.y.atan2(aim.x) } else { theta })
}

fn position(pose: RobotPose) -> Pos2 {
    pos2(pose.x, pose.y)
}

fn pose_at(at: Pos2, theta: f32) -> RobotPose {
    RobotPose { x: at.x, y: at.y, theta }
}

fn center_of(obstacle: &Obstacle) -> Pos2 {
    pos2(obstacle.x, obstacle.y)
}

fn is_pile(obstacle: &Obstacle) -> bool {
    obstacle.radius == 0.0
}

fn inside_table(at: Pos2) -> Pos2 {
    let half = vec2(TABLE.half_width, TABLE.half_length);
    at.clamp(Pos2::ZERO - half, Pos2::ZERO + half)
}

fn load_artwork(ctx: &egui::Context) -> TextureHandle {
    let image = image::load_from_memory(ARTWORK).expect("the table artwork is a PNG").to_rgb8();
    let size = [image.width() as usize, image.height() as usize];
    let options = TextureOptions::LINEAR.with_mipmap_mode(Some(TextureFilter::Linear));
    ctx.load_texture("table", ColorImage::from_rgb(size, &image), options)
}

fn cost_color(cost: u8) -> Color32 {
    let alpha = match cost {
        0 => return Color32::TRANSPARENT,
        cost if cost == TABLE.blocked => BLOCKED_ALPHA,
        cost => (f32::from(cost) * ALPHA_PER_COST).min(MAX_COSTLY_ALPHA),
    };
    theme::BAD.gamma_multiply(alpha)
}

// With a white edge, to stand out on every colour of the artwork
fn cased_line(painter: &Painter, points: Vec<Pos2>, color: Color32, opacity: f32) {
    let casing = Color32::WHITE.gamma_multiply(opacity);
    painter.line(points.clone(), Stroke::new(CASING_WIDTH, casing));
    painter.line(points, Stroke::new(LINE_WIDTH, color.gamma_multiply(opacity)));
}

fn draw_zones(painter: &Painter, view: View) {
    for zone in BLUE_STABLES.iter().chain(&YELLOW_MOATS) {
        let corners = zone.corners().map(|[x, y]| view.to_screen(pos2(x as f32, y as f32)));
        let outline = Stroke::new(OUTLINE_WIDTH, Color32::WHITE);
        painter.add(Shape::closed_line(corners.to_vec(), outline));
    }
}

fn draw_obstacle(
    painter: &Painter, view: View, obstacle: &Obstacle, is_highlighted: bool, opacity: f32,
) {
    let outline = |color: Color32| {
        if is_highlighted {
            Stroke::new(HIGHLIGHT_WIDTH, theme::WARNING)
        } else {
            Stroke::new(OUTLINE_WIDTH, color.gamma_multiply(opacity))
        }
    };
    let center = center_of(obstacle);
    if is_pile(obstacle) {
        let rect = view.rect(center, obstacle.half_width, obstacle.half_length);
        let fill = STONES_FILL.gamma_multiply(opacity);
        painter.rect(rect, STONES_ROUNDING, fill, outline(DARK), StrokeKind::Inside);
    } else {
        let at = view.to_screen(center);
        let fill = theme::BAD.gamma_multiply(opacity);
        painter.circle(at, obstacle.radius * view.scale, fill, outline(Color32::WHITE));
        let label = if obstacle.radius > PAMI_RADIUS { "Robot" } else { "PAMI" };
        let color = Color32::WHITE.gamma_multiply(opacity);
        let font = FontId::proportional(LABEL_SIZE);
        painter.text(at, Align2::CENTER_CENTER, label, font, color);
    }
}

fn draw_trail(painter: &Painter, view: View, samples: &[Sample], shown: &Sample) {
    let past = &samples[..samples.partition_point(|s| s.t <= shown.t)];
    let step = past.len().div_ceil(MAX_TRAIL_POINTS).max(1);
    let poses = past.iter().step_by(step).map(|s| s.pose).chain([shown.pose]);
    let points = poses.map(|pose| view.to_screen(position(pose))).collect();
    cased_line(painter, points, theme::TRAIL, 1.0);
}

fn draw_path(painter: &Painter, view: View, shown: &Sample, plan: Option<&Plan>) {
    let targets = plan.map_or(std::slice::from_ref(&shown.target), |plan| &plan.points);
    let poses = std::iter::once(&shown.pose).chain(targets);
    let points: Vec<Pos2> = poses.map(|&pose| view.to_screen(position(pose))).collect();
    cased_line(painter, points.clone(), theme::PLAN, 1.0);
    for (index, &point) in points.iter().enumerate().skip(1) {
        let radius = if index == 1 { FIRST_DOT_RADIUS } else { DOT_RADIUS };
        painter.circle(point, radius, theme::PLAN, Stroke::new(THIN_WIDTH, Color32::WHITE));
    }
}

fn draw_goal(painter: &Painter, view: View, goal: RobotPose, opacity: f32) {
    let center = position(goal);
    let at = view.to_screen(center);
    let radius = TABLE.robot_radius * view.scale;
    for (width, color) in [(CASING_WIDTH, Color32::WHITE), (LINE_WIDTH, theme::PLAN)] {
        painter.circle_stroke(at, radius, Stroke::new(width, color.gamma_multiply(opacity)));
    }
    let cross = GOAL_CROSS * view.scale;
    for arm in [vec2(cross, 0.0), vec2(0.0, cross)] {
        cased_line(painter, vec![at - arm, at + arm], theme::PLAN, opacity);
    }
    let heading = view.to_screen(center + Vec2::angled(goal.theta) * GOAL_HEADING);
    cased_line(painter, vec![at, heading], theme::PLAN, opacity);
}

fn draw_robot(painter: &Painter, view: View, pose: RobotPose, is_touching: bool, opacity: f32) {
    let center = position(pose);
    let radius = TABLE.robot_radius;
    let outline = if is_touching { theme::BAD } else { Color32::WHITE };
    painter.circle(
        view.to_screen(center),
        radius * view.scale,
        DARK.gamma_multiply(opacity),
        Stroke::new(OUTLINE_WIDTH, outline.gamma_multiply(opacity)),
    );
    // A nose pointing forward
    let corner = |degrees: f32, distance: f32| {
        let angle = pose.theta + degrees.to_radians();
        view.to_screen(center + Vec2::angled(angle) * distance * radius)
    };
    let nose = vec![corner(0.0, 0.9), corner(140.0, 0.5), corner(-140.0, 0.5)];
    let fill = Color32::WHITE.gamma_multiply(opacity);
    painter.add(Shape::convex_polygon(nose, fill, Stroke::NONE));
    for wheel_angle in WHEEL_ANGLES {
        let angle = wheel_angle + pose.theta;
        let wheel = center + Vec2::angled(angle) * radius;
        let half = Vec2::angled(angle + FRAC_PI_2) * WHEEL_HALF_LENGTH;
        let ends = [view.to_screen(wheel - half), view.to_screen(wheel + half)];
        painter.line_segment(ends, Stroke::new(WHEEL_WIDTH, DARK.gamma_multiply(opacity)));
    }
}

fn draw_arrows(painter: &Painter, view: View, shown: &Sample) {
    let center = position(shown.pose);
    let arrow = |from: Pos2, to: Pos2, color: Color32| {
        let origin = view.to_screen(from);
        painter.arrow(origin, view.to_screen(to) - origin, Stroke::new(OUTLINE_WIDTH, color));
    };
    let ahead = vec2(shown.vel.vx, shown.vel.vy) * VELOCITY_ARROW_S;
    arrow(center, center + ahead, theme::TRAIL);
    if view.scale < WHEEL_ARROWS_MIN_SCALE {
        return;
    }
    let colors = theme::series(painter.ctx());
    for ((wheel_angle, command), color) in WHEEL_ANGLES.iter().zip(shown.commands).zip(colors) {
        let angle = wheel_angle + shown.pose.theta;
        let wheel = center + Vec2::angled(angle) * TABLE.robot_radius;
        let duty = f32::from(command) / f32::from(FULL_DUTY);
        let push = Vec2::angled(angle + FRAC_PI_2) * duty * FULL_DUTY_ARROW;
        arrow(wheel, wheel + push, color);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::table::{self, BLUE_STABLES, YELLOW_MOATS};
    use eframe::egui::{Event, Modifiers, RawInput};

    const VIEW: View = View { center: pos2(600.0, 400.0), scale: 0.3 };

    #[test]
    fn screen_and_table_points_round_trip() {
        let at = pos2(-300.0, 1200.0);
        assert!(VIEW.to_table(VIEW.to_screen(at)).distance(at) < 0.01);
    }

    #[test]
    fn the_blue_side_is_on_the_right() {
        assert!(VIEW.to_screen(pos2(0.0, 1000.0)).x > VIEW.center.x);
    }

    #[test]
    fn the_robot_is_picked_before_an_obstacle_under_it() {
        let obstacles = [Obstacle::stones(0.0, 0.0)];
        let robot = RobotPose::default();
        assert_eq!(picked(Pos2::ZERO, robot, &obstacles, 0.3), Some(Target::Robot));
        let beside = pos2(0.0, 120.0);
        assert_eq!(picked(beside, robot, &obstacles, 0.3), Some(Target::Obstacle(0)));
    }

    #[test]
    fn dragging_away_aims_the_heading() {
        let pressed = VIEW.to_screen(Pos2::ZERO);
        let near = VIEW.to_screen(pos2(0.0, 10.0));
        assert_eq!(aimed_goal(Pos2::ZERO, pressed, near, VIEW, 1.0).theta, 1.0);
        let far = VIEW.to_screen(pos2(0.0, 500.0));
        let theta = aimed_goal(Pos2::ZERO, pressed, far, VIEW, 1.0).theta;
        assert!((theta - FRAC_PI_2).abs() < 0.01, "{theta}");
    }

    // One headless frame of the whole view
    fn frame(
        ctx: &egui::Context, table_view: &mut TableView, simulation: &Simulation,
        events: Vec<Event>,
    ) -> (Option<Request>, View) {
        let input = RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, vec2(1200.0, 800.0))),
            // The artwork is bigger than the headless default
            max_texture_side: Some(8192),
            events,
            ..Default::default()
        };
        let mut result = None;
        let mut output = None;
        let mut full = ctx.run_ui(input, |ui| {
            let area = ui.available_rect_before_wrap();
            let shown = simulation.now();
            output = table_view.show(ui, area, simulation, &shown, None);
            result = Some(table_view.camera.view(area));
        });
        // Nothing uploads them here
        full.textures_delta.clear();
        (output, result.expect("the frame ran"))
    }

    fn button(at: Pos2, pressed: bool) -> Vec<Event> {
        let button = PointerButton::Primary;
        let modifiers = Modifiers::NONE;
        vec![Event::PointerMoved(at), Event::PointerButton { pos: at, button, pressed, modifiers }]
    }

    // Press on `from`, move to `to`, release: every request on the way
    fn drag(from: Pos2, to: Pos2, simulation: &Simulation) -> Vec<Request> {
        let ctx = egui::Context::default();
        let mut table_view = TableView::default();
        let (_, view) = frame(&ctx, &mut table_view, simulation, vec![]);
        let (from, to) = (view.to_screen(from), view.to_screen(to));
        let frames =
            [button(from, true), vec![Event::PointerMoved(to)], button(to, false)].into_iter();
        frames.filter_map(|events| frame(&ctx, &mut table_view, simulation, events).0).collect()
    }

    fn simulation() -> Simulation {
        Simulation::new(table::config(BLUE_STABLES[1].center(), YELLOW_MOATS[2].center()))
    }

    #[test]
    fn a_click_on_an_empty_spot_sends_the_goal() {
        let spot = pos2(100.0, 200.0);
        let requests = drag(spot, spot, &simulation());
        let [Request::SetGoal(goal)] = requests.as_slice() else {
            panic!("expected one goal");
        };
        assert!(position(*goal).distance(spot) < 2.0, "{goal:?}");
    }

    #[test]
    fn a_click_beside_the_table_does_nothing() {
        let spot = pos2(TABLE.half_width + 100.0, 0.0);
        assert!(drag(spot, spot, &simulation()).is_empty());
    }

    #[test]
    fn a_stone_pile_can_be_dragged() {
        let simulation = simulation();
        let from = center_of(&simulation.config().obstacles[0]);
        let to = inside_table(from + vec2(100.0, 100.0));
        let requests = drag(from, to, &simulation);
        let Some(Request::SetObstacles(obstacles)) = requests.first() else {
            panic!("expected the moved obstacles");
        };
        assert!(center_of(&obstacles[0]).distance(to) < 2.0);
    }

    #[test]
    fn escape_undoes_an_added_obstacle() {
        let mut simulation = simulation();
        let before = simulation.config().obstacles.clone();
        let ctx = egui::Context::default();
        let mut table_view = TableView { tool: Tool::Pami, ..Default::default() };
        let (_, view) = frame(&ctx, &mut table_view, &simulation, vec![]);
        let escape = Event::Key {
            key: Key::Escape,
            physical_key: None,
            pressed: true,
            repeat: false,
            modifiers: Modifiers::NONE,
        };
        let steps = [
            (button(view.to_screen(pos2(100.0, 200.0)), true), before.len() + 1),
            (vec![Event::PointerMoved(view.to_screen(pos2(100.0, 500.0)))], before.len() + 1),
            (vec![escape], before.len()),
        ];
        for (events, count) in steps {
            let Some(Request::SetObstacles(obstacles)) =
                frame(&ctx, &mut table_view, &simulation, events).0
            else {
                panic!("expected the obstacles");
            };
            assert_eq!(obstacles.len(), count);
            simulation.set_obstacles(obstacles);
        }
        assert!(simulation.config().obstacles == before);
    }

    #[test]
    fn no_room_for_the_table_is_fine() {
        let area = Rect::from_min_max(pos2(100.0, 100.0), pos2(60.0, 500.0));
        let mut camera = Camera::default();
        camera.zoom_around(area, area.center(), 2.0);
        assert!(camera.view(area).scale > 0.0);
    }
}
