// What the mouse does on the table. Everything here is in mm on the table, not on the screen

use crate::firmware::{Obstacle, RobotPose, TABLE};
use crate::game::{MAIN_ROBOT_RADIUS, PAMI_RADIUS};
use crate::simulation::{Command, Mode};
use crate::ui::scene::Scene;
use eframe::egui::{CursorIcon, Pos2, Vec2, pos2, vec2};

// In screen points
const MIN_GRAB_RADIUS: f32 = 14.0;
const MIN_ROBOT_DRAG: f32 = 4.0;
const AIM_START: f32 = 12.0;

// What a click on an empty spot does
#[derive(Clone, Copy, Default, PartialEq)]
pub enum Tool {
    #[default]
    Drive,
    Stones,
    Pami,
    MainRobot,
}

pub struct Pointer {
    pub at: Pos2,
    pub mm_per_point: f32,
    // False over a bar
    pub is_hovering: bool,
    pub is_pressed: bool,
    pub is_down: bool,
    pub is_right_clicked: bool,
}

// grab: from the pointer to the centre of what is dragged
enum Drag {
    Robot { index: usize, grab: Vec2, pressed: Pos2 },
    // It moves at once. before: what Escape goes back to
    Obstacle { index: usize, grab: Vec2, before: Vec<Obstacle> },
    Goal { at: Pos2 },
}

// What releasing or clicking would do
pub enum Ghost {
    Robot(RobotPose),
    Goal(RobotPose),
    Obstacle(Obstacle),
}

#[derive(Default)]
pub struct Mouse {
    drag: Option<Drag>,
    is_new_pile_turned: bool,
}

impl Mouse {
    pub fn cancel(&mut self) -> Option<Command> {
        match self.drag.take()? {
            Drag::Obstacle { before, .. } => Some(Command::SetObstacles(before)),
            Drag::Robot { .. } | Drag::Goal { .. } => None,
        }
    }

    // The pile dragged or under the pointer. Without one, the piles the stones tool will add
    pub fn turn_stones(&mut self, pointer: &Pointer, scene: &Scene) -> Option<Command> {
        let mut obstacles = scene.shown.obstacles.to_vec();
        let pile = self.highlighted(pointer, scene).filter(|&index| !obstacles[index].is_robot());
        let Some(index) = pile else {
            self.is_new_pile_turned = !self.is_new_pile_turned;
            return None;
        };
        obstacles[index].turn();
        Some(Command::SetObstacles(obstacles))
    }

    pub fn follow(&mut self, pointer: &Pointer, tool: Tool, scene: &Scene) -> Option<Command> {
        if pointer.is_right_clicked {
            self.drag = None;
            return remove_obstacle(pointer, scene);
        }
        if pointer.is_pressed && pointer.is_hovering {
            return self.press(pointer, tool, scene);
        }
        if pointer.is_down { self.move_drag(pointer, scene) } else { self.release(pointer, scene) }
    }

    // Starts a drag. Only adding an obstacle does something at once
    fn press(&mut self, pointer: &Pointer, tool: Tool, scene: &Scene) -> Option<Command> {
        let at = pointer.at;
        let before = scene.shown.obstacles.to_vec();
        if let Some(index) = robot_at(pointer, scene) {
            let grab = position(scene.shown.robots[index].pose) - at;
            self.drag = Some(Drag::Robot { index, grab, pressed: at });
        } else if let Some(index) = obstacle_at(at, &before) {
            let grab = center_of(&before[index]) - at;
            self.drag = Some(Drag::Obstacle { index, grab, before });
        } else if let Some(added) = self.new_obstacle(at, tool) {
            let obstacles = [&before[..], &[added]].concat();
            self.drag = Some(Drag::Obstacle { index: before.len(), grab: Vec2::ZERO, before });
            return Some(Command::SetObstacles(obstacles));
        } else if can_drive_to(at, scene) {
            self.drag = Some(Drag::Goal { at });
        }
        None
    }

    fn move_drag(&self, pointer: &Pointer, scene: &Scene) -> Option<Command> {
        let Some(Drag::Obstacle { index, grab, .. }) = &self.drag else {
            return None;
        };
        let mut obstacles = scene.shown.obstacles.to_vec();
        let obstacle = obstacles.get_mut(*index)?;
        let at = inside_table(pointer.at + *grab);
        if at == center_of(obstacle) {
            return None;
        }
        (obstacle.x, obstacle.y) = (at.x, at.y);
        Some(Command::SetObstacles(obstacles))
    }

    fn release(&mut self, pointer: &Pointer, scene: &Scene) -> Option<Command> {
        match self.drag.take()? {
            Drag::Goal { at } => Some(Command::SendGoal(aimed_goal(at, pointer, scene))),
            Drag::Robot { index, grab, pressed } => {
                let pose = dragged_pose(index, grab, pointer, scene)?;
                let min_distance = MIN_ROBOT_DRAG * pointer.mm_per_point;
                let is_dragged = pointer.at.distance(pressed) > min_distance;
                is_dragged.then_some(Command::PlaceRobot { robot: index, pose })
            }
            Drag::Obstacle { .. } => None,
        }
    }

    pub fn ghost(&self, pointer: &Pointer, tool: Tool, scene: &Scene) -> Option<Ghost> {
        match &self.drag {
            Some(Drag::Goal { at }) => Some(Ghost::Goal(aimed_goal(*at, pointer, scene))),
            Some(Drag::Robot { index, grab, .. }) => {
                dragged_pose(*index, *grab, pointer, scene).map(Ghost::Robot)
            }
            Some(Drag::Obstacle { .. }) => None,
            None => {
                let is_free = pointer.is_hovering && !is_on_something(pointer, scene);
                let added = is_free.then(|| self.new_obstacle(pointer.at, tool)).flatten();
                added.map(Ghost::Obstacle)
            }
        }
    }

    // The obstacle dragged or under the pointer
    pub fn highlighted(&self, pointer: &Pointer, scene: &Scene) -> Option<usize> {
        let obstacles = &scene.shown.obstacles;
        let index = match &self.drag {
            Some(Drag::Obstacle { index, .. }) => Some(*index),
            _ if pointer.is_hovering => obstacle_at(pointer.at, obstacles),
            _ => None,
        };
        index.filter(|&index| index < obstacles.len())
    }

    pub fn cursor(&self, pointer: &Pointer, tool: Tool, scene: &Scene) -> Option<CursorIcon> {
        if let Some(Drag::Robot { .. } | Drag::Obstacle { .. }) = self.drag {
            return Some(CursorIcon::Grabbing);
        }
        if !pointer.is_hovering {
            return None;
        }
        if is_on_something(pointer, scene) {
            return Some(CursorIcon::Grab);
        }
        let can_act =
            can_drive_to(pointer.at, scene) || self.new_obstacle(pointer.at, tool).is_some();
        can_act.then_some(CursorIcon::Crosshair)
    }

    // None with the drive tool, or beside the table
    fn new_obstacle(&self, at: Pos2, tool: Tool) -> Option<Obstacle> {
        if !is_on_table(at) {
            return None;
        }
        match tool {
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
}

fn dragged_pose(robot: usize, grab: Vec2, pointer: &Pointer, scene: &Scene) -> Option<RobotPose> {
    let theta = scene.shown.robots.get(robot)?.pose.theta;
    Some(pose_at(inside_table(pointer.at + grab), theta))
}

fn remove_obstacle(pointer: &Pointer, scene: &Scene) -> Option<Command> {
    let mut obstacles = scene.shown.obstacles.to_vec();
    obstacles.remove(obstacle_at(pointer.at, &obstacles)?);
    Some(Command::SetObstacles(obstacles))
}

// Before the obstacles, that are drawn under the robots
pub fn robot_at(pointer: &Pointer, scene: &Scene) -> Option<usize> {
    let grab_radius = TABLE.robot_radius.max(MIN_GRAB_RADIUS * pointer.mm_per_point);
    let robots = &scene.shown.robots;
    robots.iter().rposition(|robot| pointer.at.distance(position(robot.pose)) <= grab_radius)
}

fn obstacle_at(at: Pos2, obstacles: &[Obstacle]) -> Option<usize> {
    obstacles.iter().rposition(|obstacle| obstacle.distance(pose_at(at, 0.0)) <= 0.0)
}

fn is_on_something(pointer: &Pointer, scene: &Scene) -> bool {
    robot_at(pointer, scene).is_some() || obstacle_at(pointer.at, &scene.shown.obstacles).is_some()
}

// In a match, the logic drives
fn can_drive_to(at: Pos2, scene: &Scene) -> bool {
    is_on_table(at) && !scene.world.is_match()
}

// Keeps the heading of the last goal until the pointer is far enough to aim
fn aimed_goal(at: Pos2, pointer: &Pointer, scene: &Scene) -> RobotPose {
    let aim = pointer.at - at;
    let is_aiming = aim.length() > AIM_START * pointer.mm_per_point;
    let last_theta = match scene.world.mode() {
        Mode::FreeDrive(drive) => drive.goal.theta,
        Mode::Match(_) => 0.0,
    };
    pose_at(at, if is_aiming { aim.y.atan2(aim.x) } else { last_theta })
}

pub fn position(pose: RobotPose) -> Pos2 {
    pos2(pose.x, pose.y)
}

fn pose_at(at: Pos2, theta: f32) -> RobotPose {
    RobotPose { x: at.x, y: at.y, theta }
}

pub fn center_of(obstacle: &Obstacle) -> Pos2 {
    pos2(obstacle.x, obstacle.y)
}

fn is_on_table(at: Pos2) -> bool {
    inside_table(at) == at
}

fn inside_table(at: Pos2) -> Pos2 {
    let half = vec2(TABLE.half_width, TABLE.half_length);
    at.clamp(Pos2::ZERO - half, Pos2::ZERO + half)
}

#[cfg(test)]
mod tests;
