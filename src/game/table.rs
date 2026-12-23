use crate::firmware::{Obstacle, Point, RobotPose, TABLE};
use std::f32::consts::FRAC_PI_4;

pub const MATCH_S: f32 = 100.0;
// The PAMIs may only leave their stable from then on
pub const ATTACK_START_S: f32 = 85.0;

// If the opponents are round: the rules limit the deployed perimeter to 700 and 1400 mm
pub const PAMI_RADIUS: f32 = 111.0;
pub const MAIN_ROBOT_RADIUS: f32 = 223.0;

// Zones and stones from plan G.1

pub const BLUE_STABLES: [Zone; 2] =
    [stable("top stable", -850.0, 1400.0), stable("bottom stable", 850.0, 1400.0)];
pub const YELLOW_MOATS: [Zone; 3] = [
    moat("top moat", -571.0, -679.0, FRAC_PI_4),
    moat("middle moat", 0.0, -450.0, 0.0),
    moat("bottom moat", 571.0, -679.0, -FRAC_PI_4),
];

// Two PAMIs side by side in each stable, the inner one first
pub const START_SLOTS: [RobotPose; 4] =
    [start_slot(-775.0), start_slot(-925.0), start_slot(775.0), start_slot(925.0)];

const fn start_slot(x: f32) -> RobotPose {
    RobotPose { x, y: 1400.0, theta: 0.0 }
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

impl Zone {
    pub fn center(&self) -> RobotPose {
        RobotPose { x: self.x, y: self.y, theta: 0.0 }
    }

    pub fn corners(&self) -> [(f32, f32); 4] {
        let (sin, cos) = self.angle.sin_cos();
        [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)].map(|(side_x, side_y)| {
            let (dx, dy) = (side_x * self.half_width, side_y * self.half_length);
            (self.x + cos * dx - sin * dy, self.y + sin * dx + cos * dy)
        })
    }

    pub fn contains_all_of(&self, pose: RobotPose) -> bool {
        let (beyond_width, beyond_length) = self.beyond_sides(pose);
        beyond_width <= -TABLE.robot_radius && beyond_length <= -TABLE.robot_radius
    }

    pub fn contains_part_of(&self, pose: RobotPose) -> bool {
        let (beyond_width, beyond_length) = self.beyond_sides(pose);
        beyond_width.max(0.0).hypot(beyond_length.max(0.0)) <= TABLE.robot_radius
    }

    // How far the centre of the robot is past each side, negative inside
    fn beyond_sides(&self, pose: RobotPose) -> (f32, f32) {
        let (sin, cos) = self.angle.sin_cos();
        let (dx, dy) = (pose.x - self.x, pose.y - self.y);
        let along_width = cos * dx + sin * dy;
        let along_length = cos * dy - sin * dx;
        (along_width.abs() - self.half_width, along_length.abs() - self.half_length)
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

    pub fn is_robot(&self) -> bool {
        self.radius > 0.0
    }

    pub fn turn(&mut self) {
        std::mem::swap(&mut self.half_width, &mut self.half_length);
    }

    // To its edge, negative inside a robot
    pub fn distance(&self, at: impl Into<Point>) -> f32 {
        let Point { x, y } = at.into();
        let dx = ((x - self.x).abs() - self.half_width).max(0.0);
        let dy = ((y - self.y).abs() - self.half_length).max(0.0);
        // Not hypot: it is much slower, and the lidar needs this a lot
        (dx * dx + dy * dy).sqrt() - self.radius
    }

    // Of a robot
    pub fn closest_point_to(&self, pose: RobotPose) -> Point {
        let (dx, dy) = (pose.x - self.x, pose.y - self.y);
        let ratio = (self.radius / dx.hypot(dy)).min(1.0);
        Point { x: self.x + dx * ratio, y: self.y + dy * ratio }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn two_pamis_fit_in_each_stable() {
        for (slot, start) in START_SLOTS.into_iter().enumerate() {
            assert!(BLUE_STABLES[slot / 2].contains_all_of(start), "slot {slot}");
        }
        assert!(START_SLOTS[0].x - START_SLOTS[1].x > 2.0 * TABLE.robot_radius);
        assert!(START_SLOTS[3].x - START_SLOTS[2].x > 2.0 * TABLE.robot_radius);
    }

    #[test]
    fn a_turned_zone_is_measured_along_its_own_sides() {
        let [top_moat, ..] = &YELLOW_MOATS;
        let away = |along: f32| RobotPose {
            x: top_moat.x + along * FRAC_PI_4.cos(),
            y: top_moat.y + along * FRAC_PI_4.sin(),
            theta: 0.0,
        };
        let edge = top_moat.half_width + TABLE.robot_radius;
        assert!(top_moat.contains_part_of(away(edge - 1.0)));
        assert!(!top_moat.contains_part_of(away(edge + 1.0)));
    }
}
