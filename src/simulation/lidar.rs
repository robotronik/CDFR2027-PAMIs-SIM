// Where a PAMI sees things. The Brain stops in front of them

use crate::firmware::{Obstacle, Point, RobotPose, ScanPoint, find_objects, lidar_to_table};

// The RPLIDAR C1: 5000 points per second, 10 rotations per second
const RAYS: usize = 500;
// Behind the table there is always something: the public, a wall
const BACKGROUND_MM: f32 = 5000.0;
const HIT_MM: f32 = 2.0;

// What the Brain finds in one rotation. The stones are seen too: a pile is 330 mm high
pub fn scan(pose: RobotPose, obstacles: &[Obstacle]) -> Vec<Point> {
    let angles = (0..RAYS).map(|ray| ray as f32 * 360.0 / RAYS as f32);
    let rotation = angles.map(|degrees| {
        let distance = distance_to_first_hit(degrees, pose, obstacles);
        ScanPoint { table: lidar_to_table(degrees, distance, pose), distance }
    });
    find_objects(&rotation.collect::<Vec<_>>())
}

fn distance_to_first_hit(degrees: f32, pose: RobotPose, obstacles: &[Obstacle]) -> f32 {
    let start = lidar_to_table(degrees, 0.0, pose);
    let end = lidar_to_table(degrees, BACKGROUND_MM, pose);
    let mut distance = 0.0;
    while distance < BACKGROUND_MM {
        let ratio = distance / BACKGROUND_MM;
        let at = Point {
            x: start.x + (end.x - start.x) * ratio,
            y: start.y + (end.y - start.y) * ratio,
        };
        let free = obstacles.iter().map(|o| o.distance(at)).fold(BACKGROUND_MM, f32::min);
        if free < HIT_MM {
            return distance;
        }
        // Nothing is closer than that, so the ray can go this far at once
        distance += free;
    }
    BACKGROUND_MM
}

// Without the lidar: the exact closest point of each robot, and no stones
pub fn closest_points_of_robots(pose: RobotPose, obstacles: &[Obstacle]) -> Vec<Point> {
    let robots = obstacles.iter().filter(|obstacle| obstacle.is_robot());
    robots.map(|robot| robot.closest_point_to(pose)).collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::game::MAIN_ROBOT_RADIUS;

    const ORIGIN: RobotPose = RobotPose { x: 0.0, y: 0.0, theta: 0.0 };

    #[test]
    fn a_robot_is_seen_near_its_closest_side() {
        let robot = Obstacle::robot(600.0, 0.0, MAIN_ROBOT_RADIUS);
        let closest = 600.0 - MAIN_ROBOT_RADIUS;
        let [exact] = closest_points_of_robots(ORIGIN, &[robot])[..] else {
            panic!("one robot");
        };
        assert_eq!((exact.x, exact.y), (closest, 0.0));
        // Straight ahead, where a rotation starts and ends, the Brain finds it in two halves
        for (theta, count) in [(0.0, 2), (2.0, 1)] {
            let seen = scan(RobotPose { theta, ..ORIGIN }, &[robot]);
            assert_eq!(seen.len(), count);
            assert!(seen.iter().all(|at| at.x > closest && at.x < closest + 60.0));
        }
    }

    #[test]
    fn only_the_lidar_sees_stones_and_it_ignores_what_is_near_the_border() {
        let stones = [Obstacle::stones(0.0, 500.0)];
        assert_eq!(scan(ORIGIN, &stones).len(), 1);
        assert!(closest_points_of_robots(ORIGIN, &stones).is_empty());

        let in_a_stable = [Obstacle::robot(-900.0, 1430.0, 70.0)];
        assert!(scan(ORIGIN, &in_a_stable).is_empty());
        assert_eq!(closest_points_of_robots(ORIGIN, &in_a_stable).len(), 1);
    }
}
