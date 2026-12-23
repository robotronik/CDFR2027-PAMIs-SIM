// How the PAMI moves: each wheel gets to its speed after a delay, and the three wheels move the robot.
// No friction, slip or backlash: nobody has measured them

use crate::firmware::{CONTROL_PERIOD, FULL_DUTY, RobotPose, RobotVel, WHEEL_ANGLES};
use std::f32::consts::PI;

const BATTERY_V: f32 = 7.4;
// JGA25-370
const MOTOR_RPM: f32 = 280.0;
const MOTOR_RPM_V: f32 = 6.0;
const WHEEL_DIAMETER_MM: f32 = 60.0;
const WHEEL_DISTANCE_MM: f32 = 67.25;

const TOP_WHEEL_SPEED: f32 = MOTOR_RPM / 60.0 * (BATTERY_V / MOTOR_RPM_V) * PI * WHEEL_DIAMETER_MM;

// Time to 63 % of a new speed. Estimated: 0.13 to 0.29 s from what is known of the motors
const RESPONSE_S: f32 = 0.2;

const STEPS: usize = 10;
const STEP_S: f32 = CONTROL_PERIOD.as_micros() as f32 * 1e-6 / STEPS as f32;

pub struct Body {
    pose: RobotPose,
    // mm/s
    wheel_speeds: [f32; 3],
}

impl Body {
    pub fn at_rest(pose: RobotPose) -> Self {
        Self { pose, wheel_speeds: [0.0; 3] }
    }

    pub fn pose(&self) -> RobotPose {
        self.pose
    }

    pub fn velocity(&self) -> RobotVel {
        let mut velocity = RobotVel::default();
        for (wheel_angle, speed) in WHEEL_ANGLES.into_iter().zip(self.wheel_speeds) {
            let (sin, cos) = (wheel_angle + self.pose.theta).sin_cos();
            velocity.vx -= sin * speed * 2.0 / 3.0;
            velocity.vy += cos * speed * 2.0 / 3.0;
            velocity.omega += speed / (3.0 * WHEEL_DISTANCE_MM);
        }
        velocity
    }

    // For one control period
    pub fn drive(&mut self, commands: [i16; 3]) {
        for _ in 0..STEPS {
            for (speed, command) in self.wheel_speeds.iter_mut().zip(commands) {
                let asked = f32::from(command) / f32::from(FULL_DUTY) * TOP_WHEEL_SPEED;
                *speed += (asked - *speed) * STEP_S / RESPONSE_S;
            }
            let velocity = self.velocity();
            self.pose.x += velocity.vx * STEP_S;
            self.pose.y += velocity.vy * STEP_S;
            self.pose.theta += velocity.omega * STEP_S;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::firmware::ControlParams;

    const FULL: i16 = FULL_DUTY as i16;

    fn after_one_second(commands: [i16; 3]) -> Body {
        let mut body = Body::at_rest(RobotPose::default());
        for _ in 0..100 {
            body.drive(commands);
        }
        body
    }

    #[test]
    fn full_duty_gets_to_the_speed_the_firmware_expects() {
        let [speed, ..] = after_one_second([FULL; 3]).wheel_speeds;
        let expected = ControlParams::DEFAULT.max_wheel_speed;
        assert!((speed - expected).abs() < 0.02 * expected, "{speed}");
    }

    #[test]
    fn the_same_command_on_every_wheel_turns_on_the_spot() {
        let body = after_one_second([FULL; 3]);
        assert!(body.pose.x.hypot(body.pose.y) < 1.0);
        assert!(body.velocity().omega > 10.0);
    }

    #[test]
    fn the_two_front_wheels_drive_forward() {
        let body = after_one_second([FULL, -FULL, 0]);
        assert!(body.velocity().vx > 1000.0);
        assert!(body.pose.y.abs() < 1.0 && body.pose.theta.abs() < 0.01);
    }
}
