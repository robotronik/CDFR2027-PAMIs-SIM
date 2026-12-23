use crate::firmware::{ControlParams, FULL_DUTY, RobotPose};
use crate::simulation::{Command, RobotState};
use crate::ui::plot::{Series, plot};
use crate::ui::scene::Scene;
use crate::ui::widgets::{card, slider};
use eframe::egui::Ui;
use egui_material3::MaterialButton;

pub fn control(ui: &mut Ui, scene: &Scene, commands: &mut Vec<Command>) {
    card(ui, "Gains", |ui| commands.extend(gains(ui, scene.world.gains())));
    let x = Series::new("x", scene, |robot| error(robot).x);
    let y = Series::new("y", scene, |robot| error(robot).y);
    plot(ui, "Position error (mm)", scene, None, vec![x, y]);
    let heading = Series::new("θ", scene, |robot| error(robot).theta.to_degrees());
    plot(ui, "Heading error (°)", scene, None, vec![heading]);
    let wheels = [("wheel 0", 0), ("wheel 1", 1), ("wheel 2", 2)].map(|(name, wheel)| {
        Series::new(name, scene, move |robot| f32::from(robot.commands[wheel]))
    });
    plot(ui, "Wheel commands", scene, Some(f32::from(FULL_DUTY)), wheels.into());
}

fn gains(ui: &mut Ui, mut gains: ControlParams) -> Option<Command> {
    let mut is_changed = slider(ui, "Kp", "/s", &mut gains.kp, 0.0..=60.0);
    is_changed |= slider(ui, "Ki", "/s²", &mut gains.ki, 0.0..=200.0);
    is_changed |= slider(ui, "Kd", "", &mut gains.kd, 0.0..=5.0);
    is_changed |= slider(ui, "Integral limit", "mm·s", &mut gains.integral_limit, 0.0..=20.0);
    is_changed |= slider(ui, "Wheel distance", "mm", &mut gains.wheel_distance, 30.0..=150.0);
    is_changed |= slider(ui, "Max wheel speed", "mm/s", &mut gains.max_wheel_speed, 500.0..=2000.0);
    if ui.add(MaterialButton::outlined("Firmware's gains")).clicked() {
        return Some(Command::SetGains(ControlParams::DEFAULT));
    }
    ui.weak("Only a trend: the simulated motors are simplified, so tune on the real robot");
    is_changed.then_some(Command::SetGains(gains))
}

// To where the PAMI has to end up
fn error(robot: &RobotState) -> RobotPose {
    robot.goal.unwrap_or(robot.pose) - robot.pose
}
