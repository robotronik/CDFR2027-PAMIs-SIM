use super::App;
use super::widgets::{card, slider_f64};
use crate::plant::Robot;
use crate::simulation::Config;
use eframe::egui::Ui;
use egui_material3::MaterialButton;

pub fn show(app: &mut App, ui: &mut Ui) {
    card(ui, "Simulated robot", |ui| robot(app, ui));
}

fn robot(app: &mut App, ui: &mut Ui) {
    ui.weak(
        "Estimates until measured on the real robot, except the battery, motor speed and wheel \
         distance",
    );
    let mut r = app.simulation.config().robot;
    let mut changed = slider_f64(ui, "Battery", "V", &mut r.battery_v, 6.0..=8.4);
    changed |= slider_f64(ui, "Motor speed at 6 V", "rpm", &mut r.motor_rpm, 50.0..=1000.0);
    changed |= slider_f64(ui, "Winding resistance", "Ω", &mut r.resistance_ohm, 1.0..=20.0);
    changed |= slider_f64(ui, "Breakaway duty", "", &mut r.breakaway_duty, 0.0..=0.5);
    changed |= slider_f64(ui, "Gear backlash", "mm", &mut r.backlash_mm, 0.0..=3.0);
    changed |= slider_f64(ui, "Mass", "kg", &mut r.mass_kg, 0.3..=5.0);
    changed |= slider_f64(ui, "Wheel grip", "µ", &mut r.grip, 0.1..=1.2);
    changed |= slider_f64(ui, "Wheel distance", "mm", &mut r.wheel_distance_mm, 30.0..=150.0);
    if ui.add(MaterialButton::outlined("Default robot")).clicked() {
        r = Robot::default();
        changed = true;
    }
    if changed {
        app.replay_with(Config { robot: r, ..app.simulation.config().clone() });
    }
}
