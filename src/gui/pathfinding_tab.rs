use super::App;
use super::widgets::{card, over_time, plot, row};
use crate::metrics::Grade;
use crate::simulation::Config;
use crate::table::{self, ATTACK_S};
use eframe::egui::{Grid, Ui};
use egui_material3::MaterialSwitch;

// A clearance under this is worth a look
const CLOSE_MM: f32 = 20.0;

pub fn show(app: &mut App, ui: &mut Ui) {
    card(ui, "Pathfinding", |ui| mode(app, ui));
    card(ui, "Current move", |ui| drive(app, ui));
    let t = app.shown().t;
    card(ui, "Speed (mm/s)", |ui| {
        let speed = over_time(&app.simulation.samples, |s| s.vel.vx.hypot(s.vel.vy));
        plot(ui, "speed", t, None, vec![("speed", speed)]);
    });
    card(ui, "Distance to the next point (mm)", |ui| {
        let distance = over_time(&app.simulation.samples, |s| {
            (s.target.x - s.pose.x).hypot(s.target.y - s.pose.y)
        });
        plot(ui, "distance", t, None, vec![("distance", distance)]);
    });
    if app.simulation.config().uses_pathfinding {
        card(ui, "Path", |ui| path(app, ui, t));
    }
}

fn mode(app: &mut App, ui: &mut Ui) {
    let mut uses_pathfinding = app.simulation.config().uses_pathfinding;
    let switch = MaterialSwitch::new(&mut uses_pathfinding).text("Use the pathfinding");
    if ui.add(switch).changed() {
        app.replay_with(Config { uses_pathfinding, ..app.simulation.config().clone() });
    }
    ui.weak(if uses_pathfinding {
        "The BrainBoard's real pathfinding, planning again every 100 ms"
    } else {
        "The control law gets the target directly"
    });
}

fn drive(app: &App, ui: &mut Ui) {
    if app.simulation.samples.is_empty() {
        ui.weak("Not started");
        return;
    }
    let trip = table::analyze(&app.simulation);
    let (arrival, grade) = match trip.arrival_s {
        Some(t) => (format!("{t:.2} s"), Some(Grade::of(t, (ATTACK_S / 2.0, ATTACK_S)))),
        None if app.is_over => ("never".to_string(), Some(Grade::Bad)),
        None => ("not yet".to_string(), None),
    };
    row(ui, "arrival", arrival, grade);
    row(ui, "distance to the target", format!("{:.0} mm", trip.final_error_mm), None);
    clearance(ui, "closest to an obstacle", trip.clearance_mm);
    clearance(ui, "closest to the border", trip.border_clearance_mm);
    row(ui, "travel", format!("{:.0} mm", trip.travel_mm), None);
    row(ui, "top speed", format!("{:.0} mm/s", trip.top_speed), None);
    row(ui, "target changes", trip.target_changes.to_string(), None);
}

fn clearance(ui: &mut Ui, name: &str, mm: f32) {
    // f32::MAX: there was no obstacle
    if mm == f32::MAX {
        row(ui, name, "—".to_string(), None);
    } else {
        // Grades go up with the value, and a small clearance is what's bad
        row(ui, name, format!("{mm:.0} mm"), Some(Grade::of(-mm, (-CLOSE_MM, 0.0))));
    }
}

fn path(app: &App, ui: &mut Ui, t: f32) {
    let points = app.plan_at(t).map_or(&[][..], |plan| &plan.points);
    if points.is_empty() {
        ui.weak("No path");
        return;
    }
    Grid::new("path").striped(true).num_columns(3).show(ui, |ui| {
        for name in ["point", "x (mm)", "y (mm)"] {
            ui.weak(name);
        }
        ui.end_row();
        for (number, point) in points.iter().enumerate() {
            ui.label((number + 1).to_string());
            ui.label(format!("{:.0}", point.x));
            ui.label(format!("{:.0}", point.y));
            ui.end_row();
        }
    });
}
