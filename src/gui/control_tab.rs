use super::App;
use super::widgets::{card, graded, over_time, plot, row, slider};
use crate::firmware::control_law::{ControlParams, FULL_DUTY};
use crate::firmware::robot_state::{RobotPose, wrap_angle};
use crate::metrics::{self, AXES, COLUMNS, Grade, SATURATION_PCT};
use crate::simulation::Config;
use eframe::egui::{Grid, Ui};
use egui_material3::MaterialButton;
use egui_material3::tokens::TypeRole;

pub fn show(app: &mut App, ui: &mut Ui) {
    card(ui, "Gains", |ui| gains(app, ui));
    card(ui, "Response", |ui| response(app, ui));
    let t = app.shown().t;
    let goal = app.simulation.config().goal;
    card(ui, "Position error (mm)", |ui| {
        let x = over_time(&app.simulation.samples, |s| goal.x - s.measured.x);
        let y = over_time(&app.simulation.samples, |s| goal.y - s.measured.y);
        plot(ui, "position error", t, None, vec![("x", x), ("y", y)]);
    });
    card(ui, "Heading error (°)", |ui| {
        let heading =
            over_time(&app.simulation.samples, |s| heading_error_degrees(goal, s.measured));
        plot(ui, "heading error", t, None, vec![("θ", heading)]);
    });
    card(ui, "Wheel commands", |ui| {
        let wheels = ["wheel 0", "wheel 1", "wheel 2"].into_iter().enumerate();
        let series = wheels
            .map(|(wheel, name)| {
                (name, over_time(&app.simulation.samples, |s| s.commands[wheel] as f32))
            })
            .collect();
        plot(ui, "wheel commands", t, Some(FULL_DUTY as f64), series);
    });
}

fn gains(app: &mut App, ui: &mut Ui) {
    let mut p = app.simulation.config().params;
    let mut changed = slider(ui, "Kp", "/s", &mut p.kp, 0.0..=60.0);
    changed |= slider(ui, "Ki", "/s²", &mut p.ki, 0.0..=200.0);
    changed |= slider(ui, "Kd", "", &mut p.kd, 0.0..=5.0);
    changed |= slider(ui, "Integral limit", "mm·s", &mut p.integral_limit, 0.0..=20.0);
    changed |= slider(ui, "Wheel distance", "mm", &mut p.wheel_distance, 30.0..=150.0);
    changed |= slider(ui, "Max wheel speed", "mm/s", &mut p.max_wheel_speed, 500.0..=2000.0);
    if ui.add(MaterialButton::outlined("Firmware's gains")).clicked() {
        p = ControlParams::DEFAULT;
        changed = true;
    }
    if changed {
        app.replay_with(Config { params: p, ..app.simulation.config().clone() });
    }
}

fn response(app: &mut App, ui: &mut Ui) {
    if app.simulation.config().uses_pathfinding {
        ui.weak(
            "Each path point is a new target, so the response is only measured without the \
             pathfinding",
        );
        if ui.add(MaterialButton::filled_tonal("Turn the pathfinding off")).clicked() {
            let config = app.simulation.config().clone();
            app.replay_with(Config { uses_pathfinding: false, ..config });
        }
    } else if app.simulation.samples.is_empty() {
        ui.weak("Not started");
    } else {
        metrics_table(app, ui);
    }
}

// One column per axis, so it fits the panel
fn metrics_table(app: &App, ui: &mut Ui) {
    let axes = metrics::axis_metrics(&app.simulation);
    let results: Vec<_> =
        AXES.iter().zip(&axes).map(|((_, unit), m)| metrics::metric_cells(unit, m)).collect();
    Grid::new("metrics").striped(true).show(ui, |ui| {
        // The body size is too wide for four columns
        ui.style_mut().override_text_style = Some(TypeRole::BodySmall.text_style());
        ui.label("");
        for (axis, _) in AXES {
            ui.strong(axis);
        }
        ui.end_row();
        for (column, name) in COLUMNS.iter().enumerate() {
            ui.weak(*name);
            for (cells, _) in &results {
                let (text, grade) = cells[column].clone();
                ui.horizontal(|ui| graded(ui, text, grade));
            }
            ui.end_row();
        }
    });
    // Under the grid: three of them don't fit side by side
    for ((axis, _), (_, verdict)) in AXES.iter().zip(&results) {
        let text = metrics::verdict_text(*verdict).to_string();
        row(ui, &format!("verdict {axis}"), text, Some(*verdict));
    }
    let saturation = metrics::saturation_pct(&app.simulation.samples);
    let grade = Grade::of(saturation, SATURATION_PCT);
    row(ui, "saturated", format!("{saturation:.0} %"), Some(grade));
}

fn heading_error_degrees(goal: RobotPose, measured: RobotPose) -> f32 {
    wrap_angle(goal.theta - measured.theta).to_degrees()
}
