use crate::firmware::Trajectory;
use crate::game::{ATTACK_START_S, MATCH_S};
use crate::simulation::{Command, Drive};
use crate::ui::plot::{Series, plot};
use crate::ui::scene::Scene;
use crate::ui::theme;
use crate::ui::widgets::{card, row};
use eframe::egui::{Color32, Grid, Ui};
use egui_material3::MaterialSwitch;

// The time there is to get to a moat
const ATTACK_S: f32 = MATCH_S - ATTACK_START_S;
// A clearance under this is worth a look
const CLOSE_MM: f32 = 20.0;

pub fn pathfinding(ui: &mut Ui, scene: &Scene, commands: &mut Vec<Command>) {
    if !scene.world.is_match() {
        card(ui, "Pathfinding", |ui| commands.extend(pathfinding_switch(ui, scene)));
    }
    card(ui, "Current move", |ui| {
        current_move(ui, &Drive::measure(scene.shown_move(), scene.selected));
    });
    plot(ui, "Speed (mm/s)", scene, None, vec![Series::new("speed", scene, |r| r.speed())]);
    let to_next_point =
        Series::new("distance", scene, |r| r.target.map_or(0.0, |target| r.distance_to(target)));
    plot(ui, "Distance to the next point (mm)", scene, None, vec![to_next_point]);
    card(ui, "Path", |ui| path(ui, scene.robot().trajectory.as_ref()));
}

fn pathfinding_switch(ui: &mut Ui, scene: &Scene) -> Option<Command> {
    let mut is_used = scene.world.uses_pathfinding();
    let switch = MaterialSwitch::new(&mut is_used).text("Use the pathfinding");
    let is_changed = ui.add(switch).changed();
    ui.weak(if is_used {
        "The BrainBoard's real pathfinding, planning again every 100 ms"
    } else {
        "The control law gets the target directly"
    });
    is_changed.then_some(Command::UsePathfinding(is_used))
}

fn current_move(ui: &mut Ui, drive: &Drive) {
    let (arrival, color) = match drive.arrival_s {
        Some(time_s) => {
            let color = if time_s < ATTACK_S { theme::GOOD } else { theme::BAD };
            (format!("{time_s:.2} s"), Some(color))
        }
        None => ("not yet".to_string(), None),
    };
    row(ui, "arrival", arrival, color);
    clearance(ui, "closest to an obstacle", drive.clearance_mm);
    clearance(ui, "closest to the border", drive.border_clearance_mm);
    row(ui, "travel", format!("{:.0} mm", drive.travel_mm), None);
    row(ui, "top speed", format!("{:.0} mm/s", drive.top_speed), None);
    row(ui, "next point changes", drive.next_point_changes.to_string(), None);
}

fn clearance(ui: &mut Ui, name: &str, mm: f32) {
    let is_alone = mm.is_infinite();
    if is_alone {
        row(ui, name, "—", None);
    } else {
        row(ui, name, format!("{mm:.0} mm"), Some(clearance_color(mm)));
    }
}

fn clearance_color(mm: f32) -> Color32 {
    if mm < 0.0 {
        theme::BAD
    } else if mm < CLOSE_MM {
        theme::WARNING
    } else {
        theme::GOOD
    }
}

fn path(ui: &mut Ui, trajectory: Option<&Trajectory>) {
    let points = trajectory.map_or(&[][..], |trajectory| &trajectory.points);
    if points.is_empty() {
        ui.weak("No path");
        return;
    }
    Grid::new("path").striped(true).num_columns(3).show(ui, |ui| {
        for name in ["point", "x (mm)", "y (mm)"] {
            ui.weak(name);
        }
        ui.end_row();
        for (index, point) in points.iter().enumerate() {
            ui.label((index + 1).to_string());
            ui.label(format!("{:.0}", point.x));
            ui.label(format!("{:.0}", point.y));
            ui.end_row();
        }
    });
}
