use super::widgets::{card, pose_fields};
use super::{App, theme};
use crate::brain;
use crate::firmware::robot_state::RobotPose;
use crate::table::{BLUE_STABLES, YELLOW_MOATS, Zone};
use eframe::egui::Ui;
use egui_material3::{MaterialButton, MaterialChip, MaterialSwitch, chip_set};

const MOUSE_HELP: [&str; 6] = [
    "Drag an obstacle to move it",
    "Right-click an obstacle to remove it",
    "R turns stones",
    "Drag the PAMI to place it",
    "Wheel to zoom",
    "Middle button to pan",
];

pub fn show(app: &mut App, ui: &mut Ui) {
    card(ui, "Drive", |ui| drive(app, ui));
    card(ui, "Obstacles", |ui| obstacles(app, ui));
    card(ui, "Display", |ui| display(app, ui));
}

fn drive(app: &mut App, ui: &mut Ui) {
    let start = app.simulation.config().start;
    if let Some(start) = zone_chips(ui, "From", &BLUE_STABLES, start) {
        app.place_robot(start);
    }
    let goal = app.simulation.config().goal;
    if let Some(goal) = zone_chips(ui, "To", &YELLOW_MOATS, goal) {
        app.set_goal(goal);
    }
    let mut start = app.simulation.config().start;
    if pose_fields(ui, "Start", &mut start) {
        app.place_robot(on_table(start));
    }
    let mut goal = app.simulation.config().goal;
    if pose_fields(ui, "Target", &mut goal) {
        app.set_goal(on_table(goal));
    }
}

// The center of the zone clicked. The one at `current` is selected, whatever the heading
fn zone_chips(ui: &mut Ui, name: &str, zones: &[Zone], current: RobotPose) -> Option<RobotPose> {
    let mut clicked = None;
    ui.weak(name);
    chip_set(ui, |ui| {
        for zone in zones {
            let mut is_selected = (zone.x, zone.y) == (current.x, current.y);
            let chip = MaterialChip::filter(zone.name, &mut is_selected).expressive(true);
            if ui.add(chip).clicked() {
                clicked = Some(zone.center());
            }
        }
    });
    clicked
}

fn on_table(pose: RobotPose) -> RobotPose {
    let (half_width, half_length) = (brain::TABLE.half_width, brain::TABLE.half_length);
    RobotPose {
        x: pose.x.clamp(-half_width, half_width),
        y: pose.y.clamp(-half_length, half_length),
        ..pose
    }
}

fn obstacles(app: &mut App, ui: &mut Ui) {
    ui.label(format!("{} on the table", app.simulation.config().obstacles.len()));
    ui.horizontal_wrapped(|ui| {
        if ui.add(MaterialButton::filled_tonal("Start of the match")).clicked() {
            app.set_obstacles(brain::TABLE.quarries.to_vec());
        }
        if ui.add(MaterialButton::outlined("Remove all")).clicked() {
            app.set_obstacles(vec![]);
        }
    });
    for line in MOUSE_HELP {
        ui.weak(line);
    }
}

fn display(app: &mut App, ui: &mut Ui) {
    let layers = &mut app.table_view.layers;
    chip_set(ui, |ui| {
        for (name, is_shown) in [
            ("Cost grid", &mut layers.grid),
            ("Path", &mut layers.path),
            ("Trail", &mut layers.trail),
            ("Zones", &mut layers.zones),
            ("Arrows", &mut layers.arrows),
        ] {
            ui.add(MaterialChip::filter(name, is_shown).expressive(true));
        }
    });
    if ui.add(MaterialSwitch::new(&mut app.is_dark).text("Dark theme")).changed() {
        theme::apply(ui.ctx(), app.is_dark);
    }
}
