use crate::firmware::{RobotPose, TABLE};
use crate::game::{BLUE_STABLES, YELLOW_MOATS, Zone};
use crate::simulation::{Command, FreeDrive, Mode};
use crate::ui::scene::Scene;
use crate::ui::table::Layers;
use crate::ui::theme;
use crate::ui::widgets::{card, pose_fields};
use eframe::egui::Ui;
use egui_material3::{MaterialButton, MaterialChip, MaterialSwitch, chip_set};

const MOUSE_HELP: [&str; 6] = [
    "Drag an obstacle to move it",
    "Right-click an obstacle to remove it",
    "R turns stones",
    "Drag a PAMI to place it",
    "Wheel to zoom",
    "Middle button to pan",
];

pub fn table(ui: &mut Ui, scene: &Scene, commands: &mut Vec<Command>) {
    if let Mode::FreeDrive(drive) = scene.world.mode() {
        card(ui, "Drive", |ui| commands.extend(free_drive(ui, drive)));
    }
    card(ui, "Sensors", |ui| {
        commands.extend(lidar_switch(ui, scene));
        commands.extend(mast_switch(ui, scene));
    });
    card(ui, "Obstacles", |ui| commands.extend(obstacles(ui, scene)));
}

// Any change starts the drive again, from its start
fn free_drive(ui: &mut Ui, FreeDrive { mut start, mut goal }: FreeDrive) -> Option<Command> {
    let stable = zone_chips(ui, "From", &BLUE_STABLES, start);
    let moat = zone_chips(ui, "To", &YELLOW_MOATS, goal);
    let is_edited = pose_fields(ui, "Start", &mut start) | pose_fields(ui, "Target", &mut goal);
    let is_changed = is_edited || stable.is_some() || moat.is_some();
    is_changed.then(|| {
        Command::StartDrive(FreeDrive {
            start: on_table(stable.unwrap_or(start)),
            goal: on_table(moat.unwrap_or(goal)),
        })
    })
}

// The centre of the zone clicked. The one at `current` is selected, whatever the heading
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
    RobotPose {
        x: pose.x.clamp(-TABLE.half_width, TABLE.half_width),
        y: pose.y.clamp(-TABLE.half_length, TABLE.half_length),
        ..pose
    }
}

fn lidar_switch(ui: &mut Ui, scene: &Scene) -> Option<Command> {
    let mut is_used = scene.world.uses_lidar();
    let is_changed = ui.add(MaterialSwitch::new(&mut is_used).text("Simulate the lidar")).changed();
    ui.weak(if is_used {
        "It stops for an obstacle (yellow squares) ahead, then goes around a parked one. Blue ones: it takes them \
         for opposing PAMIs"
    } else {
        "Like the real one without lidar data, the PAMI doesn't move"
    });
    is_changed.then_some(Command::UseLidar(is_used))
}

fn mast_switch(ui: &mut Ui, scene: &Scene) -> Option<Command> {
    let mut is_used = scene.world.uses_mast();
    let is_changed = ui.add(MaterialSwitch::new(&mut is_used).text("Simulate the mast")).changed();
    ui.weak(if is_used {
        "It tells the PAMIs where the stones, the main robot and the other PAMIs are"
    } else {
        "Silent: paths only know the last stones it gave, or where they start"
    });
    is_changed.then_some(Command::UseMast(is_used))
}

fn obstacles(ui: &mut Ui, scene: &Scene) -> Option<Command> {
    let mut command = None;
    ui.label(format!("{} on the table", scene.shown.obstacles.len()));
    ui.horizontal_wrapped(|ui| {
        if ui.add(MaterialButton::filled_tonal("Start of the match")).clicked() {
            command = Some(Command::SetObstacles(TABLE.quarries.to_vec()));
        }
        if ui.add(MaterialButton::outlined("Remove all")).clicked() {
            command = Some(Command::SetObstacles(vec![]));
        }
    });
    for line in MOUSE_HELP {
        ui.weak(line);
    }
    command
}

pub fn display(ui: &mut Ui, layers: &mut Layers, is_dark: &mut bool) {
    card(ui, "Display", |ui| {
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
        if ui.add(MaterialSwitch::new(is_dark).text("Dark theme")).changed() {
            theme::apply(ui.ctx(), *is_dark);
        }
    });
}
