use crate::firmware::{PLAYER_COUNT, phase_name, player};
use crate::game::{ATTACK_START_S, MATCH_S, POINTS_PER_MOAT, Penalty, Score};
use crate::simulation::{Command, Mode, Players, RobotState};
use crate::ui::scene::{Scene, Status};
use crate::ui::theme;
use crate::ui::widgets::{card, row};
use eframe::egui::{RichText, Ui};
use egui_material3::tokens::TypeRole;
use egui_material3::{MaterialButton, MaterialSwitch};

const EVERYONE: Players = [true; PLAYER_COUNT];

pub fn match_tab(ui: &mut Ui, scene: &Scene, commands: &mut Vec<Command>) {
    card(ui, "Mode", |ui| commands.extend(match_switch(ui, scene)));
    if let (Mode::Match(players), Some(score)) = (scene.world.mode(), &scene.shown.score) {
        card(ui, "Match", |ui| commands.extend(clock(ui, scene)));
        card(ui, "Score", |ui| show_score(ui, score, scene.shown.time_s));
        card(ui, "Players", |ui| commands.extend(choose_players(ui, scene, players)));
        card(ui, "Lidar", |ui| commands.extend(lidar_switch(ui, scene)));
    }
}

fn match_switch(ui: &mut Ui, scene: &Scene) -> Option<Command> {
    let mut is_match = scene.world.is_match();
    let switch = MaterialSwitch::new(&mut is_match).text("Simulate a match");
    let is_changed = ui.add(switch).changed();
    ui.weak(if is_match {
        "Each PAMI runs the BrainBoard's real logic. Add opponents with the tools under the table"
    } else {
        "Free drive: one PAMI goes where you click"
    });
    is_changed.then_some(if is_match {
        Command::StartMatch(EVERYONE)
    } else {
        Command::DriveFreely
    })
}

fn clock(ui: &mut Ui, scene: &Scene) -> Option<Command> {
    let time_s = scene.shown.time_s;
    row(ui, "time", format!("{time_s:.1} s of {MATCH_S:.0}"), None);
    row(ui, "phase", phase_name((time_s * 1000.0) as i64), None);
    let is_before_attack = scene.world.history().now().time_s < ATTACK_START_S;
    let skip = MaterialButton::filled_tonal(format!("Skip to {ATTACK_START_S:.0} s"));
    ui.add_enabled(is_before_attack, skip).clicked().then_some(Command::SkipToAttack)
}

fn choose_players(ui: &mut Ui, scene: &Scene, mut players: Players) -> Option<Command> {
    let count = players.iter().filter(|is_playing| **is_playing).count();
    let mut is_changed = false;
    for (index, is_playing) in players.iter_mut().enumerate() {
        let config = player(index);
        let is_the_last_one = *is_playing && count == 1;
        ui.horizontal(|ui| {
            let name = format!("{} · {}", config.id, config.role);
            let switch = MaterialSwitch::new(is_playing).text(name).enabled(!is_the_last_one);
            is_changed |= ui.add(switch).changed();
            if let Some(robot) = scene.shown.robots.iter().find(|robot| robot.id == config.id) {
                row(ui, "", player_status(robot), Some(Status::of(robot).color));
            }
        });
    }
    ui.weak("Changing the players starts the match again. Click a PAMI to follow it");
    is_changed.then_some(Command::StartMatch(players))
}

fn lidar_switch(ui: &mut Ui, scene: &Scene) -> Option<Command> {
    let mut is_used = scene.world.uses_lidar();
    let is_changed = ui.add(MaterialSwitch::new(&mut is_used).text("Simulate the lidar")).changed();
    ui.weak(if is_used {
        "The dots: what the BrainBoard's real code finds in each rotation, stones included"
    } else {
        "The dots: the exact closest point of each robot, and no stones"
    });
    is_changed.then_some(Command::UseLidar(is_used))
}

fn player_status(robot: &RobotState) -> String {
    match robot.removed_at_s {
        Some(time_s) => format!("out at {time_s:.1} s"),
        None => Status::of(robot).text.to_string(),
    }
}

fn show_score(ui: &mut Ui, score: &Score, time_s: f32) {
    let total = format!("{} points", score.total());
    ui.label(RichText::new(total).text_style(TypeRole::HeadlineSmall.text_style()));
    ui.weak(if time_s < MATCH_S { "If the match ended now" } else { "Final" });
    row(ui, "opposing moats occupied", format!("{} × {POINTS_PER_MOAT}", score.moats), None);
    let (penalty, color) = match score.penalty {
        None => ("none".to_string(), None),
        Some(penalty) => (format!("-{} {}", penalty.points(), reason(penalty)), Some(theme::BAD)),
    };
    row(ui, "penalty", penalty, color);
    ui.weak(
        "Referees may only give a warning the first time. Not simulated: attacking an opposing \
         PAMI, the balls, and what the main robot scores",
    );
}

fn reason(penalty: Penalty) -> &'static str {
    match penalty {
        Penalty::StillMoving => "still moving",
        Penalty::HitAnOpponent => "hit an opponent",
    }
}
