// The bars that float over the table

use super::scene::{Scene, Status};
use super::table::Tool;
use super::theme;
use super::widgets::{BAR_HEIGHT, fixed_label, icon_button, labelled_value};
use crate::firmware::{RobotPose, wrap_angle};
use eframe::egui::{Align2, Area, Frame, Id, Margin, Pos2, Rect, Ui};
use egui_material3::tokens::Elevation;
use egui_material3::{ColorRole, MaterialIcon, MaterialIconButton};

const TOOLS: [(Tool, &str, &str); 4] = [
    (Tool::Drive, "near_me", "Send the PAMI: click, and keep dragging to aim its heading"),
    (Tool::Stones, "view_agenda", "Add stones: click. R turns them"),
    (Tool::Pami, "smart_toy", "Add an opponent PAMI: click"),
    (Tool::MainRobot, "precision_manufacturing", "Add an opponent main robot: click"),
];
const STATUS_WIDTH: f32 = 60.0;
const PADDING: i8 = 12;
const ITEM_SPACING: f32 = 6.0;

// anchor: which corner of the bar goes `at` this point
pub fn floating_bar(
    ui: &Ui, id: &str, at: Pos2, anchor: Align2, add_contents: impl FnOnce(&mut Ui),
) -> Rect {
    let ctx = ui.ctx();
    let [shadow, _] = Elevation::Level2.shadows(theme::color(ctx, ColorRole::Shadow));
    let frame = Frame::new()
        .fill(theme::color(ctx, ColorRole::SurfaceContainer))
        .corner_radius(BAR_HEIGHT / 2.0)
        .inner_margin(Margin::symmetric(PADDING, 0))
        .shadow(shadow);
    let bounds = ui.available_rect_before_wrap();
    let area = Area::new(Id::unique(id)).fixed_pos(at).pivot(anchor).constrain_to(bounds);
    let shown = area.show(ctx, |ui| {
        frame.show(ui, |ui| {
            // Centres everything on the bar's height
            ui.spacing_mut().interact_size.y = BAR_HEIGHT;
            ui.spacing_mut().item_spacing.x = ITEM_SPACING;
            ui.horizontal(add_contents);
        });
    });
    shown.response.rect
}

pub fn pami(ui: &mut Ui, scene: &Scene) {
    let robot = scene.robot();
    ui.add(MaterialIcon::new("smart_toy")).on_hover_text("The PAMI");
    if scene.world.is_match() {
        labelled_value(ui, "PAMI", robot.id.to_string());
    }
    pose(ui, robot.pose);
    labelled_value(ui, "mm/s", format!("{:.0}", robot.speed()));
}

pub fn target(ui: &mut Ui, scene: &Scene) {
    let robot = scene.robot();
    if let Some(goal) = robot.goal {
        ui.add(MaterialIcon::new("flag").color(theme::PLAN)).on_hover_text("Its target");
        pose(ui, goal);
        labelled_value(ui, "mm left", format!("{:.0}", robot.distance_to(goal)));
    }
    let Status { icon, text, color } = Status::of(robot);
    ui.add(MaterialIcon::new(icon).color(color));
    fixed_label(ui, STATUS_WIDTH, text);
}

pub fn tools(ui: &mut Ui, selected: &mut Tool, is_match: bool) {
    // In a match the logic drives
    let tools = TOOLS.into_iter().filter(|(tool, ..)| !(is_match && *tool == Tool::Drive));
    for (tool, icon, help) in tools {
        let mut is_selected = *selected == tool;
        if icon_button(ui, MaterialIconButton::standard(icon).toggleable(&mut is_selected), help) {
            *selected = if is_selected { tool } else { Tool::Drive };
        }
    }
}

fn pose(ui: &mut Ui, pose: RobotPose) {
    let degrees = wrap_angle(pose.theta).to_degrees();
    for (name, number) in [("x mm", pose.x), ("y mm", pose.y), ("θ °", degrees)] {
        // Adding 0 turns -0 into 0
        labelled_value(ui, name, (number.round() + 0.0).to_string());
    }
}
