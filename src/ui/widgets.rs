// The pieces the tabs and the bars are made of

use super::theme;
use crate::firmware::RobotPose;
use eframe::egui::collapsing_header::CollapsingState;
use eframe::egui::text::LayoutJob;
use eframe::egui::{
    Align, Color32, CursorIcon, DragValue, FontSelection, Frame, Id, Layout, RichText, Sense, Ui,
    Vec2, WidgetText, vec2,
};
use egui_material3::tokens::TypeRole;
use egui_material3::{ColorRole, MaterialIcon, MaterialIconButton, MaterialSlider};
use std::ops::RangeInclusive;

pub const BAR_HEIGHT: f32 = 48.0;

const CARD_ROUNDING: f32 = 20.0;
const CARD_MARGIN: f32 = 16.0;
const GAP: f32 = 8.0;
const DOT_SIZE: f32 = 10.0;
const DOT_RADIUS: f32 = 4.0;
const VALUE_WIDTH: f32 = 42.0;
// Of the mouse, to go through the whole range
const DRAG_POINTS: f32 = 500.0;

// Folds when its title is clicked
pub fn card(ui: &mut Ui, title: &str, add_contents: impl FnOnce(&mut Ui)) {
    let fill = theme::color(ui.ctx(), ColorRole::SurfaceContainerHigh);
    let frame = Frame::new().fill(fill).corner_radius(CARD_ROUNDING).inner_margin(CARD_MARGIN);
    frame.show(ui, |ui| {
        ui.set_width(ui.available_width());
        let id = Id::unique(("card", title));
        let mut state = CollapsingState::load_with_default_open(ui.ctx(), id, true);
        let header = ui.horizontal(|ui| {
            ui.label(RichText::new(title).text_style(TypeRole::TitleMedium.text_style()));
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                let icon = if state.is_open() { "expand_less" } else { "expand_more" };
                ui.add(MaterialIcon::new(icon));
            });
        });
        let header = ui.interact(header.response.rect, id.with("header"), Sense::click());
        if header.on_hover_cursor(CursorIcon::PointingHand).clicked() {
            state.toggle(ui);
        }
        state.show_body_unindented(ui, |ui| {
            ui.add_space(GAP);
            add_contents(ui);
        });
        state.store(ui.ctx());
    });
    ui.add_space(GAP);
}

// Name on the left, value on the right, with a dot if it has a colour
pub fn row(ui: &mut Ui, name: &str, value: impl Into<String>, color: Option<Color32>) {
    ui.horizontal(|ui| {
        ui.weak(name);
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            ui.label(value.into());
            if let Some(color) = color {
                dot(ui, color);
            }
        });
    });
}

pub fn dot(ui: &mut Ui, color: Color32) {
    let (rect, _) = ui.allocate_exact_size(Vec2::splat(DOT_SIZE), Sense::hover());
    ui.painter().circle_filled(rect.center(), DOT_RADIUS, color);
}

// True when clicked
pub fn icon_button(ui: &mut Ui, button: MaterialIconButton, help: &str) -> bool {
    ui.add(button.label(help)).on_hover_text(help).clicked()
}

// True when changed. The value can be typed too, even above the range
pub fn slider(
    ui: &mut Ui, name: &str, unit: &str, value: &mut f32, range: RangeInclusive<f32>,
) -> bool {
    let mut is_changed = false;
    ui.horizontal(|ui| {
        ui.label(name);
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            let typed = DragValue::new(value)
                .speed((range.end() - range.start()) / DRAG_POINTS)
                .max_decimals(2)
                .range(*range.start()..=f32::INFINITY)
                .suffix(format!(" {unit}"));
            is_changed |= ui.add(typed).changed();
        });
    });
    let width = ui.available_width();
    let slider = MaterialSlider::new(value, range).show_value(false).width(width);
    is_changed | ui.add(slider).changed()
}

// True when changed. In whole mm and degrees
pub fn pose_fields(ui: &mut Ui, name: &str, pose: &mut RobotPose) -> bool {
    let mut is_changed = false;
    ui.horizontal(|ui| {
        ui.weak(name);
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            // Rounded copies: leaving a field writes back what it shows, even if nothing was typed
            let mut degrees = pose.theta.to_degrees().round();
            let (mut x, mut y) = (pose.x.round(), pose.y.round());
            if ui.add(field(&mut degrees, "°")).changed() {
                pose.theta = degrees.to_radians();
                is_changed = true;
            }
            if ui.add(field(&mut y, " mm").prefix("y ")).changed() {
                pose.y = y;
                is_changed = true;
            }
            if ui.add(field(&mut x, " mm").prefix("x ")).changed() {
                pose.x = x;
                is_changed = true;
            }
        });
    });
    is_changed
}

fn field<'a>(value: &'a mut f32, unit: &str) -> DragValue<'a> {
    DragValue::new(value).max_decimals(0).suffix(unit)
}

// For the bars: a small name above its value
pub fn labelled_value(ui: &mut Ui, name: &str, value: String) {
    let mut text = LayoutJob::default();
    let name = RichText::new(format!("{name}\n")).weak();
    let parts = [(name, TypeRole::LabelSmall), (RichText::new(value), TypeRole::TitleMedium)];
    for (part, role) in parts {
        let part = part.text_style(role.text_style());
        part.append_to(&mut text, ui.style(), FontSelection::Default, Align::Min);
    }
    fixed_label(ui, VALUE_WIDTH, text);
}

// So the bar doesn't move with the digits
pub fn fixed_label(ui: &mut Ui, width: f32, text: impl Into<WidgetText>) {
    let size = vec2(width, BAR_HEIGHT);
    ui.allocate_ui_with_layout(size, Layout::left_to_right(Align::Center), |ui| {
        ui.set_min_size(size);
        ui.label(text);
    });
}

#[cfg(test)]
mod tests {
    use super::*;
    use eframe::egui::{Context, Event, Key, Modifiers, RawInput};

    #[test]
    fn going_through_the_fields_without_typing_changes_nothing() {
        let ctx = Context::default();
        let mut pose = RobotPose { x: 400.4, y: 1200.6, theta: 0.123 };
        for key in [Key::Tab, Key::Tab, Key::Tab, Key::Tab, Key::Enter, Key::Enter] {
            let (modifiers, physical_key) = (Modifiers::NONE, None);
            let press = Event::Key { key, physical_key, pressed: true, repeat: false, modifiers };
            let input = RawInput { events: vec![press], ..Default::default() };
            let mut output = ctx.run_ui(input, |ui| {
                assert!(!pose_fields(ui, "Start", &mut pose), "changed by {key:?}");
            });
            output.textures_delta.clear();
        }
    }
}
