// What the tabs are made of

use super::theme;
use crate::firmware::robot_state::RobotPose;
use crate::metrics::Grade;
use crate::simulation::Sample;
use eframe::egui::collapsing_header::CollapsingState;
use eframe::egui::{self, Align, DragValue, Frame, Id, Layout, RichText, Sense, Ui, Vec2b};
use egui_material3::tokens::TypeRole;
use egui_material3::{ColorRole, MaterialIcon, MaterialSlider};
use egui_plot::{GridInput, GridMark, HLine, Line, Plot, PlotPoints, VLine};
use std::ops::RangeInclusive;

const PLOT_HEIGHT: f32 = 150.0;
// More points than pixels only slow the drawing
const PLOT_POINTS: usize = 800;
const MAX_MARKS: f64 = 5.0;

// Folds when its title is clicked
pub fn card(ui: &mut Ui, title: &str, add_contents: impl FnOnce(&mut Ui)) {
    let fill = theme::color(ui.ctx(), ColorRole::SurfaceContainerHigh);
    Frame::new().fill(fill).corner_radius(20.0).inner_margin(16.0).show(ui, |ui| {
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
        if header.on_hover_cursor(egui::CursorIcon::PointingHand).clicked() {
            state.toggle(ui);
        }
        state.show_body_unindented(ui, |ui| {
            ui.add_space(8.0);
            add_contents(ui);
        });
        state.store(ui.ctx());
    });
    ui.add_space(8.0);
}

// Name on the left, value on the right with a coloured dot when it is graded
pub fn row(ui: &mut Ui, name: &str, value: String, grade: Option<Grade>) {
    ui.horizontal(|ui| {
        ui.weak(name);
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| graded(ui, value, grade));
    });
}

pub fn graded(ui: &mut Ui, value: String, grade: Option<Grade>) {
    ui.label(value);
    let color = match grade {
        Some(Grade::Good) => theme::GOOD,
        Some(Grade::Warn) => theme::WARNING,
        Some(Grade::Bad) => theme::BAD,
        None => return,
    };
    dot(ui, color);
}

fn dot(ui: &mut Ui, color: egui::Color32) {
    let (rect, _) = ui.allocate_exact_size(egui::Vec2::splat(10.0), Sense::hover());
    ui.painter().circle_filled(rect.center(), 4.0, color);
}

// The value can be typed too, even above the range
pub fn slider(
    ui: &mut Ui, name: &str, unit: &str, value: &mut f32, range: RangeInclusive<f32>,
) -> bool {
    let mut changed = false;
    ui.horizontal(|ui| {
        ui.label(name);
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            let speed = (range.end() - range.start()) / 500.0;
            let typed = DragValue::new(value)
                .speed(speed)
                .max_decimals(2)
                .range(*range.start()..=f32::INFINITY)
                .suffix(format!(" {unit}"));
            changed |= ui.add(typed).changed();
        });
    });
    let width = ui.available_width();
    changed |= ui.add(MaterialSlider::new(value, range).show_value(false).width(width)).changed();
    changed
}

// The same for the f64 values of the simulated robot
pub fn slider_f64(
    ui: &mut Ui, name: &str, unit: &str, value: &mut f64, range: RangeInclusive<f32>,
) -> bool {
    let mut rounded = *value as f32;
    let changed = slider(ui, name, unit, &mut rounded, range);
    if changed {
        *value = rounded as f64;
    }
    changed
}

// θ is edited in degrees, stored in radians
pub fn pose_fields(ui: &mut Ui, name: &str, pose: &mut RobotPose) -> bool {
    let mut changed = false;
    ui.horizontal(|ui| {
        ui.weak(name);
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            let mut degrees = pose.theta.to_degrees();
            if ui.add(field(&mut degrees, "°")).changed() {
                pose.theta = degrees.to_radians();
                changed = true;
            }
            changed |= ui.add(field(&mut pose.y, " mm").prefix("y ")).changed();
            changed |= ui.add(field(&mut pose.x, " mm").prefix("x ")).changed();
        });
    });
    changed
}

fn field<'a>(value: &'a mut f32, unit: &str) -> DragValue<'a> {
    DragValue::new(value).max_decimals(0).suffix(unit)
}

// [t, value] of each sample, for plot
pub fn over_time(samples: &[Sample], value: impl Fn(&Sample) -> f32) -> Vec<[f64; 2]> {
    samples.iter().map(|s| [s.t as f64, value(s) as f64]).collect()
}

// Every 1, 2 or 5 times a power of ten. egui_plot's own marks, only powers of ten, are often too
// close to be labelled
fn round_marks(input: GridInput) -> Vec<GridMark> {
    let (min, max) = input.bounds;
    let smallest = (max - min) / MAX_MARKS;
    let power = 10.0_f64.powf(smallest.log10().floor());
    let steps = [1.0, 2.0, 5.0].map(|n| n * power);
    let step_size = steps.into_iter().find(|&step| step >= smallest).unwrap_or(10.0 * power);
    let marks = (min / step_size).ceil() as i64..=(max / step_size).floor() as i64;
    marks.map(|n| GridMark { value: n as f64 * step_size, step_size }).collect()
}

// Up to 3 decimals, and only those it needs
fn mark_label(mark: GridMark) -> String {
    ((mark.value * 1000.0).round() / 1000.0).to_string()
}

// Values over the current move, with a line at the time shown on the table.
// limit: also drawn, positive and negative
pub fn plot(ui: &mut Ui, id: &str, t: f32, limit: Option<f64>, series: Vec<(&str, Vec<[f64; 2]>)>) {
    let colors = theme::series(ui.ctx());
    if series.len() > 1 {
        ui.horizontal(|ui| {
            for ((name, _), color) in series.iter().zip(colors) {
                dot(ui, color);
                ui.weak(*name);
            }
        });
    }
    let cursor = theme::color(ui.ctx(), ColorRole::Outline);
    Plot::new(id)
        .height(PLOT_HEIGHT)
        .show_background(false)
        .show_axes(Vec2b::TRUE)
        .allow_drag(false)
        .allow_zoom(false)
        .allow_scroll(false)
        .allow_boxed_zoom(false)
        .include_x(0.0)
        .x_grid_spacer(round_marks)
        .y_grid_spacer(round_marks)
        .x_axis_formatter(|mark, _| mark_label(mark))
        .y_axis_formatter(|mark, _| mark_label(mark))
        .show(ui, |plot| {
            for ((name, points), color) in series.into_iter().zip(colors) {
                let step = points.len().div_ceil(PLOT_POINTS).max(1);
                let points: PlotPoints = points.into_iter().step_by(step).collect();
                plot.line(Line::new(name, points).color(color).width(2.0));
            }
            for limit in limit.into_iter().flat_map(|limit| [limit, -limit]) {
                plot.hline(HLine::new("limit", limit).color(theme::BAD));
            }
            plot.vline(VLine::new("now", t).color(cursor));
        });
}

#[cfg(test)]
mod tests {
    use super::super::{App, control_tab, pathfinding_tab, robot_tab, table_tab, theme};
    use super::{GridInput, mark_label, round_marks};
    use crate::simulation::Config;
    use eframe::egui::{Context, Rect, Ui, UiBuilder, pos2};

    const PANEL: Rect = Rect::from_min_max(pos2(0.0, 0.0), pos2(350.0, 4000.0));
    const FRAMES: usize = 3;
    const TABS: [fn(&mut App, &mut Ui); 4] =
        [table_tab::show, pathfinding_tab::show, control_tab::show, robot_tab::show];

    fn check_every_tab(ctx: &Context, app: &mut App) {
        for (index, show) in TABS.into_iter().enumerate() {
            for _ in 0..FRAMES {
                let mut output = ctx.run_ui(Default::default(), |ui| {
                    ui.scope_builder(UiBuilder::new().max_rect(PANEL), |ui| {
                        show(app, ui);
                        let width = ui.min_rect().width();
                        assert!(width <= PANEL.width(), "tab {index} is {width} wide");
                    });
                });
                // Nothing to upload them to
                output.textures_delta.clear();
            }
        }
    }

    #[test]
    fn plot_marks_are_round_and_labelled_as_they_are() {
        let input = GridInput { bounds: (-0.1, 1.9), base_step_size: 0.0 };
        let labels: Vec<_> = round_marks(input).into_iter().map(mark_label).collect();
        assert_eq!(labels, ["0", "0.5", "1", "1.5"]);
    }

    #[test]
    fn every_tab_fits_the_panel() {
        let ctx = Context::default();
        theme::install(&ctx);
        let mut app = App::new(&ctx);
        for uses_pathfinding in [true, false] {
            app.replay_with(Config { uses_pathfinding, ..app.simulation.config().clone() });
            app.restart();
            assert!(app.simulation.samples.is_empty());
            check_every_tab(&ctx, &mut app);
            app.simulation.advance(2.0);
            check_every_tab(&ctx, &mut app);
        }
        app.set_obstacles(vec![]);
        app.restart();
        app.simulation.advance(1.0);
        check_every_tab(&ctx, &mut app);
    }
}
