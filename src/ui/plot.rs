// Values over the current move

use super::scene::Scene;
use super::theme;
use super::widgets::{card, dot};
use crate::simulation::RobotState;
use eframe::egui::{Ui, Vec2b};
use egui_material3::ColorRole;
use egui_plot::{GridInput, GridMark, HLine, Line, Plot, PlotPoints, VLine};

const HEIGHT: f32 = 150.0;
const LINE_WIDTH: f32 = 2.0;
// More points than pixels only slow the drawing
const MAX_POINTS: usize = 800;
const MAX_MARKS: f64 = 5.0;

pub struct Series {
    name: &'static str,
    points: Vec<[f64; 2]>,
}

impl Series {
    pub fn new(name: &'static str, scene: &Scene, value: impl Fn(&RobotState) -> f32) -> Self {
        let snapshots = scene.shown_move();
        let step = snapshots.len().div_ceil(MAX_POINTS);
        let points = snapshots.iter().step_by(step).map(|snapshot| {
            [f64::from(snapshot.time_s), f64::from(value(&snapshot.robots[scene.selected]))]
        });
        Self { name, points: points.collect() }
    }
}

// A card with a line at the time shown on the table. limit: also drawn, positive and negative
pub fn plot(ui: &mut Ui, title: &str, scene: &Scene, limit: Option<f32>, series: Vec<Series>) {
    card(ui, title, |ui| {
        let colors = theme::series(ui.ctx());
        if series.len() > 1 {
            ui.horizontal(|ui| {
                for (Series { name, .. }, color) in series.iter().zip(colors) {
                    dot(ui, color);
                    ui.weak(*name);
                }
            });
        }
        let cursor = theme::color(ui.ctx(), ColorRole::Outline);
        still_plot(title).show(ui, |plot| {
            for (Series { name, points }, color) in series.into_iter().zip(colors) {
                plot.line(Line::new(name, PlotPoints::from(points)).color(color).width(LINE_WIDTH));
            }
            for limit in limit.into_iter().flat_map(|limit| [limit, -limit]) {
                plot.hline(HLine::new("limit", limit).color(theme::BAD));
            }
            plot.vline(VLine::new("time shown", scene.shown.time_s).color(cursor));
        });
    });
}

// Without the mouse, that scrolls the panel
fn still_plot(id: &str) -> Plot<'_> {
    Plot::new(id)
        .height(HEIGHT)
        .show_background(false)
        .show_axes(Vec2b::TRUE)
        .allow_drag(false)
        .allow_zoom(false)
        .allow_scroll(false)
        .allow_boxed_zoom(false)
        .x_grid_spacer(round_marks)
        .y_grid_spacer(round_marks)
        .x_axis_formatter(|mark, _| mark_label(mark))
        .y_axis_formatter(|mark, _| mark_label(mark))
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn marks_are_round_and_labelled_as_they_are() {
        let input = GridInput { bounds: (-0.1, 1.9), base_step_size: 0.0 };
        let labels: Vec<_> = round_marks(input).into_iter().map(mark_label).collect();
        assert_eq!(labels, ["0", "0.5", "1", "1.5"]);
    }
}
