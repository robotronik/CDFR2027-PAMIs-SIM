mod control_tab;
mod pathfinding_tab;
mod robot_tab;
mod table_tab;
mod table_view;
mod theme;
mod widgets;

use crate::firmware::robot_state::{RobotPose, wrap_angle};
use crate::simulation::{Config, Plan, Sample, Simulation};
use crate::table::{self, ARRIVED_MM, BLUE_STABLES, YELLOW_MOATS};
use eframe::egui::text::LayoutJob;
use eframe::egui::{
    self, Align, Align2, Area, CentralPanel, Color32, Context, FontSelection, Frame, Id, Key,
    Layout, Margin, Panel, Pos2, Rect, RichText, ScrollArea, Ui, WidgetText, vec2,
};
use egui_material3::tokens::{Elevation, TypeRole};
use egui_material3::{
    ColorRole, MaterialButton, MaterialIcon, MaterialIconButton, MaterialSlider, NavigationItem,
    NavigationRail,
};
use table_view::{Request, TableView, Tool};

const TABS: [(&str, &str); 4] =
    [("map", "Table"), ("route", "Pathfinding"), ("tune", "Control loop"), ("smart_toy", "Robot")];
const TOOLS: [(Tool, &str, &str); 4] = [
    (Tool::Drive, "near_me", "Send the PAMI: click, and keep dragging to aim its heading"),
    (Tool::Stones, "view_agenda", "Add stones: click. R turns them"),
    (Tool::Pami, "smart_toy", "Add an opponent PAMI: click"),
    (Tool::MainRobot, "precision_manufacturing", "Add an opponent main robot: click"),
];
const SPEEDS: [f32; 4] = [0.25, 0.5, 1.0, 2.0];

const RAIL_WIDTH: f32 = 96.0;
const PANEL_WIDTH: f32 = 350.0;
const BAR_HEIGHT: f32 = 48.0;
const SIDE_MARGIN: f32 = 16.0;
const GAP: f32 = 8.0;
// Kept free above and under the table for the bars
const BARS_MARGIN: f32 = BAR_HEIGHT + 2.0 * SIDE_MARGIN;
const VALUE_WIDTH: f32 = 42.0;
const STATUS_WIDTH: f32 = 56.0;
const SPEED_BUTTON_WIDTH: f32 = 64.0;
// Everything in the playback bar but its timeline
const PLAYBACK_BUTTONS_WIDTH: f32 = 250.0;
const MAX_TIMELINE_WIDTH: f32 = 400.0;
const SHORTEST_TIMELINE_S: f32 = 0.01;

// A new gain replays at most this much of the move, so the sliders stay smooth
const MAX_REPLAY_S: f32 = 8.0;
// The time stops once the PAMI has been still for this long. Not 0 mm: when it has arrived,
// the noise of the OTOS still makes it correct its position by up to 4 mm
const STILL_S: f32 = 2.0;
const STILL_MM: f32 = 5.0;
const STILL_DEGREES: f32 = 2.0;
// Or when it never settles, so the history doesn't grow forever
const MAX_MOVE_S: f32 = 60.0;
// A slow frame doesn't make the simulation jump
const MAX_FRAME_S: f32 = 0.1;

pub fn run() -> eframe::Result {
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size([1600.0, 900.0])
            .with_min_inner_size([1100.0, 600.0]),
        ..Default::default()
    };
    eframe::run_native(
        "PAMI simulator",
        options,
        Box::new(|cc| {
            theme::install(&cc.egui_ctx);
            Ok(Box::new(App::new(&cc.egui_ctx)))
        }),
    )
}

struct App {
    simulation: Simulation,
    table_view: TableView,
    tab: usize,
    is_panel_open: bool,
    is_dark: bool,
    is_playing: bool,
    // The simulated time stopped by itself, there is nothing more to see
    is_over: bool,
    // The move is over STILL_S after this at the earliest
    awake_since: f32,
    speed: usize,
    // Time in the move to look at. None: now
    past: Option<f32>,
}

impl App {
    fn new(ctx: &Context) -> Self {
        let is_dark = true;
        theme::apply(ctx, is_dark);
        Self {
            simulation: Simulation::new(default_config()),
            table_view: TableView::default(),
            tab: 0,
            is_panel_open: true,
            is_dark,
            is_playing: true,
            is_over: false,
            awake_since: 0.0,
            speed: 2,
            past: None,
        }
    }

    fn set_goal(&mut self, goal: RobotPose) {
        self.simulation.set_goal(goal);
        self.play();
    }

    // The move starts again from there
    fn place_robot(&mut self, start: RobotPose) {
        self.simulation = Simulation::new(Config { start, ..self.simulation.config().clone() });
        self.play();
    }

    fn set_obstacles(&mut self, obstacles: Vec<crate::brain::Obstacle>) {
        self.simulation.set_obstacles(obstacles);
        self.wake_up();
    }

    // Replays the current move up to now with other settings, to compare at once
    fn replay_with(&mut self, config: Config) {
        let elapsed = self.simulation.elapsed().min(MAX_REPLAY_S);
        self.simulation = Simulation::new(config);
        self.simulation.advance(elapsed as f64);
        self.past = None;
        self.awake_since = 0.0;
        self.is_over = false;
    }

    fn restart(&mut self) {
        self.place_robot(self.simulation.config().start);
    }

    fn play(&mut self) {
        self.is_playing = true;
        self.past = None;
        self.wake_up();
    }

    fn wake_up(&mut self) {
        self.is_over = false;
        self.awake_since = self.simulation.elapsed();
    }

    fn is_running(&self) -> bool {
        self.is_playing && !self.is_over
    }

    fn advance(&mut self, ctx: &Context) {
        if !self.is_running() {
            return;
        }
        let frame_s = ctx.input(|i| i.stable_dt).min(MAX_FRAME_S);
        self.simulation.advance((frame_s * SPEEDS[self.speed]) as f64);
        self.is_over = self.has_nothing_left_to_show();
        ctx.request_repaint();
    }

    fn has_nothing_left_to_show(&self) -> bool {
        let awake_s = self.simulation.elapsed() - self.awake_since;
        if awake_s > MAX_MOVE_S {
            return true;
        }
        let now = self.simulation.now();
        let is_still = |s: &Sample| {
            (s.pose.x - now.pose.x).hypot(s.pose.y - now.pose.y) < STILL_MM
                && wrap_angle(s.pose.theta - now.pose.theta).to_degrees().abs() < STILL_DEGREES
        };
        let latest = self.simulation.samples.iter().rev();
        awake_s > STILL_S && latest.take_while(|s| s.t > now.t - STILL_S).all(is_still)
    }

    // The sample drawn on the table
    fn shown(&self) -> Sample {
        let past = self.past.and_then(|t| {
            let samples = &self.simulation.samples;
            let index = samples.partition_point(|s| s.t <= t).saturating_sub(1);
            samples.get(index).copied()
        });
        past.unwrap_or_else(|| self.simulation.now())
    }

    // The Brain's latest path at that time
    fn plan_at(&self, t: f32) -> Option<&Plan> {
        let plans = &self.simulation.plans;
        plans[..plans.partition_point(|plan| plan.t <= t)].last()
    }

    // Text and colour of the state of the move
    fn status(&self, shown: &Sample) -> (&'static str, &'static str, Color32) {
        let goal = self.simulation.config().goal;
        let has_no_path = self.simulation.config().uses_pathfinding
            && self.plan_at(shown.t).is_some_and(|plan| plan.points.is_empty());
        if shown.clearance_mm < 0.0 {
            ("error", "touching", theme::BAD)
        } else if has_no_path {
            ("wrong_location", "no path", theme::BAD)
        } else if (goal.x - shown.pose.x).hypot(goal.y - shown.pose.y) < ARRIVED_MM {
            ("check_circle", "arrived", theme::GOOD)
        } else if self.is_over && self.past.is_none() {
            ("stop_circle", "stopped", theme::BAD)
        } else {
            ("near_me", "driving", theme::WARNING)
        }
    }

    fn tabs(&mut self, ui: &mut Ui) {
        const NONE: usize = usize::MAX;
        let mut selected = if self.is_panel_open { self.tab } else { NONE };
        let rail = Panel::left("rail").exact_size(RAIL_WIDTH).resizable(false).frame(Frame::new());
        rail.show(ui, |ui| {
            const SALT: &str = "rail";
            // The rail ignores a click on the open tab, that hides the panel here
            let open_tab = Id::unique(SALT).with(("navigation_rail_item", false, selected));
            let is_hiding = ui.ctx().read_response(open_tab).is_some_and(|tab| tab.clicked());
            let mut rail = NavigationRail::new(&mut selected).id_salt(SALT);
            for (icon, label) in TABS {
                rail = rail.item(NavigationItem::new(icon, label));
            }
            if ui.add(rail).changed() {
                self.is_panel_open = true;
                self.tab = selected;
            } else if is_hiding {
                self.is_panel_open = false;
            }
        });
        if !self.is_panel_open {
            return;
        }
        let fill = theme::color(ui.ctx(), ColorRole::SurfaceContainerLow);
        Panel::left("panel")
            .default_size(PANEL_WIDTH)
            .min_size(300.0)
            .frame(Frame::new().fill(fill).inner_margin(12.0))
            .show(ui, |ui| {
                ScrollArea::vertical().auto_shrink(false).show(ui, |ui| match self.tab {
                    0 => table_tab::show(self, ui),
                    1 => pathfinding_tab::show(self, ui),
                    2 => control_tab::show(self, ui),
                    _ => robot_tab::show(self, ui),
                });
            });
    }

    fn table(&mut self, ui: &mut Ui) {
        let shown = self.shown();
        let whole = ui.available_rect_before_wrap();
        let area = Rect::from_min_max(
            whole.min + vec2(SIDE_MARGIN, BARS_MARGIN),
            whole.max - vec2(SIDE_MARGIN, BARS_MARGIN),
        );
        let plans = &self.simulation.plans;
        let plan = plans[..plans.partition_point(|plan| plan.t <= shown.t)].last();
        match self.table_view.show(ui, area, &self.simulation, &shown, plan) {
            Some(Request::SetGoal(goal)) => self.set_goal(goal),
            Some(Request::PlaceRobot(pose)) => self.place_robot(pose),
            Some(Request::SetObstacles(obstacles)) => self.set_obstacles(obstacles),
            None => {}
        }
        self.pose_cards(ui, whole, &shown);
        self.tools_and_playback(ui, whole);
    }

    fn pose_cards(&self, ui: &mut Ui, whole: Rect, shown: &Sample) {
        let Sample { pose, vel, .. } = *shown;
        let goal = self.simulation.config().goal;
        let distance = (goal.x - pose.x).hypot(goal.y - pose.y);
        let (icon, status, status_color) = self.status(shown);
        let corner = whole.left_top() + vec2(SIDE_MARGIN, SIDE_MARGIN);
        let pami = floating(ui, "pami", whole, corner, Align2::LEFT_TOP, |ui| {
            ui.add(MaterialIcon::new("smart_toy")).on_hover_text("The PAMI");
            pose_values(ui, pose);
            value(ui, "mm/s", format!("{:.0}", vel.vx.hypot(vel.vy)));
        });
        let corner = pami.right_top() + vec2(GAP, 0.0);
        floating(ui, "target", whole, corner, Align2::LEFT_TOP, |ui| {
            ui.add(MaterialIcon::new("flag").color(theme::PLAN)).on_hover_text("Its target");
            pose_values(ui, goal);
            value(ui, "mm left", format!("{distance:.0}"));
            ui.add(MaterialIcon::new(icon).color(status_color));
            fixed_label(ui, STATUS_WIDTH, status);
        });
    }

    fn tools_and_playback(&mut self, ui: &mut Ui, whole: Rect) {
        let corner = whole.left_bottom() + vec2(SIDE_MARGIN, -SIDE_MARGIN);
        let tools = floating(ui, "tools", whole, corner, Align2::LEFT_BOTTOM, |ui| self.tools(ui));
        let corner = tools.right_bottom() + vec2(GAP, 0.0);
        let free_width = whole.right() - SIDE_MARGIN - corner.x;
        floating(ui, "playback", whole, corner, Align2::LEFT_BOTTOM, |ui| {
            self.playback(ui, (free_width - PLAYBACK_BUTTONS_WIDTH).min(MAX_TIMELINE_WIDTH));
        });
    }

    fn tools(&mut self, ui: &mut Ui) {
        for (tool, icon, help) in TOOLS {
            let mut is_selected = self.table_view.tool == tool;
            let button =
                MaterialIconButton::standard(icon).toggleable(&mut is_selected).label(help);
            if ui.add(button).on_hover_text(help).clicked() {
                self.table_view.tool = tool;
            }
        }
    }

    fn playback(&mut self, ui: &mut Ui, timeline_width: f32) {
        let (icon, help) = if self.is_running() {
            ("pause", "Pause (space)")
        } else {
            ("play_arrow", "Play (space)")
        };
        if ui.add(MaterialIconButton::filled(icon).label(help)).on_hover_text(help).clicked() {
            self.toggle_play();
        }
        let help = "Start this move again";
        if ui.add(MaterialIconButton::standard("replay").label(help)).on_hover_text(help).clicked()
        {
            self.restart();
        }
        let speed = MaterialButton::text(format!("{}x", SPEEDS[self.speed]))
            .min_size(vec2(SPEED_BUTTON_WIDTH, 0.0));
        if ui.add(speed).on_hover_text("Speed of the time").clicked() {
            self.speed = (self.speed + 1) % SPEEDS.len();
        }

        let elapsed = self.simulation.elapsed();
        let mut t = self.past.unwrap_or(elapsed);
        let timeline = MaterialSlider::new(&mut t, 0.0..=elapsed.max(SHORTEST_TIMELINE_S))
            .show_value(false)
            .width(timeline_width);
        if ui.add(timeline).changed() {
            self.is_playing = false;
            self.past = (t < elapsed).then_some(t);
        }
        value(ui, "seconds", format!("{t:.2}"));
    }

    fn toggle_play(&mut self) {
        if self.is_running() {
            self.is_playing = false;
        } else {
            self.play();
        }
    }
}

impl eframe::App for App {
    fn ui(&mut self, ui: &mut Ui, _frame: &mut eframe::Frame) {
        let ctx = ui.ctx().clone();
        self.advance(&ctx);
        if !ctx.egui_wants_keyboard_input() && ctx.input(|i| i.key_pressed(Key::Space)) {
            self.toggle_play();
        }
        self.tabs(ui);
        let fill = theme::color(&ctx, ColorRole::SurfaceContainerLowest);
        CentralPanel::default().frame(Frame::new().fill(fill)).show(ui, |ui| self.table(ui));
    }
}

fn default_config() -> Config {
    table::config(BLUE_STABLES[1].center(), YELLOW_MOATS[2].center())
}

// A bar that floats over the table, inside `bounds`. at: where its `anchor` corner goes
fn floating(
    ui: &mut Ui, id: &str, bounds: Rect, at: Pos2, anchor: Align2,
    add_contents: impl FnOnce(&mut Ui),
) -> Rect {
    let ctx = ui.ctx();
    let [shadow, _] = Elevation::Level2.shadows(theme::color(ctx, ColorRole::Shadow));
    let frame = Frame::new()
        .fill(theme::color(ctx, ColorRole::SurfaceContainer))
        .corner_radius(BAR_HEIGHT / 2.0)
        .inner_margin(Margin::symmetric(12, 0))
        .shadow(shadow);
    let area = Area::new(Id::unique(id)).fixed_pos(at).pivot(anchor).constrain_to(bounds);
    area.show(ctx, |ui| {
        frame.show(ui, |ui| {
            // Centres everything on the bar's height
            ui.spacing_mut().interact_size.y = BAR_HEIGHT;
            ui.spacing_mut().item_spacing.x = 6.0;
            ui.horizontal(add_contents);
        });
    })
    .response
    .rect
}

fn pose_values(ui: &mut Ui, pose: RobotPose) {
    let degrees = wrap_angle(pose.theta).to_degrees();
    for (name, number) in [("x mm", pose.x), ("y mm", pose.y), ("θ °", degrees)] {
        // Adding 0 turns -0 into 0
        value(ui, name, (number.round() + 0.0).to_string());
    }
}

// A small name above its value
fn value(ui: &mut Ui, name: &str, value: String) {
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
fn fixed_label(ui: &mut Ui, width: f32, text: impl Into<WidgetText>) {
    let size = vec2(width, BAR_HEIGHT);
    ui.allocate_ui_with_layout(size, Layout::left_to_right(Align::Center), |ui| {
        ui.set_min_size(size);
        ui.label(text);
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_time_stops_once_the_pami_has_arrived() {
        let mut app = App::new(&Context::default());
        app.simulation.advance(1.0);
        assert!(!app.has_nothing_left_to_show());
        app.simulation.advance(9.0);
        assert_eq!(app.status(&app.shown()).1, "arrived");
        assert!(app.has_nothing_left_to_show());
        app.set_goal(default_config().start);
        assert!(!app.has_nothing_left_to_show());
    }

    #[test]
    fn a_click_on_the_open_tab_hides_the_panel() {
        use egui::{Event, PointerButton::Primary, RawInput};
        const FIRST_TAB: Pos2 = Pos2::new(48.0, 66.0);
        let ctx = Context::default();
        theme::install(&ctx);
        let mut app = App::new(&ctx);
        let mut click = || {
            for pressed in [true, false] {
                let modifiers = Default::default();
                let button =
                    Event::PointerButton { pos: FIRST_TAB, button: Primary, pressed, modifiers };
                let events = vec![Event::PointerMoved(FIRST_TAB), button];
                let mut output =
                    ctx.run_ui(RawInput { events, ..Default::default() }, |ui| app.tabs(ui));
                output.textures_delta.clear();
            }
            app.is_panel_open
        };
        // Lays the tabs out first
        assert!(click());
        assert!(!click());
        assert!(click());
    }

    #[test]
    fn a_new_gain_replays_the_move_up_to_the_same_time() {
        let mut app = App::new(&Context::default());
        app.simulation.advance(1.5);
        let mut config = app.simulation.config().clone();
        config.params.kp /= 2.0;
        app.replay_with(config);
        assert!((app.simulation.elapsed() - 1.5).abs() < 0.01);
    }
}
