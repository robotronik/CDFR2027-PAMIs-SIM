use super::playback::Playback;
use super::scene::Scene;
use super::table::TableView;
use super::tabs::Tab;
use super::toolbar::{self, floating_bar};
use super::widgets::BAR_HEIGHT;
use super::{tabs, theme};
use crate::mast::Mast;
use crate::simulation::{Command, World};
use eframe::egui::{self, Align2, CentralPanel, Context, Frame, Key, Panel, ScrollArea, Ui, vec2};
use egui_material3::ColorRole;
use std::io;
use std::time::Duration;

const PANEL_WIDTH: f32 = 350.0;
const MIN_PANEL_WIDTH: f32 = 300.0;
const PANEL_MARGIN: f32 = 12.0;
const SIDE_MARGIN: f32 = 16.0;
const BAR_GAP: f32 = 8.0;
// Kept free above and under the table for the bars
const BARS_MARGIN: f32 = BAR_HEIGHT + 2.0 * SIDE_MARGIN;
// So the real PAMIs move on the table, and the mast knows it, when nothing else does
const MAST_REPAINT: Duration = Duration::from_millis(50);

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
    world: World,
    playback: Playback,
    table: TableView,
    // None: the panel is hidden
    open_tab: Option<Tab>,
    is_dark: bool,
    // None: the switch is off
    mast: Option<io::Result<Mast>>,
}

impl App {
    fn new(ctx: &Context) -> Self {
        let is_dark = true;
        theme::apply(ctx, is_dark);
        Self {
            world: World::new(),
            playback: Playback::new(),
            table: TableView::default(),
            open_tab: Some(Tab::Table),
            is_dark,
            mast: None,
        }
    }

    fn execute(&mut self, command: Command) {
        match command {
            // Paused, the table can still be set up and the gains changed
            Command::SetObstacles(_)
            | Command::SetGains(_)
            | Command::UseLidar(_)
            | Command::UseMast(_) => {
                self.playback.go_to_now();
            }
            _ => self.playback.play(),
        }
        let changes_the_pamis = matches!(command, Command::StartMatch(_) | Command::DriveFreely);
        if changes_the_pamis {
            self.table.selected = 0;
        }
        self.world.execute(command);
    }

    fn show(&mut self, ui: &mut Ui) {
        let ctx = ui.ctx().clone();
        if !ctx.egui_wants_keyboard_input() && ctx.input(|i| i.key_pressed(Key::Space)) {
            self.playback.toggle();
        }
        self.let_time_pass(&ctx);
        let mut commands = vec![];
        tabs::rail(ui, &mut self.open_tab);
        self.panel(ui, &mut commands);
        let fill = theme::color(&ctx, ColorRole::SurfaceContainerLowest);
        CentralPanel::default()
            .frame(Frame::new().fill(fill))
            .show(ui, |ui| self.table_and_bars(ui, &mut commands));
        if !commands.is_empty() {
            ctx.request_repaint();
        }
        for command in commands {
            self.execute(command);
        }
        self.tell_the_mast(&ctx);
    }

    fn tell_the_mast(&self, ctx: &Context) {
        if let Some(Ok(mast)) = &self.mast {
            mast.show(&self.world, self.playback.is_playing());
            ctx.request_repaint_after(MAST_REPAINT);
        }
    }

    fn let_time_pass(&mut self, ctx: &Context) {
        if self.playback.is_playing() && !self.world.is_settled() {
            self.world.advance(self.playback.ticks_to_play(ctx));
            ctx.request_repaint();
        }
    }

    fn panel(&mut self, ui: &mut Ui, commands: &mut Vec<Command>) {
        let Some(tab) = self.open_tab else {
            return;
        };
        let scene = Scene {
            world: &self.world,
            shown: self.playback.shown(self.world.history()),
            selected: self.table.selected,
        };
        let fill = theme::color(ui.ctx(), ColorRole::SurfaceContainerLow);
        let panel = Panel::left("panel")
            .default_size(PANEL_WIDTH)
            .min_size(MIN_PANEL_WIDTH)
            .frame(Frame::new().fill(fill).inner_margin(PANEL_MARGIN));
        panel.show(ui, |ui| {
            ScrollArea::vertical().auto_shrink(false).show(ui, |ui| match tab {
                Tab::Table => {
                    tabs::table(ui, &scene, commands);
                    tabs::display(ui, &mut self.table.layers, &mut self.is_dark);
                }
                Tab::Match => tabs::match_tab(ui, &scene, &mut self.mast, commands),
                Tab::Pathfinding => tabs::pathfinding(ui, &scene, commands),
                Tab::Control => tabs::control(ui, &scene, commands),
            });
        });
    }

    // The bars first: the table takes all the room that is left
    fn table_and_bars(&mut self, ui: &mut Ui, commands: &mut Vec<Command>) {
        let scene = Scene {
            world: &self.world,
            shown: self.playback.shown(self.world.history()),
            selected: self.table.selected,
        };
        let whole = ui.available_rect_before_wrap();
        let gap = vec2(BAR_GAP, 0.0);

        let at = whole.left_top() + vec2(SIDE_MARGIN, SIDE_MARGIN);
        let pami = floating_bar(ui, "pami", at, Align2::LEFT_TOP, |ui| toolbar::pami(ui, &scene));
        let at = pami.right_top() + gap;
        floating_bar(ui, "target", at, Align2::LEFT_TOP, |ui| toolbar::target(ui, &scene));

        let at = whole.left_bottom() + vec2(SIDE_MARGIN, -SIDE_MARGIN);
        let tools = floating_bar(ui, "tools", at, Align2::LEFT_BOTTOM, |ui| {
            toolbar::tools(ui, &mut self.table.tool, self.world.is_match());
        });
        let at = tools.right_bottom() + gap;
        floating_bar(ui, "playback", at, Align2::LEFT_BOTTOM, |ui| {
            let free_width = whole.right() - SIDE_MARGIN - at.x;
            commands.extend(self.playback.show(ui, free_width, self.world.history().now().time_s));
        });

        let free = whole.shrink2(vec2(SIDE_MARGIN, BARS_MARGIN));
        let real_pamis = match &self.mast {
            Some(Ok(mast)) => mast.real_pamis(),
            _ => vec![],
        };
        commands.extend(self.table.show(ui, free, &scene, &real_pamis));
    }
}

impl eframe::App for App {
    fn ui(&mut self, ui: &mut Ui, _frame: &mut eframe::Frame) {
        self.show(ui);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use eframe::egui::{Event, Id, Modifiers, PointerButton, Pos2, RawInput, Rect, pos2};

    const WINDOW: Rect = Rect::from_min_max(Pos2::ZERO, pos2(1600.0, 900.0));

    // One frame of the whole window
    fn frame(ctx: &Context, app: &mut App, events: Vec<Event>) {
        let input = RawInput {
            screen_rect: Some(WINDOW),
            // The artwork is bigger than the headless default
            max_texture_side: Some(8192),
            events,
            ..Default::default()
        };
        ctx.run_ui(input, |ui| app.show(ui)).textures_delta.clear();
    }

    fn new_app() -> (Context, App) {
        let ctx = Context::default();
        theme::install(&ctx);
        let mut app = App::new(&ctx);
        frame(&ctx, &mut app, vec![]);
        frame(&ctx, &mut app, vec![]);
        (ctx, app)
    }

    #[test]
    fn every_bar_is_in_the_window_without_covering_another() {
        let (ctx, _) = new_app();
        let bars = ["pami", "target", "tools", "playback"].map(|id| {
            ctx.memory(|memory| memory.area_rect(Id::unique(id))).expect("the bar is shown")
        });
        for (index, bar) in bars.iter().enumerate() {
            assert!(WINDOW.contains_rect(*bar) && bar.width() > BAR_HEIGHT, "bar {index}: {bar}");
            assert!(bars[..index].iter().all(|other| !other.intersects(*bar)), "bar {index}");
        }
    }

    #[test]
    fn a_click_on_the_table_sends_the_pami_there() {
        let (ctx, mut app) = new_app();
        let old_goal = app.world.history().now().robots[0].goal;
        let at = pos2(1100.0, 450.0);
        for pressed in [true, false] {
            let (button, modifiers) = (PointerButton::Primary, Modifiers::NONE);
            let press = Event::PointerButton { pos: at, button, pressed, modifiers };
            frame(&ctx, &mut app, vec![Event::PointerMoved(at), press]);
        }
        app.world.advance(10);
        assert_ne!(app.world.history().now().robots[0].goal, old_goal);
    }
}
