// The table seen from above, and what the mouse does on it

mod background;
mod camera;
mod mouse;
mod painter;

use super::scene::Scene;
use crate::mast::RealPami;
use crate::simulation::Command;
use background::Background;
use camera::{Camera, View};
use eframe::egui::{Key, Pos2, Rect, Response, Sense, Ui};
use mouse::{Mouse, Pointer};
use painter::{GHOST_OPACITY, TablePainter};

pub use mouse::Tool;

// What is drawn over the table
pub struct Layers {
    pub grid: bool,
    pub path: bool,
    pub trail: bool,
    pub zones: bool,
    // Wheel commands and velocity
    pub arrows: bool,
}

impl Default for Layers {
    fn default() -> Self {
        Self { grid: true, path: true, trail: true, zones: false, arrows: true }
    }
}

#[derive(Default)]
pub struct TableView {
    pub tool: Tool,
    pub layers: Layers,
    // The PAMI the bars and the tabs are about
    pub selected: usize,
    camera: Camera,
    mouse: Mouse,
    background: Background,
}

impl TableView {
    // free: where nothing floats over the table at zoom 1
    pub fn show(
        &mut self, ui: &mut Ui, free: Rect, scene: &Scene, real_pamis: &[RealPami],
    ) -> Option<Command> {
        let whole = ui.available_rect_before_wrap();
        let response = ui.allocate_rect(whole, Sense::click_and_drag());
        self.camera.follow_mouse(ui, &response, free);
        let view = self.camera.view(free);
        let pointer = pointer(ui, &response, view);
        let command = self.handle_mouse(ui, pointer.as_ref(), scene);
        let command = command.map(|command| self.keep_later_edits(command, scene));

        let painter = TablePainter::new(ui.painter().with_clip_rect(whole), view);
        self.draw(&painter, scene);
        for pami in real_pamis.iter().filter(|pami| pami.has_started) {
            painter.real_pami(pami.id, pami.pose);
        }
        if let Some(pointer) = &pointer {
            self.draw_pointer(ui, &painter, pointer, scene);
        }
        command
    }

    // Moving the obstacles of the past would undo what was done since: this only comes back to now
    fn keep_later_edits(&mut self, command: Command, scene: &Scene) -> Command {
        let now = scene.world.history().now();
        let is_edit = matches!(command, Command::SetObstacles(_));
        if !is_edit || scene.shown.time_s == now.time_s {
            return command;
        }
        self.mouse.cancel();
        Command::SetObstacles(now.obstacles.to_vec())
    }

    fn handle_mouse(
        &mut self, ui: &Ui, pointer: Option<&Pointer>, scene: &Scene,
    ) -> Option<Command> {
        if ui.input(|i| i.key_pressed(Key::Escape)) {
            self.tool = Tool::Drive;
            if let Some(command) = self.mouse.cancel() {
                return Some(command);
            }
        }
        let pointer = pointer?;
        let is_typing = ui.ctx().egui_wants_keyboard_input();
        if ui.input(|i| i.key_pressed(Key::R)) && !is_typing {
            return self.mouse.turn_stones(pointer, scene);
        }
        if pointer.is_pressed
            && pointer.is_hovering
            && let Some(robot) = mouse::robot_at(pointer, scene)
        {
            self.selected = robot;
        }
        self.mouse.follow(pointer, self.tool, scene)
    }

    fn draw(&mut self, painter: &TablePainter, scene: &Scene) {
        self.background.draw_artwork(painter);
        if self.layers.zones {
            painter.zones();
        }
        if self.layers.grid {
            let known = scene.robot().known_grid.as_ref();
            self.background.draw_grid(painter, known.unwrap_or(&scene.shown.grid));
        }
        scene.shown.obstacles.iter().for_each(|obstacle| painter.obstacle(obstacle));
        for index in 0..scene.shown.robots.len() {
            self.draw_robot(painter, scene, index);
        }
        painter.seen(scene.robot());
    }

    fn draw_robot(&self, painter: &TablePainter, scene: &Scene, index: usize) {
        let robot = &scene.shown.robots[index];
        if self.layers.trail {
            painter.trail(scene, index);
        }
        if self.layers.path {
            painter.path(robot);
        }
        if let Some(goal) = robot.goal {
            painter.goal(goal);
        }
        let painter = if robot.is_in_play() { painter } else { &painter.faded(GHOST_OPACITY) };
        painter.robot(robot.pose, robot.clearance_mm < 0.0);
        if scene.world.is_match() {
            painter.robot_number(robot, index == self.selected);
        }
        if self.layers.arrows {
            painter.arrows(robot);
        }
    }

    // What the mouse is on, or about to do
    fn draw_pointer(&self, ui: &Ui, painter: &TablePainter, pointer: &Pointer, scene: &Scene) {
        if let Some(index) = self.mouse.highlighted(pointer, scene) {
            painter.highlight(&scene.shown.obstacles[index]);
        }
        if let Some(ghost) = self.mouse.ghost(pointer, self.tool, scene) {
            painter.faded(GHOST_OPACITY).ghost(ghost);
        }
        if let Some(icon) = self.mouse.cursor(pointer, self.tool, scene) {
            ui.ctx().set_cursor_icon(icon);
        }
    }
}

fn pointer(ui: &Ui, response: &Response, view: View) -> Option<Pointer> {
    let (at, is_pressed, is_down): (Option<Pos2>, _, _) = ui.input(|i| {
        (i.pointer.interact_pos(), i.pointer.primary_pressed(), i.pointer.primary_down())
    });
    Some(Pointer {
        at: view.to_table(at?),
        mm_per_point: 1.0 / view.scale,
        is_hovering: response.hovered(),
        is_pressed,
        is_down,
        is_right_clicked: response.secondary_clicked(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::simulation::World;

    #[test]
    fn an_edit_of_the_past_keeps_the_later_ones() {
        let mut world = World::new();
        world.advance(10);
        world.execute(Command::SetObstacles(vec![]));
        for time_s in [0.0, 0.1] {
            let shown = world.history().at(time_s);
            let scene = Scene { world: &world, shown, selected: 0 };
            let edit = Command::SetObstacles(crate::firmware::TABLE.quarries.to_vec());
            let kept = TableView::default().keep_later_edits(edit, &scene);
            let Command::SetObstacles(obstacles) = kept else {
                panic!("not an edit");
            };
            let is_past = time_s == 0.0;
            assert_eq!(obstacles.is_empty(), is_past);
        }
    }
}
