use super::*;
use crate::simulation::World;
use std::f32::consts::FRAC_PI_2;

const EMPTY_SPOT: Pos2 = pos2(100.0, 200.0);

fn pointer(at: Pos2, is_down: bool) -> Pointer {
    Pointer {
        at,
        mm_per_point: 3.0,
        is_hovering: true,
        is_pressed: false,
        is_down,
        is_right_clicked: false,
    }
}

fn press(at: Pos2) -> Pointer {
    Pointer { is_pressed: true, ..pointer(at, true) }
}

// A window without the window: what the mouse asks is done at once
struct Table {
    world: World,
    mouse: Mouse,
    tool: Tool,
}

impl Table {
    fn new(tool: Tool) -> Self {
        Self { world: World::new(), mouse: Mouse::default(), tool }
    }

    fn follow(&mut self, pointer: Pointer) {
        let shown = self.world.history().now();
        let scene = Scene { world: &self.world, shown, selected: 0 };
        let command = self.mouse.follow(&pointer, self.tool, &scene);
        self.execute(command);
    }

    fn drag(&mut self, from: Pos2, to: Pos2) {
        self.follow(press(from));
        self.follow(pointer(to, true));
        self.follow(pointer(to, false));
    }

    fn execute(&mut self, command: Option<Command>) {
        if let Some(command) = command {
            self.world.execute(command);
        }
    }

    fn goal(&self) -> RobotPose {
        let Mode::FreeDrive(drive) = self.world.mode() else {
            panic!("not in free drive");
        };
        drive.goal
    }

    fn obstacles(&self) -> Vec<Obstacle> {
        self.world.history().now().obstacles.to_vec()
    }
}

#[test]
fn a_click_sends_the_goal_and_keeps_the_heading() {
    let mut table = Table::new(Tool::Drive);
    let theta = table.goal().theta;
    table.drag(EMPTY_SPOT, EMPTY_SPOT + vec2(10.0, 0.0));
    assert_eq!(table.goal(), pose_at(EMPTY_SPOT, theta));
}

#[test]
fn dragging_away_aims_the_heading() {
    let mut table = Table::new(Tool::Drive);
    table.drag(EMPTY_SPOT, EMPTY_SPOT + vec2(0.0, 500.0));
    assert_eq!(position(table.goal()), EMPTY_SPOT);
    assert!((table.goal().theta - FRAC_PI_2).abs() < 0.01);
}

#[test]
fn a_click_beside_the_table_or_in_a_match_does_nothing() {
    let mut table = Table::new(Tool::Drive);
    let goal = table.goal();
    let beside = pos2(TABLE.half_width + 100.0, 0.0);
    table.drag(beside, beside);
    assert_eq!(table.goal(), goal);

    table.world.execute(Command::StartMatch([true; 4]));
    table.drag(EMPTY_SPOT, EMPTY_SPOT);
    assert!(table.world.history().now().robots.iter().all(|robot| robot.goal.is_none()));
}

#[test]
fn a_dragged_pami_goes_there_once_released() {
    let mut table = Table::new(Tool::Drive);
    let start = position(table.world.history().now().robots[0].pose);
    table.follow(press(start));
    table.follow(pointer(EMPTY_SPOT, true));
    assert_eq!(position(table.world.history().now().robots[0].pose), start);
    table.follow(pointer(EMPTY_SPOT, false));
    assert_eq!(position(table.world.history().now().robots[0].pose), EMPTY_SPOT);
}

#[test]
fn stones_can_be_dragged_turned_and_removed() {
    let mut table = Table::new(Tool::Drive);
    let count = table.obstacles().len();
    let from = center_of(&table.obstacles()[0]);
    let to = from + vec2(100.0, 100.0);
    table.drag(from, to);
    assert_eq!(center_of(&table.obstacles()[0]), to);

    let shown = table.world.history().now();
    let scene = Scene { world: &table.world, shown, selected: 0 };
    let turn = table.mouse.turn_stones(&pointer(to, false), &scene);
    table.execute(turn);
    assert!(table.obstacles()[0].half_width > table.obstacles()[0].half_length);

    table.follow(Pointer { is_right_clicked: true, ..pointer(to, false) });
    assert_eq!(table.obstacles().len(), count - 1);
}

#[test]
fn a_right_click_during_a_drag_moves_nothing_else() {
    let mut table = Table::new(Tool::Drive);
    let others = table.obstacles()[1..].to_vec();
    let at = center_of(&table.obstacles()[0]);
    table.follow(press(at));
    table.follow(Pointer { is_right_clicked: true, ..pointer(at, true) });
    table.follow(pointer(EMPTY_SPOT, true));
    assert_eq!(table.obstacles(), others);
}

#[test]
fn escape_undoes_an_added_obstacle() {
    let mut table = Table::new(Tool::Pami);
    let before = table.obstacles();
    table.follow(press(EMPTY_SPOT));
    table.follow(pointer(EMPTY_SPOT + vec2(0.0, 300.0), true));
    assert_eq!(table.obstacles().len(), before.len() + 1);
    let undo = table.mouse.cancel();
    table.execute(undo);
    assert_eq!(table.obstacles(), before);
}

#[test]
fn a_pami_is_picked_before_the_stones_under_it() {
    let mut table = Table::new(Tool::Drive);
    let stones = table.obstacles();
    let at = center_of(&stones[0]);
    table.world.execute(Command::PlaceRobot { robot: 0, pose: pose_at(at, 0.0) });
    table.drag(at, EMPTY_SPOT);
    assert_eq!(table.obstacles(), stones);
    assert_eq!(position(table.world.history().now().robots[0].pose), EMPTY_SPOT);
}
