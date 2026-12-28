use super::*;
use crate::simulation::{Command, World};
use crate::ui::scene::Scene;
use crate::ui::table::Layers;
use crate::ui::theme;
use eframe::egui::{Context, Rect, Ui, UiBuilder, pos2};

const PANEL: Rect = Rect::from_min_max(pos2(0.0, 0.0), pos2(324.0, 4000.0));
const FRAMES: usize = 3;

fn show_every_tab(ui: &mut Ui, scene: &Scene) {
    let commands = &mut vec![];
    table(ui, scene, commands);
    display(ui, &mut Layers::default(), &mut true);
    match_tab(ui, scene, &mut None, commands);
    pathfinding(ui, scene, commands);
    control(ui, scene, commands);
    assert!(commands.is_empty(), "a tab changes something by itself");
}

fn check_every_tab(world: &World) {
    let ctx = Context::default();
    theme::install(&ctx);
    theme::apply(&ctx, true);
    let history = world.history();
    for shown in [history.at(0.0), history.now()] {
        for _ in 0..FRAMES {
            let mut output = ctx.run_ui(Default::default(), |ui| {
                ui.scope_builder(UiBuilder::new().max_rect(PANEL), |ui| {
                    show_every_tab(ui, &Scene { world, shown, selected: 0 });
                    let width = ui.min_rect().width();
                    assert!(width <= PANEL.width(), "{width} wide");
                });
            });
            // Nothing uploads them here
            output.textures_delta.clear();
        }
    }
}

#[test]
fn every_tab_fits_the_panel_in_free_drive() {
    let mut world = World::new();
    check_every_tab(&world);
    world.advance(200);
    check_every_tab(&world);
    world.execute(Command::UsePathfinding(false));
    world.execute(Command::SetObstacles(vec![]));
    check_every_tab(&world);
}

#[test]
fn every_tab_fits_the_panel_in_a_match() {
    let mut world = World::new();
    world.execute(Command::StartMatch([true; 4]));
    check_every_tab(&world);
    let moat = crate::game::YELLOW_MOATS[0].center();
    world.execute(Command::PlaceRobot { robot: 0, pose: moat });
    world.advance(10_000);
    check_every_tab(&world);
}
