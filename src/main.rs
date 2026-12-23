mod brain;
mod firmware;
mod gui;
mod metrics;
mod otos;
mod plant;
mod simulation;
mod sweep;
mod table;

fn main() -> eframe::Result {
    if std::env::args().nth(1).as_deref() == Some("sweep") {
        sweep::run();
        return Ok(());
    }
    gui::run()
}
