// The rail on the left, and the tabs it opens

mod control;
mod match_tab;
mod pathfinding;
mod rail;
mod table;

pub use control::control;
pub use match_tab::match_tab;
pub use pathfinding::pathfinding;
pub use rail::{Tab, rail};
pub use table::{display, table};

#[cfg(test)]
mod tests;
