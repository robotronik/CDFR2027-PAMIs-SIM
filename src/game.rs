// The 2027 rules: the table and the points

mod score;
mod table;

pub use score::{Finisher, POINTS_PER_MOAT, Penalty, Score};
pub use table::{
    ATTACK_START_S, BLUE_STABLES, MAIN_ROBOT_RADIUS, MATCH_S, PAMI_RADIUS, START_SLOTS,
    YELLOW_MOATS, Zone,
};
