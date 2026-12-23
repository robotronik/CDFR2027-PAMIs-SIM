// What the PAMIs score by themselves, rules E.4 and H.4

use super::table::{YELLOW_MOATS, Zone};
use crate::firmware::RobotPose;

pub const POINTS_PER_MOAT: i32 = 5;

// A PAMI still in the match when the time is up
#[derive(Clone, Copy)]
pub struct Finisher {
    pub pose: RobotPose,
    pub is_moving: bool,
    pub has_hit_an_opponent: bool,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Penalty {
    StillMoving,
    HitAnOpponent,
}

impl Penalty {
    pub fn points(self) -> i32 {
        match self {
            Self::StillMoving => 50,
            Self::HitAnOpponent => 30,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Score {
    pub moats: i32,
    // Only the highest one counts
    pub penalty: Option<Penalty>,
}

impl Score {
    pub fn of(finishers: &[Finisher]) -> Self {
        let is_occupied = |moat: &&Zone| finishers.iter().any(|f| moat.contains_part_of(f.pose));
        let penalty = if finishers.iter().any(|f| f.is_moving) {
            Some(Penalty::StillMoving)
        } else if finishers.iter().any(|f| f.has_hit_an_opponent) {
            Some(Penalty::HitAnOpponent)
        } else {
            None
        };
        Self { moats: YELLOW_MOATS.iter().filter(is_occupied).count() as i32, penalty }
    }

    pub fn moat_points(&self) -> i32 {
        self.moats * POINTS_PER_MOAT
    }

    // Never negative
    pub fn total(&self) -> i32 {
        (self.moat_points() - self.penalty.map_or(0, Penalty::points)).max(0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::game::BLUE_STABLES;

    fn still(pose: RobotPose) -> Finisher {
        Finisher { pose, is_moving: false, has_hit_an_opponent: false }
    }

    #[test]
    fn each_occupied_moat_counts_once() {
        let [top, middle, _] = YELLOW_MOATS.map(|moat| moat.center());
        let nearby = RobotPose { x: middle.x + 100.0, ..middle };
        assert_eq!(Score::of(&[]).total(), 0);
        assert_eq!(Score::of(&[still(BLUE_STABLES[0].center())]).total(), 0);
        assert_eq!(Score::of(&[still(top)]).total(), 5);
        assert_eq!(Score::of(&[still(middle), still(nearby)]).total(), 5);
        assert_eq!(Score::of(&YELLOW_MOATS.map(|moat| still(moat.center()))).total(), 15);
    }

    #[test]
    fn only_the_highest_penalty_counts_and_the_total_stays_positive() {
        let moving = Finisher { is_moving: true, ..still(YELLOW_MOATS[0].center()) };
        let clumsy = Finisher { has_hit_an_opponent: true, ..still(YELLOW_MOATS[1].center()) };
        assert_eq!(Score::of(&[clumsy]).penalty, Some(Penalty::HitAnOpponent));
        let score = Score::of(&[moving, clumsy]);
        assert_eq!(score.penalty, Some(Penalty::StillMoving));
        assert_eq!((score.moat_points(), score.total()), (10, 0));
    }
}
