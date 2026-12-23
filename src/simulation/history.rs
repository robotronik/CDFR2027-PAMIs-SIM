// Everything since the start, one snapshot per tick

use super::robot::RobotState;
use crate::firmware::Obstacle;
use crate::game::Score;
use std::rc::Rc;

#[derive(Clone)]
pub struct Snapshot {
    pub time_s: f32,
    // Of the move it belongs to
    pub move_start_s: f32,
    pub robots: Vec<RobotState>,
    pub obstacles: Rc<[Obstacle]>,
    // What the paths are planned on, one cost per tile
    pub grid: Rc<[u8]>,
    // If the match ended there. None in free drive
    pub score: Option<Score>,
}

// The last snapshot is now.
// shortcut: never trimmed, about 25 MB per 10 min of driving; drop the oldest if sessions get long
#[derive(Default)]
pub struct History(Vec<Snapshot>);

impl History {
    pub fn push(&mut self, now: Snapshot) {
        self.0.push(now);
    }

    // When a command changed something without the time passing
    pub fn replace_now(&mut self, now: Snapshot) {
        *self.0.last_mut().expect("the world records one when it begins") = now;
    }

    pub fn now(&self) -> &Snapshot {
        self.0.last().expect("the world records one when it begins")
    }

    pub fn at(&self, time_s: f32) -> &Snapshot {
        let after = self.0.partition_point(|snapshot| snapshot.time_s <= time_s);
        &self.0[after.saturating_sub(1)]
    }

    // All the snapshots of the move this one belongs to
    pub fn move_of(&self, shown: &Snapshot) -> &[Snapshot] {
        let start = self.0.partition_point(|s| s.move_start_s < shown.move_start_s);
        let end = self.0.partition_point(|s| s.move_start_s <= shown.move_start_s);
        &self.0[start..end]
    }
}
