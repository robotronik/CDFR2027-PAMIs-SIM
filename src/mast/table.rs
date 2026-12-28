// What the mast knows of the simulated table, as the window last showed it

use crate::game::MATCH_S;
use crate::simulation::{MastImage, World};

#[derive(Default)]
pub struct Table {
    // None: no match runs
    pub elapsed_ms: Option<u32>,
    pub image: MastImage,
}

impl Table {
    // Exact and at once: the real PAMI's own sensors are noisy enough
    pub fn of(world: &World, is_playing: bool) -> Self {
        let now = world.history().now();
        let is_match_running = world.is_match() && is_playing && now.time_s < MATCH_S;
        Self {
            elapsed_ms: is_match_running.then(|| (now.time_s * 1000.0).round() as u32),
            image: MastImage::of(now, world.is_match()),
        }
    }
}
