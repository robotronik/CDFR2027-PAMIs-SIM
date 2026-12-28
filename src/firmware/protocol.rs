// The messages of the Brain's mastLink/protocol.hpp. They are sent as they are in memory, little-endian
// like the PC

use super::brain::{Point, Pose};
use std::sync::LazyLock;

pub const MAX_MAIN_ROBOTS: usize = 1;
pub const MAX_ALLY_PAMIS: usize = 3;
pub const MAX_STONES: usize = 30;

#[repr(C)]
#[derive(Clone, Copy)]
pub struct ReportMessage {
    pub version: u8,
    pub message_type: u8,
    pub pami_id: u8,
    pub has_started: u8,
    pub pose: Pose,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct StartMessage {
    pub version: u8,
    pub message_type: u8,
    pub team: u8,
    pub unused: u8,
    pub elapsed_ms: u32,
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct StoneMessage {
    pub pose: Pose,
    pub length: f32,
    pub width: f32,
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct TableMessage {
    pub version: u8,
    pub message_type: u8,
    pub ally_main_robot_count: u8,
    pub ally_pami_count: u8,
    pub opponent_count: u8,
    pub stone_count: u8,
    pub unused: [u8; 2],
    pub ally_main_robots: [Point; MAX_MAIN_ROBOTS],
    pub ally_pamis: [Point; MAX_ALLY_PAMIS],
    pub opponents: [Point; MAX_MAIN_ROBOTS],
    pub stones: [StoneMessage; MAX_STONES],
}

#[repr(C)]
pub struct Protocol {
    pub port: u16,
    pub version: u8,
    pub report_type: u8,
    pub start_type: u8,
    pub table_type: u8,
    pub blue_team: u8,
    report_size: usize,
    start_size: usize,
    table_size: usize,
    max_ally_main_robots: usize,
    max_ally_pamis: usize,
    max_stones: usize,
    pub max_age_ms: u64,
}

unsafe extern "C" {
    safe fn brainProtocol() -> Protocol;
}

// Panics if the messages above aren't the Brain's any more
pub static PROTOCOL: LazyLock<Protocol> = LazyLock::new(|| {
    let protocol = brainProtocol();
    assert_eq!(size_of::<ReportMessage>(), protocol.report_size);
    assert_eq!(size_of::<StartMessage>(), protocol.start_size);
    assert_eq!(size_of::<TableMessage>(), protocol.table_size);
    assert_eq!(MAX_MAIN_ROBOTS, protocol.max_ally_main_robots);
    assert_eq!(MAX_ALLY_PAMIS, protocol.max_ally_pamis);
    assert_eq!(MAX_STONES, protocol.max_stones);
    protocol
});
