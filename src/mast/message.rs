// From the bytes of a report to the bytes of its answer

use super::{PAMI_IDS, RealPami, State};
use crate::firmware::{
    MAX_ALLY_PAMIS, PROTOCOL, Point, ReportMessage, RobotPose, StartMessage, TableMessage,
};
use std::time::Instant;
use std::{ptr, slice};

// None: not a report, it gets no answer
pub fn answer(bytes: &[u8], state: &mut State) -> Option<Vec<u8>> {
    let report = read_report(bytes)?;
    let has_started = report.has_started != 0;
    let pose = RobotPose::from(report.pose);
    let pami = RealPami { id: report.pami_id, has_started, pose, heard_at: Instant::now() };
    state.real_pamis[usize::from(pami.id) - 1] = Some(pami);
    Some(match state.table.elapsed_ms {
        Some(elapsed_ms) if !has_started => bytes_of(&start_message(elapsed_ms)),
        _ => bytes_of(&table_message(state, pami.id)),
    })
}

fn read_report(bytes: &[u8]) -> Option<ReportMessage> {
    if bytes.len() != size_of::<ReportMessage>() {
        return None;
    }
    // SAFETY: the size of a report, and any bytes make one: it only has integers and floats
    let report: ReportMessage = unsafe { ptr::read_unaligned(bytes.as_ptr().cast()) };
    let is_ours = report.version == PROTOCOL.version && report.message_type == PROTOCOL.report_type;
    let is_a_pami = (1..=PAMI_IDS).contains(&usize::from(report.pami_id));
    let RobotPose { x, y, theta } = report.pose.into();
    let is_finite = x.is_finite() && y.is_finite() && theta.is_finite();
    (is_ours && is_a_pami && is_finite).then_some(report)
}

fn start_message(elapsed_ms: u32) -> StartMessage {
    StartMessage {
        version: PROTOCOL.version,
        message_type: PROTOCOL.start_type,
        team: PROTOCOL.blue_team,
        unused: 0,
        elapsed_ms,
    }
}

fn table_message(state: &State, asking: u8) -> TableMessage {
    let mut message = TableMessage {
        version: PROTOCOL.version,
        message_type: PROTOCOL.table_type,
        ..Default::default()
    };
    for (slot, ally) in message.ally_pamis.iter_mut().zip(allies(state, asking)) {
        *slot = ally;
        message.ally_pami_count += 1;
    }
    if let Some(opponent) = state.table.opponent {
        message.opponents[0] = opponent;
        message.opponent_count = 1;
    }
    for (slot, &stone) in message.stones.iter_mut().zip(&state.table.stones) {
        *slot = stone;
        message.stone_count += 1;
    }
    message
}

// A real PAMI takes the place of the simulated one with its id. Before its start, its pose means nothing
fn allies(state: &State, asking: u8) -> impl Iterator<Item = Point> {
    let mut pamis = state.table.simulated_pamis;
    for real in state.real_pamis() {
        pamis[usize::from(real.id) - 1] = real.has_started.then(|| real.pose.into());
    }
    pamis[usize::from(asking) - 1] = None;
    pamis.into_iter().flatten().take(MAX_ALLY_PAMIS)
}

fn bytes_of<T: Copy>(message: &T) -> Vec<u8> {
    let start = ptr::from_ref(message).cast::<u8>();
    // SAFETY: only used on the messages, that have no padding (their size is the C++ one)
    unsafe { slice::from_raw_parts(start, size_of::<T>()) }.to_vec()
}
