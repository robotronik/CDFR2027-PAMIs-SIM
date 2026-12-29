// From the bytes of a report to the bytes of its answer

use super::{PAMI_IDS, RealPami, State};
use crate::firmware::{PROTOCOL, ReportMessage, RobotPose, StartMessage, TableMessage};
use std::time::Instant;
use std::{ptr, slice};

// After a false start, a PAMI says it has started: it must hear the new start too
const START_FOR_ALL_MS: u32 = 10_000;

// None: not a report, it gets no answer
pub fn answer(bytes: &[u8], state: &mut State) -> Option<Vec<u8>> {
    let report = read_report(bytes)?;
    let has_started = report.has_started != 0;
    let pose = RobotPose::from(report.pose);
    let pami = RealPami { id: report.pami_id, has_started, pose, heard_at: Instant::now() };
    state.real_pamis[usize::from(pami.id) - 1] = Some(pami);
    let is_start_for_all = state.table.elapsed_ms.is_some_and(|ms| ms < START_FOR_ALL_MS);
    Some(match state.table.elapsed_ms {
        Some(elapsed_ms) if !has_started || is_start_for_all => {
            bytes_of(&start_message(elapsed_ms))
        }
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

// A real PAMI takes the place of the simulated one with its id. Before its start, its pose means nothing
fn table_message(state: &State, asking: u8) -> TableMessage {
    let mut image = state.table.image.clone();
    for real in state.real_pamis() {
        image.pamis[usize::from(real.id) - 1] = real.has_started.then(|| real.pose.into());
    }
    image.message_for(asking)
}

fn bytes_of<T: Copy>(message: &T) -> Vec<u8> {
    let start = ptr::from_ref(message).cast::<u8>();
    // SAFETY: only used on the messages, that have no padding (their size is the C++ one)
    unsafe { slice::from_raw_parts(start, size_of::<T>()) }.to_vec()
}
