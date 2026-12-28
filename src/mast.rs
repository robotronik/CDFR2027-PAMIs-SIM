// Plays the vision mast for the real PAMIs: a thread answers each of their reports over UDP, from what
// the window last showed it of the table

mod message;
mod table;

use crate::firmware::{PLAYER_COUNT, PROTOCOL, RobotPose};
use crate::simulation::World;
use std::io;
use std::net::{SocketAddr, ToSocketAddrs, UdpSocket};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};
use table::Table;

// How long the thread can take to see that it has to stop
const STOP_CHECK: Duration = Duration::from_millis(100);
// More than any report: a longer datagram is cut there, and still has the wrong size
const BUFFER_BYTES: usize = 64;
const PAMI_IDS: usize = PLAYER_COUNT;

// What a real PAMI last said
#[derive(Clone, Copy)]
pub struct RealPami {
    pub id: u8,
    pub has_started: bool,
    // In the table frame only once it has started
    pub pose: RobotPose,
    heard_at: Instant,
}

#[derive(Default)]
struct State {
    table: Table,
    // By id, from 1
    real_pamis: [Option<RealPami>; PAMI_IDS],
}

impl State {
    // The ones heard lately
    fn real_pamis(&self) -> impl Iterator<Item = RealPami> {
        let max_age = Duration::from_millis(PROTOCOL.max_age_ms);
        let heard = self.real_pamis.iter().flatten().copied();
        heard.filter(move |pami| pami.heard_at.elapsed() < max_age)
    }
}

// Dropping it stops the thread and frees the port
pub struct Mast {
    state: Arc<Mutex<State>>,
    is_stopping: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
    address: SocketAddr,
}

impl Mast {
    pub fn open(address: impl ToSocketAddrs) -> io::Result<Self> {
        let socket = UdpSocket::bind(address)?;
        socket.set_read_timeout(Some(STOP_CHECK))?;
        let address = socket.local_addr()?;
        let state = Arc::new(Mutex::new(State::default()));
        let is_stopping = Arc::new(AtomicBool::new(false));
        let thread = thread::spawn({
            let (state, is_stopping) = (state.clone(), is_stopping.clone());
            move || serve(&socket, &state, &is_stopping)
        });
        Ok(Self { state, is_stopping, thread: Some(thread), address })
    }

    #[cfg(test)]
    pub fn address(&self) -> SocketAddr {
        self.address
    }

    pub fn port(&self) -> u16 {
        self.address.port()
    }

    pub fn show(&self, world: &World, is_playing: bool) {
        let table = Table::of(world, is_playing);
        self.state.lock().unwrap().table = table;
    }

    pub fn real_pamis(&self) -> Vec<RealPami> {
        self.state.lock().unwrap().real_pamis().collect()
    }
}

impl Drop for Mast {
    fn drop(&mut self) {
        self.is_stopping.store(true, Ordering::Relaxed);
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}

fn serve(socket: &UdpSocket, state: &Mutex<State>, is_stopping: &AtomicBool) {
    let mut buffer = [0; BUFFER_BYTES];
    while !is_stopping.load(Ordering::Relaxed) {
        // An error is the timeout
        let Ok((size, from)) = socket.recv_from(&mut buffer) else {
            continue;
        };
        let answer = message::answer(&buffer[..size], &mut state.lock().unwrap());
        if let Some(answer) = answer {
            // A lost answer: the PAMI asks again in 100 ms
            let _ = socket.send_to(&answer, from);
        }
    }
}

#[cfg(test)]
mod tests;
