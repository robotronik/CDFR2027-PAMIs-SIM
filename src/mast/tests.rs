// Over a real socket. The offsets are those of protocol.hpp, written by hand: a wrong layout is caught

use super::*;
use crate::firmware::{Obstacle, TABLE};
use crate::game::{MAIN_ROBOT_RADIUS, PAMI_RADIUS};
use crate::simulation::Command;
use std::f32::consts::FRAC_PI_2;

const NO_ANSWER_WAIT: Duration = Duration::from_millis(100);

fn open() -> (Mast, UdpSocket) {
    let mast = Mast::open("127.0.0.1:0").unwrap();
    let pami = UdpSocket::bind("127.0.0.1:0").unwrap();
    pami.connect(mast.address()).unwrap();
    pami.set_read_timeout(Some(Duration::from_secs(1))).unwrap();
    (mast, pami)
}

fn report(id: u8, has_started: u8, [x, y, theta]: [f32; 3]) -> Vec<u8> {
    let pose = [x, y, theta].map(f32::to_le_bytes).concat();
    [&[1, 1, id, has_started][..], &pose].concat()
}

fn ask(pami: &UdpSocket, report: &[u8]) -> Vec<u8> {
    pami.send(report).unwrap();
    let mut buffer = [0; 1024];
    let size = pami.recv(&mut buffer).expect("an answer");
    buffer[..size].to_vec()
}

fn float(bytes: &[u8], at: usize) -> f32 {
    f32::from_le_bytes(bytes[at..at + 4].try_into().unwrap())
}

fn allies_of(table: &[u8]) -> Vec<(f32, f32)> {
    (0..usize::from(table[3]))
        .map(|i| (float(table, 16 + 8 * i), float(table, 20 + 8 * i)))
        .collect()
}

#[test]
fn a_running_match_answers_start_to_every_pami_at_first_then_until_it_has_started() {
    let (mast, pami) = open();
    let mut world = World::new();
    world.execute(Command::StartMatch([true; 4]));
    let assert_start = |has_started: u8, elapsed_ms: u32| {
        let start = ask(&pami, &report(2, has_started, [0.0; 3]));
        assert_eq!(start.len(), 8);
        assert_eq!(start[..3], [1, 2, 1]);
        assert_eq!(u32::from_le_bytes(start[4..8].try_into().unwrap()), elapsed_ms);
    };
    world.advance(150);
    mast.show(&world, true);
    assert_start(0, 1500);
    assert_start(1, 1500);
    world.advance(849);
    mast.show(&world, true);
    assert_start(1, 9990);
    world.advance(1);
    mast.show(&world, true);
    assert_start(0, 10_000);
    let table = ask(&pami, &report(2, 1, [0.0; 3]));
    assert_eq!((table.len(), table[..2].to_vec()), (648, vec![1, 3]));
    // The 3 other simulated PAMIs, no main robot
    assert_eq!((table[2], table[3], table[4]), (0, 3, 0));
}

#[test]
fn without_a_running_match_the_answer_is_the_table() {
    let (mast, pami) = open();
    let mut world = World::new();
    mast.show(&world, true);
    let table = ask(&pami, &report(1, 0, [0.0; 3]));
    assert_eq!((table.len(), table[1], table[3]), (648, 3, 0));
    assert_eq!(usize::from(table[5]), TABLE.quarries.len());
    world.execute(Command::StartMatch([true; 4]));
    mast.show(&world, false);
    assert_eq!(ask(&pami, &report(1, 0, [0.0; 3]))[1], 3, "paused");
    world.advance(20_000);
    mast.show(&world, true);
    assert_eq!(ask(&pami, &report(1, 0, [0.0; 3]))[1], 3, "over");
}

#[test]
fn only_the_other_real_pamis_that_have_started_are_sent() {
    let (mast, pami) = open();
    ask(&pami, &report(3, 1, [100.0, 200.0, 0.0]));
    ask(&pami, &report(4, 0, [300.0, 400.0, 0.0]));
    let table = ask(&pami, &report(1, 1, [500.0, 600.0, 0.0]));
    assert_eq!(allies_of(&table), [(100.0, 200.0)]);
    assert_eq!(mast.real_pamis().len(), 3);
    thread::sleep(Duration::from_millis(600));
    assert_eq!(allies_of(&ask(&pami, &report(1, 1, [0.0; 3]))), []);
}

#[test]
fn a_real_pami_replaces_the_simulated_one() {
    let (mast, pami) = open();
    let mut world = World::new();
    world.execute(Command::StartMatch([true, true, false, false]));
    world.advance(1000);
    mast.show(&world, true);
    ask(&pami, &report(2, 1, [100.0, 200.0, 0.0]));
    let simulated = world.history().now().robots[0].pose;
    let table = ask(&pami, &report(3, 1, [0.0; 3]));
    assert_eq!(allies_of(&table), [(simulated.x, simulated.y), (100.0, 200.0)]);
}

#[test]
fn bad_reports_get_no_answer() {
    let (mast, pami) = open();
    let good = report(1, 1, [0.0; 3]);
    let mut wrong_version = good.clone();
    wrong_version[0] = 2;
    let mut wrong_type = good.clone();
    wrong_type[1] = 3;
    let bad = [
        good[..15].to_vec(),
        [&good[..], &[0]].concat(),
        [0; 100].to_vec(),
        wrong_version,
        wrong_type,
        report(0, 1, [0.0; 3]),
        report(5, 1, [0.0; 3]),
        report(1, 1, [f32::NAN, 0.0, 0.0]),
        report(1, 1, [0.0, 0.0, f32::INFINITY]),
    ];
    pami.set_read_timeout(Some(NO_ANSWER_WAIT)).unwrap();
    for report in bad {
        pami.send(&report).unwrap();
        assert!(pami.recv(&mut [0; 1024]).is_err(), "answered {report:?}");
    }
    assert!(mast.real_pamis().is_empty());
}

#[test]
fn piles_are_sent_along_their_long_side_and_only_the_main_robot_as_opponent() {
    let (mast, pami) = open();
    let mut world = World::new();
    let mut turned = Obstacle::stones(10.0, 20.0);
    turned.turn();
    world.execute(Command::SetObstacles(vec![
        turned,
        Obstacle::stones(30.0, 40.0),
        Obstacle::robot(50.0, 60.0, PAMI_RADIUS),
        Obstacle::robot(70.0, 80.0, MAIN_ROBOT_RADIUS),
    ]));
    mast.show(&world, true);
    let table = ask(&pami, &report(1, 1, [0.0; 3]));
    assert_eq!((table[4], table[5]), (1, 2));
    assert_eq!((float(&table, 40), float(&table, 44)), (70.0, 80.0));
    let stone =
        |index: usize| [0, 4, 8, 12, 16].map(|field| float(&table, 48 + 20 * index + field));
    assert_eq!(stone(0), [10.0, 20.0, 0.0, 320.0, 110.0]);
    assert_eq!(stone(1), [30.0, 40.0, FRAC_PI_2, 320.0, 110.0]);
}
