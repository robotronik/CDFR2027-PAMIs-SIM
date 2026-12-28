# PAMI simulator (CDFR 2027)

> [!CAUTION]
> # 🤖 ENTIRELY MADE BY AI! 🤖
> ## Modify at the risk of your own sanity

Simulator for the CDFR2027 SIMAs (PAMIs in French), written in Rust with [egui](https://github.com/emilk/egui).

![A PAMI driving to a moat](assets/screenshot.png)

It shows what the PAMIs do on the 2027 table, without the robots, with the real code of the boards:

- the pathfinding, the match logic, the lidar's object finder and the mast messages of the
  [Brain](https://github.com/robotronik/CDFR2027-PAMIs-CODE-Brain)
- the control law of the [Control](https://github.com/robotronik/CDFR2027-PAMIs-CODE-Control)

## Setup

You need stable Rust and a C++20 compiler. No ESP toolchain, no board. Clone the three repos side by side:

```sh
git clone -b feat/fusion https://github.com/robotronik/CDFR2027-PAMIs-CODE-Brain
git clone https://github.com/robotronik/CDFR2027-PAMIs-CODE-Control
git clone https://github.com/robotronik/CDFR2027-PAMIs-SIM
```

The Brain has to be on `feat/fusion` until that branch is merged.

If the firmware repos are elsewhere, set `BRAIN_DIR` and `CONTROL_DIR` to their paths.

```sh
cd CDFR2027-PAMIs-SIM
cargo run --release
cargo test
```

## Two modes

**Free drive**: one PAMI goes where you click, around every obstacle on the table. To try the pathfinding and the
control loop.

**Match** (in the Match tab): up to 4 PAMIs run the Brain's real logic for 100 s, and the PAMIs' points are counted.
Each one gets its role from `PAMI_CONFIGS`, and starts in a stable until its start pose there is filled in.

To try a role, write it in the Brain (`Attacker.cpp`, `Defender.cpp`), then `cargo run --release` again. Three limits:

- The simulator can't compile ESP-IDF includes (`esp_log.h`…), so keep them out of the roles.
- A clock read in a role is the PC's, not the simulated one.
- `waiting()` runs once, just before the start signal.

In a match a simulated PAMI only knows what the real one would: what the [mast](#simulated-mast) tells it and
what its [lidar](#lidar) sees.

### Score

| Rule | Points |
|------|--------|
| opposing moat with at least a part of a PAMI in it at the end | 5 each |
| a part of a PAMI out of its stable before 85 s | it is removed |
| still moving at 100 s | -50 |
| driving into an opponent | -30 |

Only the highest penalty counts, and the total is never negative. Dragging a PAMI puts it back in play and forgets its
penalties, until the match is over.

Not simulated: attacking an opposing PAMI, the balls, and everything the main robot scores.

## Lidar

A switch in the Table tab, for both modes. On at first.

- **On**: 500 rays, 10 times per second, given to the Brain's real `scan.cpp`, in the order of its lidar task:
  without the stones of the mast, what is left are the obstacles (yellow squares); without its robots too, the
  opposing PAMIs (blue squares). With the Brain's real emergency stop, the PAMI stops 300 mm
  from the side of an obstacle ahead. After 1 s, it takes it for parked and only stops for what is in the lane it
  is about to drive through. The squares are what the PAMI you follow sees.
- **Off**: like the real one without lidar data, it doesn't move.

The distances are off by 10 mm (standard deviation, 30 at most). No missed points, and the lidar is at the centre
of the PAMI (its mount offsets aren't measured yet). The PAMI's own pose is exact.

## Simulated mast

A switch in the Table tab, on at first. Every 100 ms, the simulated PAMIs get where the stones, the opposing main
robot and the other PAMIs were 150 ms before, the stones and main robot 9 mm off (standard deviation). Never the
opposing PAMIs: they have no tag. The noise, like the lidar's, comes from a fixed seed, so a match plays the same
way every time.

In a match, their paths avoid what they know this way, and the cost grid drawn is the one of the PAMI you follow.
In free drive, the path is planned on the exact table.

**Off**: they hear nothing more, but still start the match. After 500 ms, the lidar takes the stones for obstacles
and opposing PAMIs, so a PAMI often stops in front of them, or finds no path. Paths still avoid the last stones the
mast gave, or where they start if it never gave any.

## A real PAMI on the simulated table

The simulator can play the vision mast: the robot drives on your floor, and gets the simulated table.

1. In the Brain's menuconfig, set `MAST_HOST` to the address of this computer, and flash it.
2. Open UDP port 2027 in the firewall. Both have to be on the same Wi-Fi.
3. In the Match tab, turn on **Play the mast**. The PAMIs heard are listed there, and drawn as a green outline once
   they have started.

While a match plays, a PAMI that hasn't started gets the start signal. It also gets the stones, the main robot, and the
other PAMIs, simulated and real (a real one replaces the simulated one with the same number).

Limits:

- The team is always blue.
- After the start, the robot runs on its own clock: pausing or skipping to 85 s doesn't move it.
- The opposing PAMIs aren't sent: they have no tag, the real mast can't see them.
- A real PAMI gets the table as it is: no noise, no delay.
- A real PAMI isn't part of the simulated world: nothing hits it, and it isn't in the timeline.

## The window

Click a tab on the left to open it, and again to hide it. Over the table: the PAMI, its target and its state. In a
match, click a PAMI to follow it.

| Tab | Content |
|-----|---------|
| Table | start and target (a change starts the drive again from 0 s), lidar and mast, reset or remove the obstacles, what is drawn, light or dark |
| Match | mode, mast, time, score, players |
| Pathfinding | on or off, how the current move goes, speed, path points |
| Control loop | gains, errors and wheel commands |

| Action | Effect |
|--------|--------|
| Click on the table | send the target. Keep dragging to aim its heading (free drive) |
| Drag a PAMI or an obstacle | move it |
| Pick a tool (stones, PAMI, main robot), then click | add one. Opponents are round: radius 111 mm (PAMI), 223 mm (main robot) |
| `R` | turn the stones under the mouse 90° (elsewhere: the next ones added) |
| `Esc` | cancel a drag, go back to the target tool |
| Right click on an obstacle | remove it |
| Wheel, middle drag | zoom, pan |
| Space | play or pause |

- The time runs from the start. It only goes back to 0 with the restart button, the start and target of the Table
  tab, another mode or other players. A click on the table sends a new target without stopping the time.
- The timeline shows any moment again. Changing the obstacles there first comes back to now, and so does playing.
- In free drive, the time waits when nothing has moved for 2 s.
- A new gain acts at once, like on the robot.

## Simulated robot

Only what is known: a 7.4 V battery, 280 rpm at 6 V motors, 60 mm wheels at 67.25 mm. Each wheel gets to 63 % of a new
speed in 0.2 s. That time is an estimate (0.13 to 0.29 s from the parts), so use the simulator to see how the PAMI
behaves and tune the gains on the real one.

Not simulated: friction, slip, odometry errors, and collisions (a PAMI drives through things, and is shown as
*touching*). Opponents don't move by themselves.

## Credits

`assets/table_2027.png` is the official 2027 playmat, © Eurobot / Planète Sciences, rendered at 1 px/mm from
`table_FINALE_1.0.pdf` in [playmat.zip](https://www.eurobot.org/wp-content/uploads/2026/10/playmat.zip).
