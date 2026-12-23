# PAMI simulator (CDFR 2027)

A desktop app that drives one PAMI on the 2027 table without the robot. It runs the BrainBoard's real pathfinding
([Brain](https://github.com/robotronik/CDFR2027-PAMIs-CODE-Brain)) and the ControlBoard's real control law
([Control](https://github.com/robotronik/CDFR2027-PAMIs-CODE-Control)) against a model of the motors, wheels and OTOS.

## Setup

You need stable Rust and a C++20 compiler. No ESP toolchain, no board. Clone the three repos side by side:

```
CDFR2027-PAMIs-CODE-Brain/
CDFR2027-PAMIs-CODE-Control/
CDFR2027-PAMIs-SIM/
```

If the firmware repos are elsewhere, set `BRAIN_DIR` and `CONTROL_DIR` to their paths.

## Run

```sh
cargo run --release              # the window
cargo run --release -- sweep     # rank gain sets
cargo test
```

## The window

A rail on the left opens four tabs. Click the open tab to hide it. Each tab is made of cards that fold. The rest is
the table. Over it: the PAMI's pose and speed, the target and the distance left, and the state (driving, arrived,
touching, no path, stopped).

| Tab | Content |
|-----|---------|
| Table | stable and moat shortcuts, exact start and target, reset or remove the obstacles, layers, light or dark |
| Pathfinding | pathfinding on or off, arrival, clearances, travel, target changes, speed and distance plots, path points |
| Control loop | gains, step metrics, x, y, θ error and wheel command plots |
| Robot | battery, motor speed and resistance, breakaway duty, backlash, mass, grip, wheel distance |

| Action | Effect |
|--------|--------|
| Click on the table | send the target. Keep dragging to aim its heading |
| Drag the PAMI | place it somewhere else |
| Drag an obstacle | move it, even while the PAMI drives |
| Pick a tool (stones, PAMI, main robot), then click | add one. Opponents are round: radius 111 mm (PAMI), 223 mm (main robot) |
| `R` | turn the stones under the mouse 90° (elsewhere: the next ones added) |
| `Esc` | cancel a drag, go back to the target tool |
| Right click on an obstacle | remove it |
| Wheel, middle drag | zoom, pan |
| Space | play or pause |

At the bottom: the tools, play/pause, restart the move, speed (0.25x to 2x) and a timeline.

- The history covers the current move. It starts again when you send a new target.
- The time stops by itself 2 s after the PAMI stops (after 60 s if it never does).
- Changing a gain replays the current move at once, up to the same time (8 s at most). Like the restart button, it
  starts from rest, with the obstacles where they are now: to compare gains, restart first if you sent the target
  while the PAMI was driving.
- With the pathfinding off, the control law gets the target itself. Use this to tune the gains.

## Metrics

Step response of x, y and θ, measured only with the pathfinding off.

| Metric | Meaning |
|--------|---------|
| rise | 10 % to 90 % of the step |
| settle | time after which the error stays inside the band: 2 % of the step, at least 2 mm / 1° |
| overshoot | how far past the target it went, in % of the step |
| ss error | mean absolute error over the last 0.5 s |
| osc | number of times the error changes sign |
| saturated | % of the time a wheel is at full duty |

An axis is **SETTLED** if it settles, **SLOW/OVERSHOOT** if it settles after more than 2 s or overshoots by more
than 20 %, and **NOT SETTLED** otherwise. The thresholds are consts at the top of `src/metrics.rs`.

## Robot model

The window, the tests and the sweep use the same simulation, stepped once per 20 kHz PWM period (50 µs).
The control law runs every 10 ms, like on the board. The pathfinding plans every 100 ms and its target arrives
60 ms after the pose was read.

- **Motors**: winding current under drive/brake PWM, back-EMF, the DRV8871 current limit, gear friction (a stopped
  wheel needs the *breakaway duty* to start) and backlash.
- **Wheels and robot**: mass, inertia, and wheels that slip past their grip.
- **OTOS**: the sensor's own Kalman filter, its noise and register resolution. The control law steers on this pose,
  and the metrics use it too.

Not modelled:

- Battery sag, OTOS scale errors, an uneven table.
- Contact: the PAMI goes through obstacles. A hit only shows as a negative clearance.
- Opponents don't move by themselves.

The defaults are in `Robot::default()` (`src/plant.rs`). Battery voltage, motor speed, wheel diameter and wheel
distance are known. The rest are **estimates** until measured on the robot. Once you measure one, put it there,
shrink its spread in `varied_robots` (`src/sweep.rs`) and run the sweep again. The firmware's gains were tuned on
this model, so they are only as good as those estimates.

## Sweep

`cargo run --release -- sweep` scores 420 gain sets on 20 robots that vary around the default one. Then it scores
the best 8 and the current gains (`*`) on 100 other robots. Lower cost is better: settling time, plus penalties for
overshoot, a wrong final pose and chatter while holding. Costs that differ by a few percent are a tie: the estimates
aren't that good.

## Credits

`assets/table_2027.png` is the official 2027 playmat, © Eurobot / Planète Sciences, rendered at 1 px/mm from
`table_FINALE_1.0.pdf` in [playmat.zip](https://www.eurobot.org/wp-content/uploads/2026/10/playmat.zip).
