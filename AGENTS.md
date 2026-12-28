# AGENTS.md

Desktop simulator for the PAMI robots (Coupe de France de Robotique 2027, Robotronik). Rust (egui) on the PC, around
the real code of the BrainBoard and the ControlBoard. Human docs: [README.md](README.md).

## Build & test

```sh
cargo run --release
cargo test
cargo clippy --all-targets -- -D warnings && cargo fmt --check
```

The Brain and Control repos are cloned next to this one, or given by `BRAIN_DIR` and `CONTROL_DIR`.

## Architecture

Four layers, and `mast` beside `ui`. Each one only uses those under it:

- `ui`: the window. It draws a `Snapshot` and sends `Command`s, and never changes the world otherwise.
  - `app.rs`: layout and command dispatch. `playback.rs`: the time. `toolbar.rs`: the floating bars.
  - `tabs/`: one file per tab. `table/`: `camera` (screen to mm), `mouse` (in mm only), `painter`, `background`.
- `mast`: plays the vision mast for real PAMIs over UDP, from the last table the window showed it. A thread answers;
  `table.rs`: the simulated table as messages, `message.rs`: from a report to its answer.
- `simulation`: no window code. `world.rs` has the time, the obstacles and the `Robot`s, and records a snapshot every
  10 ms in `history.rs`. `mode.rs`: free drive or match. `robot.rs`: Brain, control law and `body.rs` of one PAMI.
  `lidar.rs`: its rays. `mast_image.rs`: what the mast knows, for the simulated PAMIs and the real ones.
  `noise.rs`: sensor noise from a fixed seed, so a match replays. `referee.rs`: applies the rules during a match. `drive.rs`: how well a move went.
- `game`: the 2027 rules: `table.rs` (zones, sizes), `score.rs`.
- `firmware`: the boards' code. `build.rs` compiles the Brain's `path.cpp`, `scan.cpp`, `Pami.cpp`,
  `mastLink/protocol.cpp` and `components/logic` (all but `logicTask.cpp`) with `brain.cpp`, mirrors the mast messages
  (`protocol.rs`), and includes the Control's `control_law.rs` and `robot_state.rs`. `knowledge.rs`: from the lidar and
  the mast to the obstacles and the path.
  Some code copies what can't be compiled here, keep it in step:
  - `logicTask.cpp`: `Robot::decide` (`cycle`), `brainRunRole` (`readState`), `brainEmergencyStop` (`findDanger`).
  - `lidarTask.cpp`: `brainPublishObjects` (`publishObjects`).
  - `pathfinding.cpp`: `knownObjects`.

## Rules

- The firmware code is included, never copied: fix it in its own repo.
- A match shows the robot as it is. Don't give a PAMI information the real one doesn't have.
- No robot parameter that nobody measured, unless it is named and explained as an estimate.
- Table frame: mm from the centre, x across, y along. On screen, right is y and down is x.
- Commit messages: `(type:) summary`. Don't commit `.claude/`.

## Code style

Code a first-year member can read. When in doubt, the simpler version.

- Names say what a thing is, without a comment. Booleans read as a question.
- One job per function, about 30 lines at most. Name each condition instead of chaining them.
- About 250 lines per file, one subject each. `foo.rs` + `foo/` modules; the root file only has `mod`s and `pub use`,
  unless it is itself the subject (`ui/table.rs`).
- No bare numbers: name them.
- Comments: only the why the code can't show, in one line.
