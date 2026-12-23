# AGENTS.md

Desktop simulator for the PAMI robots (Coupe de France de Robotique 2027, Robotronik). One PAMI on the table,
driven by the Brain's real pathfinding and the ControlBoard's real control law. Rust (egui) on the PC.
Human docs: [README.md](README.md). **Keep everything as simple as possible.**

## Build & test

```sh
cargo run --release              # the window
cargo run --release -- sweep     # rank gain sets
cargo test
```

The Brain and Control repos are cloned next to this one, or given by `BRAIN_DIR` and `CONTROL_DIR`.

## Architecture

- `build.rs`: compiles the Brain's `path.cpp` (through `src/brain.cpp`), includes the Control's `control_law.rs`
  and `robot_state.rs`.
- `src/simulation.rs`: `Simulation`, the only engine (window, sweep and tests).
- `src/brain.rs`, `brain.cpp`: FFI to the pathfinding: grid, path, `Obstacle`, planning period and latency.
- `src/firmware.rs`: the included ControlBoard modules.
- `src/table.rs`: zones, obstacle sizes, default `Config`, how well a drive went (`Trip`).
- `src/plant.rs`: `Robot` and its defaults, motor, wheel and robot physics.
- `src/otos.rs`: OTOS filter, noise and register resolution.
- `src/metrics.rs`: step-response metrics and their thresholds.
- `src/sweep.rs`: gain sweep.
- `src/gui/`: the window: app and layout, table view and mouse, one file per tab, theme, widgets.
- `assets/`: the playmat picture.

## Rules

- The firmware code is included by `build.rs`, never copied: fix it in its own repo.
- On screen, right is table y and down is table x.
- The sweep output must not change unless the physics or the control law did.
- Commit messages: `(type:) summary`. Don't commit `.claude/`.

## Code conventions

Same as the Control repo's `AGENTS.md`:
- Booleans read as a question, functions that wait say so.
- One job per function. Name each condition instead of chaining them. No bare numbers.
- Comments: only the non-obvious why, in one `//` line.
