# RMUC Simulation Bundle

This repository contains the Arena simulation source snapshot, simulation-side
terrain tools, and exported team strategies needed to continue the TDT
simulation work on another computer. It contains no production decision code.

## First Run

Install Python 3.10+, `uv`, and Rust/Cargo. From the repository root:

```sh
cd arena1_sim
uv sync --locked
cargo build --locked --release --manifest-path simulation/Cargo.toml
cd ..
```

Run the focused regression tests:

```sh
uv run --project arena1_sim python -m unittest discover \
  -s terrain_sim/tests -p 'test_terrain_executor_acceptance.py'
uv run --project arena1_sim python strategy_sim/tools/test_tdt_strategy.py
```

Run the physical terrain gauntlet or a 420-second TDT mirror match:

```sh
uv run --project arena1_sim python terrain_sim/tools/terrain_gauntlet.py
uv run --project arena1_sim python strategy_sim/tools/run_tdt_match.py \
  --out strategy_sim/runs/tdt/local --seed 13
```

The TDT driver accepts `--probe-low-health` to begin red and blue infantry 3
at the pictured high point with 30% HP. Match artifacts go under `runs/`, which
is ignored by Git.

The desktop viewer is optional and additionally needs Node.js and Bun. These
headless simulations do not need the ROS decision workspace or a private
training dataset.

## Layout

Functional zones (each directory is an independent module; scripts locate the
engine and each other only through `simulation_paths.py`):

- `arena1_sim/`: Arena-1 engine snapshot plus the isolated local physics patch.
- `decision_sim/`: decision-integration simulation — the simulation side that
  lets an external decision stack drive the own sentry (lower-machine stand-in,
  ROS/PTY bridges, interface recording, six-tunnel acceptance, field
  calibration). Most entries here additionally need a local decision checkout.
- `strategy_sim/`: exported team strategies controlling the other robots —
  TDT 2027 strategy, team exports, match drivers, replay comparison, reports.
- `terrain_sim/`: shared terrain physics capability layer — the locomotion
  executor and the step/ramp/tunnel gauntlet; used by both zones above.
- `simulation_paths.py`: shared repository-relative paths; `ARENA_ROOT` can
  override the bundled engine directory.
- `HANDOFF_SIMULATION.md`: current status and known open validation items.

The root repository is the unit to clone. The `arena1_sim/` folder is not a Git
submodule and retains no upstream `.git` directory. Its upstream base and
included local patch are recorded in `arena1_sim/UPSTREAM.md`.

## External Read-Only Simulation Repositories

- `Jiu-xiao/rmsim` (private, RoboMaster 2027 full simulator): the upstream
  repository is **read-only** — never modify it, never commit, push, or
  submit anything to it. Local clones may be used and modified
  (owner-authorized, 2026-11-29), but nothing derived from rmsim may enter
  ANY of our repositories — public or private, this bundle included. All
  rmsim-side changes live only inside the local clone; never publish them,
  and never copy its code, fields, assets, or rule files anywhere else
  (GPL-2.0 / CC BY-NC-SA / private models).
- `QDU-Robomaster/bsp-webots-autoaim` (Apache-2.0): the upstream repository is
  never modified or pushed to; adaptations live in this bundle on top of local
  clones.

## Optional Integrations

The `decision_sim/` module (ROS interface simulator, executor probe, field
calibration) and `strategy_sim/tools/export_team.sh` also use a separate
production decision checkout or the RMUC-OfflineRL dataset. Those external
sources are not included. Set `DECISION_ROOT`, `DECISION_INSTALL`, and any
dataset paths explicitly before using those tools; the core TDT match and
terrain validation do not require them.

Generated matches, replays, caches, logs, Rust build output, and local Arena
databases are excluded. Do not treat the older `strategy_sim/STATUS.md` and
`strategy_sim/HANDOFF.md` as current acceptance evidence; use the root handoff.

No GitHub push has been made. The included Arena upstream license and strategy
data terms still apply; review redistribution rights before publishing the
bundle publicly.
