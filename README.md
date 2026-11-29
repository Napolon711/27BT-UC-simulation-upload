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
  -s simside/tests -p 'test_terrain_executor_acceptance.py'
uv run --project arena1_sim python infantry-rl/tools/test_tdt_strategy.py
```

Run the physical terrain gauntlet or a 420-second TDT mirror match:

```sh
uv run --project arena1_sim python simside/tools/strategy_validation/terrain_gauntlet.py
uv run --project arena1_sim python infantry-rl/tools/run_tdt_match.py \
  --out infantry-rl/runs/tdt/local --seed 13
```

The TDT driver accepts `--probe-low-health` to begin red and blue infantry 3
at the pictured high point with 30% HP. Match artifacts go under `runs/`, which
is ignored by Git.

The desktop viewer is optional and additionally needs Node.js and Bun. These
headless simulations do not need the ROS decision workspace or a private
training dataset.

## Layout

- `arena1_sim/`: Arena-1 source snapshot plus the isolated local physics patch.
- `simside/`: terrain executor, tunnel/stair gauntlet, validation tests, and
  simulation-side documentation.
- `infantry-rl/`: TDT 2027 strategy, route data, match driver, team exports, and
  evaluation tools.
- `simulation_paths.py`: shared repository-relative paths; `ARENA_ROOT` can
  override the bundled engine directory.
- `HANDOFF_SIMULATION.md`: current status and known open validation items.

The root repository is the unit to clone. The `arena1_sim/` folder is not a Git
submodule and retains no upstream `.git` directory. Its upstream base and
included local patch are recorded in `arena1_sim/UPSTREAM.md`.

## Optional Integrations

The ROS interface simulator, field calibration tools, and `tools/export_team.sh`
also use a separate production decision checkout or the RMUC-OfflineRL dataset.
Those external sources are not included. Set `DECISION_ROOT` and any dataset
paths explicitly before using those tools; the core TDT match and terrain
validation do not require them.

Generated matches, replays, caches, logs, Rust build output, and local Arena
databases are excluded. Do not treat the older `infantry-rl/STATUS.md` and
`infantry-rl/HANDOFF.md` as current acceptance evidence; use the root handoff.

No GitHub push has been made. The included Arena upstream license and strategy
data terms still apply; review redistribution rights before publishing the
bundle publicly.
