# Simulation Handoff

## Current Objective

Continue the TDT-style simulation work: verify wheel-legged infantry can climb
and descend the central highland and the red/blue high-point side stairs, cross
all tunnels while folded, and return to its own supply at low health before
resuming its saved route. Keep decision code outside this repository.

## Implemented

- `terrain_sim/tools/terrain_executor.py` has distinct
  transactions for central-highland descent and the side stairs shown in the
  user's image. Central and high-point descent use physical movement, not the
  development placement operation.
- `terrain_sim/tools/terrain_gauntlet.py` covers twelve tunnel
  directions, central highland ascent/descent, red/blue side-stair ascent and
  descent, both road steps, heavy road travel, and a sentry waypoint. Downhill
  cases now set their approach heading explicitly.
- `strategy_sim/tdt2027/strategy.py` carries the exported source timing and dwell
  durations, branches to the own supply at 35% HP, waits until 90% HP, and
  resumes the saved waypoint. Infantry do not wrap to the opening route; the
  sentry patrol repeats.
- The strategy exporter emits route schedules. Its postprocessor preserves
  dwell values unless an explicit experimental cap is supplied.
- `strategy_sim/tools/run_tdt_match.py --probe-low-health` is available to create
  a low-health starting probe and record each robot's policy mode and HP.

## Engine Snapshot

`arena1_sim/` is based on upstream `RM-Arena/Arena-1` commit
`e70c1f010edfd5d2b4454c6d5a21bee71c0baba4` and includes local physics patch
commit `779c203` in these five files:

- `config/rules.json`
- `scripts/robot_designs_2027.py`
- `simulation/src/physics.rs`
- `simulation/src/season2027_tests.rs`
- `simulation/src/tests.rs`

The patch adds the local folding 2773 sentry model, wheel-legged unjamming and
climb-alignment checks, and physics regression coverage. The standalone
developer `place` API and unrelated local frontend changes were not included.
The patch commit exists only in the other machine's original Arena checkout;
this repository contains a source snapshot, not a submodule or Git history.

## Verification

The most recent complete run before packaging found:

- TDT strategy unit tests: 4/4 passed.
- Focused physical stair tests: 2/2 passed for central descent and both sides
  of the high-point stairs in both directions.
- Terrain executor suite: 48/49 passed. The sole failure was an old exact
  floating-point comparison at the central-side staging coordinate. The
  packaged test now uses a tolerance.
- Terrain gauntlet: 21/23 before direction-correct downhill initial headings
  were added. All 12 tunnel directions produced folded `tunnel_through`
  events. Central descent and blue high-point descent timed out with the
  gauntlet's default heading; aligned physical tests passed. The gauntlet has
  been corrected to initialize those downhill headings but has not yet been
  rerun after that correction.
- The low-health full-match probe has not been run.
- No simulation process is running. No GitHub push was made.

Run the quick tests and all 23 gauntlet cases using the commands in `README.md`
before treating the package as accepted. Then run the low-health TDT probe and
verify both HP recovery and route resumption in the recorded trace.

## Scope Notes

- `Jiu-xiao/rmsim`（外部私有仿真仓库）**仓库本身只读**：严禁修改该仓库的任何代码，严禁向其提交、推送任何内容。本机 clone 经仓库所有者授权（2026-11-29）可以拉取、使用和修改，但 rmsim 的一切衍生成果**不进我们的任何仓库（私有的也不行）**：改动只保留在它的本机 clone 里，不得公开；其 GPL-2.0 导航代码、CC BY-NC-SA 场地数据与私有车型资产严禁复制到任何地方。

The ROS bridge/interface tools and the batch team exporter are retained as
optional historical integrations. They require a separate decision checkout,
official dataset, or RMUC-OfflineRL checkout and are not needed for the core
TDT/terrain workflow. The large historical `runs/`, cache, replay, and
`tmp_exports/` directories were omitted. `strategy_sim/HANDOFF.md`, `PLAN.md`,
and `STATUS.md` contain older, sometimes superseded claims; this file is the
current handoff.
