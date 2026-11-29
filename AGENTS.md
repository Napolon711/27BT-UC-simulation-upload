# Agent Instructions

- This repository is a standalone simulation bundle. Keep all edits inside it.
- The protected production decision workspace is deliberately absent. Do not
  fetch or copy it into this repository.
- Treat old reports and handoffs as unverified history. Read
  `HANDOFF_SIMULATION.md`, then reproduce the relevant tests or simulation.
- For the wheel-legged stairs and tunnel work, use `arena1_sim/` and
  `simside/tools/strategy_validation/terrain_executor.py`. Keep physics,
  terrain traversal, and strategy behavior as separate checks.
- Start with the quick commands in `README.md`. A complete TDT match uses a
  420-second episode and can take several minutes of wall time.
- Team exports that require official 2026 SQLite data or the ROS interface
  simulation that requires a production checkout are optional integrations;
  do not assume those external files are present.
- This local preparation has not been pushed. Do not push or publish without a
  direct user instruction.
