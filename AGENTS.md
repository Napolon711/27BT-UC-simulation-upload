# Agent Instructions

- This repository is a standalone simulation bundle. Keep all edits inside it.
- The protected production decision workspace is deliberately absent. Do not
  fetch or copy it into this repository.
- **External repository `Jiu-xiao/rmsim` is READ-ONLY.** Never modify the
  repository itself, and never commit, push, or submit anything to it. Local
  clones MAY be used and modified (owner-authorized, 2026-11-29), provided
  everything derived from rmsim stays private: never publish it, and never
  copy its code, field meshes/data packages, rule files, or assets
  (GPL-2.0 / CC BY-NC-SA / private models) into this bundle or any public
  repository. rmsim-side adapters live in the private local clone, not in
  this bundle.
- The upstream `QDU-Robomaster/bsp-webots-autoaim` repository likewise stays
  untouched: never modify or push to the upstream; local clones may be adapted,
  with all adaptation code kept in this bundle.
- Treat old reports and handoffs as unverified history. Read
  `HANDOFF_SIMULATION.md`, then reproduce the relevant tests or simulation.
- For the wheel-legged stairs and tunnel work, use `arena1_sim/` and
  `terrain_sim/tools/terrain_executor.py`. Keep physics,
  terrain traversal, and strategy behavior as separate checks.
- Start with the quick commands in `README.md`. A complete TDT match uses a
  420-second episode and can take several minutes of wall time.
- Team exports that require official 2026 SQLite data or the ROS interface
  simulation that requires a production checkout are optional integrations;
  do not assume those external files are present.
- The simulation bundle is published at
  `git@github.com:Napolon711/27BT-UC-simulation-upload.git` (main). Do not
  push anywhere else or publish derived content without a direct user
  instruction.
