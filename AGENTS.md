# Agent Instructions

- This repository is a standalone simulation bundle. Keep all edits inside it.
- The protected production decision workspace is deliberately absent. Do not
  fetch or copy it into this repository.
- **External repository `Jiu-xiao/rmsim` is STRICTLY READ-ONLY.** Never modify
  any code in that repository, never commit, push, or submit anything to it,
  and never open pull requests against it. Access it by read-only cloning
  only. Its own license red lines (GPL-2.0-derived navigation code,
  CC BY-NC-SA field data, private vehicle models) additionally forbid copying
  ANY of its code, field meshes/data packages, rule files, or assets into this
  repository or any other public/open-source repository. Adapters, if ever
  needed, must live in this bundle and reference it externally.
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
