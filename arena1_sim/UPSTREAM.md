# Arena Snapshot Provenance

- Upstream: `https://github.com/RM-Arena/Arena-1`
- Base revision: `e70c1f010edfd5d2b4454c6d5a21bee71c0baba4`
- Included local simulation patch: `779c203` (`Add folded sentry and wheel-legged step physics`)
- Local patch branch in the source checkout: `physics/step-climb-20261129`

Note: a few `codex` strings inside this snapshot (frontend model-name
detection, upstream CI branch names) come from the upstream revision itself
and are not related to this project. Do not edit them, or the snapshot stops
matching the patch commit.

This directory is a source snapshot for the parent simulation bundle. It has no
nested `.git` directory and is not a submodule. The patch commit was created in
a separate local worktree and was not pushed to the upstream Arena repository.
Only the 2773 design/rules, wheel-legged physics, and their Rust tests were
copied from that patch. Unrelated frontend changes and the developer placement
API were left out.

External read-only rule: `Jiu-xiao/rmsim` is strictly read-only (never
modify, never commit or push anything to it, never copy its code/fields/assets
into this bundle). Upstream `QDU-Robomaster/bsp-webots-autoaim` is likewise
never modified or pushed to.
