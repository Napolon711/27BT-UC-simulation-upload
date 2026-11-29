#!/usr/bin/env bash
set -euo pipefail
BUNDLE_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
exec uv run --project "$BUNDLE_ROOT/arena1_sim" python -m rmuc_arena serve "$@"
