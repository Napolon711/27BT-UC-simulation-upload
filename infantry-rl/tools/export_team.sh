#!/bin/bash
# Batch-export national-level team strategies from the official 2026 dataset.
# Per school: pick the highest-movement WON game as representative, generate
# the replay json, run the simside exporter, then postprocess for liveliness.
# Usage: bash tools/export_team.sh [N_SCHOOLS=14]
set -euo pipefail
BUNDLE_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
W="$BUNDLE_ROOT/infantry-rl"
SIMSIDE="$BUNDLE_ROOT/simside"
ORL="${ORL_ROOT:-$BUNDLE_ROOT/external/RMUC-OfflineRL}"
DB="${RMUC_DATASET_DB:-$ORL/dataset/rmuc_2026_region_dataset.sqlite}"
ORL_PYTHON="${ORL_PYTHON:-$ORL/.venv-train/bin/python}"
N=${1:-14}
if [ ! -x "$ORL_PYTHON" ] || [ ! -f "$DB" ]; then
  echo "Set ORL_ROOT, ORL_PYTHON, or RMUC_DATASET_DB for the external official dataset/export checkout." >&2
  exit 2
fi
mkdir -p "$W/teams" "$W/tmp_exports"

"$ORL_PYTHON" - <<EOF > "$W/tmp_exports/schools.txt"
import sqlite3
con = sqlite3.connect('$DB')
cur = con.cursor()
rows = cur.execute("""
    select m.红方学校, count(*) w from matches m where m.胜方='红' group by 1
    union all
    select m.蓝方学校, count(*) w from matches m where m.胜方='蓝' group by 1
""").fetchall()
from collections import Counter
wins = Counter()
for s, w in rows:
    wins[s] += w
games = Counter()
for s, g in cur.execute("select 学校名, count(distinct game_id) from timeseries group by 1"):
    games[s] = g
ranked = sorted(((w, games.get(s, 0), s) for s, w in wins.items() if games.get(s, 0) >= 6), reverse=True)
for w, g, s in ranked[:$N]:
    print(s)
EOF

while IFS= read -r school; do
  [ -z "$school" ] && continue
  echo "== $school"
  gid=$("$ORL_PYTHON" - "$school" "$DB" <<'EOF'
import sqlite3, sys
school = sys.argv[1]
con = sqlite3.connect(sys.argv[2])
cur = con.cursor()
rows = cur.execute("""select m.game_id, m.红方学校, m.蓝方学校, m.胜方 from matches m
    where m.红方学校=? or m.蓝方学校=?""", (school, school)).fetchall()
best = None
for gid, red, blue, winner in rows:
    won = (winner == '红' and red == school) or (winner == '蓝' and blue == school)
    if not won:
        continue
    ids = ('3','4','7') if red == school else ('103','104','107')
    ts = cur.execute("select robot_id, sum(abs(x)+abs(y)) from timeseries where game_id=? group by robot_id", (gid,)).fetchall()
    mov = sum(s for rid, s in ts if str(rid) in ids)
    if best is None or mov > best[0]:
        best = (mov, gid)
print(best[1] if best else '')
EOF
)
  [ -z "$gid" ] && { echo "   无胜局，跳过"; continue; }
  cd "$ORL" && PYTHONPATH="$ORL" "$ORL_PYTHON" -m viz.team_strategy_export \
      --db "$DB" --school "$school" \
      --out "$W/tmp_exports/${school}" --replay-game "$gid" > /dev/null 2>&1 || { echo "   轨迹导出失败"; continue; }
  cd "$SIMSIDE"
  "$ORL_PYTHON" tools/strategy_validation/export_qdu_2027_strategy.py \
      --db "$DB" --replay "$W/tmp_exports/${school}/replay_${gid}.json" --school "$school" \
      --sentry-game "$gid" --out "$W/teams/${school}" > /dev/null 2>&1 || { echo "   策略导出失败"; continue; }
  python3 "$W/tools/postprocess_export.py" "$W/teams/${school}/strategy.py" > /dev/null
  echo "   -> teams/${school} (game $gid)"
done < "$W/tmp_exports/schools.txt"
echo "完成"
