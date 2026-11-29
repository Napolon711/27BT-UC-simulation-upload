# strategy_sim — 他队策略导出与对局（控制其他机器人）

本模块收纳从官方数据导出的各队策略，以及在 Arena 引擎里用这些策略
驱动机器人打对局的工具。引擎在 `../arena1_sim`，地形运动层在
`../terrain_sim`。

## 组成

- `tdt2027/`：东北大学（TDT）2027 策略。保留官方源数据的停留时长与
  路线时间；步兵低血（35%）返己方补给、回血到 90% 后从保存的路线点
  恢复；错过时间窗按比赛时间追上当前阶段；哨兵巡逻循环。
- `teams/`：按 `tools/export_team.sh` 从官方 2026 数据集批量导出的
  14 支队伍策略。
- `tools/run_tdt_match.py`：TDT 镜像对局驱动（420s）；`--probe-low-health`
  从低血起点验证返补给/回血/路线恢复。
- `tools/run_team_match.py`、`run_pop_match.py`、`run_replay_match.py`、
  `compare_replay.py`、`make_match_report.py`：队伍对局、回放重放与报告。
- `tools/test_tdt_strategy.py`：策略状态回归（红蓝返补给、回血恢复、
  迟到追赶）。
- `tools/export_team.sh` + `export_qdu_2027_strategy.py` +
  `postprocess_export.py`：批量导出管线，需要外部 RMUC-OfflineRL
  checkout 与官方 SQLite 数据集（设 `ORL_ROOT`/`RMUC_DATASET_DB`）。
- `docs/`：2026→2027 策略导出设计与交接记录。
- `reports/`：历史分析报告（过时结论以根 HANDOFF 为准）。

## 快速验证

```sh
uv run --project ../arena1_sim python tools/test_tdt_strategy.py
uv run --project ../arena1_sim python tools/run_tdt_match.py \
  --out runs/tdt/local --seed 13
```

## 外部仓库禁令

- `Jiu-xiao/rmsim` **仓库本身只读**：严禁修改该仓库任何代码，严禁向其提交/推送任何内容。本机 clone 经所有者授权可拉取、使用、修改，但 rmsim 衍生成果**不进我们的任何仓库（私有的也不行）**，改动只留在它的本机 clone 里，不得公开；其代码、场地、资产严禁复制到任何地方。
- `QDU-Robomaster/bsp-webots-autoaim` 上游同样禁止修改与推送；适配代码只放本仓库。
