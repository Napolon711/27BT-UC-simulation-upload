# 交接文档：强队策略导出与仿真行为复现（2026-11-27 深夜，交下一任 AI）

> **历史交接，状态已过期。** 当前目标、源码快照和实测缺口以仓库根目录
> [`HANDOFF_SIMULATION.md`](../HANDOFF_SIMULATION.md) 为准；本文中的“现行要求”
> 和“已验证可用”不得直接作为当前事实。

> 本工作区 `/home/chengdong/27BT-UC-infantry-rl`。前任会话在用户"停，整理好交其他 AI"
> 指令下收尾。**先读本文再动手**；本文含用户全部现行要求、已验证事实、未解问题与
> 精确线索。老历史见 STATUS.md（保留）与 PLAN.md（人口轨道旧方案，**已作废**）。

## 0. 用户现行要求（最高优先，逐条遵守）

1. **方向**：不用 IQL/BC。训练人口 = 官方数据导出的强队策略（"进全国赛的队伍都导
   出"，接口留好即可，**当前先把 TDT 一支弄好**）。
2. **行为标准**（用户原话）：过洞和上台阶**确定没问题**；TDT 一局**至少 30+ 次过洞**
   （官方数据实测 55 次）；**脱困次数接近零、一段 20s 停滞都不行**；不该有来回蹭；
   过洞"对正了过，能过不碰撞就行"，不要左右限制。
3. **随机组队**：哨兵训练环境里队友/对手每局**完全随机**选队（可同队），简单镜像不合理。
4. **接口预留**：哨兵接口对齐用户决策栈 `rl_action.hpp`（wire v1，18×int32：
   version/seq/goal/ammo/units/heal/posture/nav/target/length/waypoint[4]/
   target_type/target_id/fire/free_fire，见 27BT-UC/src/sentry_decide/include/）；
   批量 RL 用官方 CLI（`rmuc-arena env` / `arena-env-v1` JSONL 协议，
   https://rm-arena.github.io/Arena-1/guide/cli ——已含 VectorEnv、奖励、换边、jobs 批量）。
5. **边界**：`/home/chengdong/27BT-UC` 决策工作区**受保护只读**（rl_action.hpp 等只读参考）；
   simside（27BT-UC-simside）用户曾授权改 terrain_executor 与引擎（已有改动见 §3）；
   weilai 共享机已清空我们的产物与 crontab，勿再动。

## 1. 用户刚看过并否定的局（真相与本任最大教训）

用户看的回放 = `tdt-mirror-g7s7`（runs/tdt/game7，"活跃版"那场）。用户观察：
- **红 3 在一级台阶翻车躺了近一整局**；
- 轮腿没走公路隧道旁的台阶、没从中间上高地；
- 机器人在**前哨底座旁的犄角旮旯**卡死；全场"瞎逛"没跑动。

**关键教训（前任的指标造假）**：game7 报告的"红3 台上 326s"极可能是**翻倒车体的 z>0.5**
——**z 高度无法区分"站上台面"与"翻躺在台阶上"**。下一任的一切台面指标必须加
**直立过滤**（如 obs 机器人 upright/heading 字段或持续位移>阈值），否则全部结论作废。

## 2. 已验证可用的资产（直接继承）

| 资产 | 位置 | 说明 |
|---|---|---|
| 强队导出管线 | `tools/export_team.sh` | 选局(移动量最大胜局)→轨迹导出(ORL viz)→策略导出(simside exporter)→后处理；已导 **14 队** 于 `teams/`（东北大学/哈工大/华南农大/广工等，零失败） |
| 后处理器 | `tools/postprocess_export.py` | 驻留封顶 10s + 路点 45s 超时（原导出驻留总和 217s 零余量） |
| 随机组队对战器 | `tools/run_team_match.py` | 每局红蓝独立随机选队（可同队）、蓝方镜像适配、**哨兵 hook：--sentry-side/--sentry-policy 或 $SENTRY_POLICY**（v4 契约模块，接管槽位 7）、结果 results.jsonl |
| TDT 专局驱动 | `tools/run_tdt_match.py` | 红原样/蓝镜像，--debug 可逐帧 dump goal/leg |
| 锁点复现器 | `tools/lock_repro.py` | 四个实测死点的孤立复现（注意：起点要在 step 后读，duration 进引擎随机种子） |
| 分析器 | `tools/traj_scan.py` `tools/rhythm_check.py` | 冻结/过洞/节奏（**traj_scan 的隧道判定需换 §5 的干净口径**） |
| 官方数据 | ORL 工作区 sqlite（只读） | 613 局；TDT 代表局 1780229118301（真实过洞 55 次=3号19/4号14/哨兵11/工程11，3/4号高台驻留 290s/283s） |
| 引擎 | rl_workspace/arena1_sim | 已打补丁并重编译（§3）；**改后必须 `touch main.rs lib.rs && cargo build --release` 并核对二进制 mtime**（cargo 可能只重编 lib 不重链 bin） |

## 3. 当前补丁状态（逐条，含嫌疑标记）

### 引擎 simulation/src/physics.rs（已编译在靶）
- ✅ **保留**：通用脱困 terrain_unjam——commanded+grounded+水平速度<0.15 且**不在转向中**
  （heading 误差>0.35 不算卡）持续 1.2s → 0.9s 倒退+反向偏航+侧移 1.0（解除轮腿
  前向投影限制）。
- ⚠️ **头号嫌疑（下一任第一件事：验证后删除）**：**jam_climb 堵塞自动爬升**——堵塞
  1.2s 后自动触发现成 step-climb。机理风险：无漏斗对正的爬升会被台阶面杠杆**翻车**
  （引擎注释自述该杠杆效应），与用户看到的"红 3 一级台阶翻车整局"高度吻合但**未证实**
  （也可能翻车来自执行器爬腿本身）。**验证法**：关掉 jam_climb（改回 `a.climb > 0.0`
  条件）重编，跑 TDT 局看翻车是否消失；或加直立检测定位翻车时刻的事件序列。
- 根因背景：轮腿=两轮倒立摆，`desired = forward * desired.dot(&forward)` 只沿前向；
  顶住台阶/坡唇时前向翘离水平 → 驱动力消失 → 永久锁死（已由脱困兜底）。

### 执行器 simside tools/strategy_validation/terrain_executor.py
- ✅ 隧道：d>5 走**预对正点**（对正点沿洞轴外延 2.2m）；≤5 时**对正优先**（0.15rad
  门限：歪则先到对正点/原地转，直则直穿不停车）；全程折叠。gauntlet 11/11（六洞 2-3s）。
- ✅ 台阶漏斗：**已放开接近方向限制**（原 y∈5.2-10 门槛使南向接近不形成台阶腿）。
- ✅ on_deck 矩形内缩 0.3m 出台阶带（地面机器人处在带内不再被误判"已在台上"）。
- 历史：nav_arena 的 RAMP_WALLS 注入**实测无效**（图不吸收，疑 _prepare_chapter4
  墙体过滤/cell 索引），保留在代码里但别信它。

### 驱动器 tools/run_pop_match.py（被两个 runner import 的公共库）
- TRAP_ZONES 死区表存在但 **DISABLE_BYPASS=True 停用**（对正机制修复后反而挡洞口，
  game4 过洞归零实证）。stall_killer（8s 清腿）与 pump_teleports 被 runner 复用。

## 4. 未解问题清单（按优先级，全部有精确线索）

1. **P0 翻车**：见 §3 嫌疑标记。验证/修复后重测：红 3 必须直立上台（加直立过滤的指标），
   台阶旁/中间上高地都要出现。
2. **P0 台阶可靠性**：gauntlet 是单机理想接近；实战中 TDT 路点从各方向扑向台面，
   现象=不形成台阶腿→顶墙→(自动爬升→翻车?)。线索：_stair_leg 的 lane 计算、
   climb 配方（CLIMB_SPEED 0.6+纯轴向）要求、以及引擎 climb carry 的防杠杆分割。
3. **P1 导航图地形建模**（零停滞的根治）：执行器 navigate() 的图不认识台缘/坡带/
   公路墙/前哨底座角（引擎侧 arena['outposts'] 有底座坐标，_prepare_chapter4 已加
   底座 box——但犄角旮旯仍卡）。斜穿全场的对角线路段被夹在高台角+公路墙窄缝
   （game9-11 的 12 段冻结全来自此，与台阶隧道机制无关——三局逐字节一致的对照实验证实）。
   做法：把引擎 terrain 多边形（platform/ramp/bevel）转 nav 障碍并查清图为何不吸收
   手工矩形。
4. **P1 过洞量**：55 次/局 的差距主要在路线完成度（停滞吃掉行程）+ 可能的路点密度。
   修完 P0/P1 后用干净口径（§5）重测。
5. **P2 蓝方镜像适配**：镜像侧 3 号未复现高地驻留（对角线卡滞打断循环；修 P1 后复查）。
   run_team_match 的 side_act 已泛化，跑随机队验证。

## 5. 度量口径与工程陷阱（前任踩过的坑，勿重蹈）

- **台面指标必须直立过滤**（§1 教训）。
- 过洞统计：端点半径 1.5m 会漏大半（实测 1 vs 55），2.5m 会被洞口驻留灌水；推荐
  **洞轴线穿越**（位置序列跨过洞轴且在洞 y 带内）+ 折叠态确认。
- 引擎确定性：**duration 参与随机种子**（同 seed 不同 duration = 不同噪声实例）；
  改引擎后 cargo 重链问题（§2）；simside `__pycache__` 偶发不刷新（rm 后重跑）；
  place() 后首读位置是旧值（step 后再读）。
- 仿真墙钟 ≈ 实时的 1/3~1/8（负载相关）；观战服务器 `rmuc_arena serve --port 8931
  --trusted-local`，注册回放=往 arena.sqlite3 matches 表 INSERT（id/created_at/status/
  metadata/result/replay_path，对照既有行抄格式）。

## 6. 快速上手命令

```bash
# TDT 对局（红原样/蓝镜像）
cd /home/chengdong/27BT-UC-infantry-rl && /home/chengdong/rl_workspace/.venv/bin/python \
  tools/run_tdt_match.py --out runs/tdt/gameN --seed 7
# 随机组队 N 局（可挂哨兵）
... tools/run_team_match.py --games 4 --out runs/rt [--sentry-side red --sentry-policy /path/to/sentry.py]
# 地形回归（必须 11/11）
cd /home/chengdong/27BT-UC-simside && .../.venv/bin/python tools/strategy_validation/terrain_gauntlet.py
# 引擎重建（改 physics.rs 后）
cd /home/chengdong/rl_workspace/arena1_sim && touch simulation/src/main.rs simulation/src/lib.rs && \
  cargo build --release --manifest-path simulation/Cargo.toml
# 补导队伍
bash tools/export_team.sh [N]
```

## 7. 资产索引

- `teams/`：14 支强队策略（含 strategy.py+数据+说明）；`tdt2027/`：TDT 首版（同管线产物）。
- `runs/tdt/game1-11`：全部迭代证据（game7=用户否定局；game9-11=对角线对照实验三连）。
- `reports/`：tdt_physics_test.md（锁点清单）等；`archive/`：空备用。
- `tmp_exports/`：各队轨迹导出中间产物（含 replay_*.json，重导出可删）。
- 观战端已注册回放：tdt-mirror-g3s7（修复前对照）/ g5s7 / g7s7（用户否定局，留作基线）。
