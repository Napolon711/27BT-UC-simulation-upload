# 交接文档:RMUC2026→2027 策略导出与地形执行器(2026-11-27)

> **已被后续工作取代。** 当前物理行为和开放验收项见仓库根目录
> `HANDOFF_SIMULATION.md`；本文件里的旧下阶瞬移方案和旧通过结果已经失效。

接手者从这里开始。本工作区(`27BT-UC-simside`)是本轨道的全部产物所在地;
**决策代码工作区 `/home/chengdong/27BT-UC` 内不放任何本轨道文件**(该工作区里只有
用户自己的需求跟踪文档,见下)。当前状态:用户对最近一轮修改不满意,已下令
**停止修改**;接手后先读"用户裁决记录"与"开放问题",未经用户指不要动手。

## 1. 需求与设计文档(引用,不重复)

- 需求与进度(用户跟踪文档,位于决策工作区,只读引用):
  `/home/chengdong/27BT-UC/docs/simulation_strategy_validation_requirements_20261126.md`
- 设计与全部迭代日志(含每轮修了什么、证据):
  `27BT-UC-simside/docs/strategy_export_2027_from_2026_design.md`
- 2026 数据导出报告(分析侧工作区):
  `/home/chengdong/.zcode/workspace/default/RMUC-OfflineRL/exports/qdu_20261126/`

## 2. 用户裁决记录(逐条都要遵守)

1. **只导出 2027 策略**,不产出 2026 赛季策略;2026 移动回放只是核验手段。
2. 跨年映射:步兵3/4、哨兵直接映射;**重装←2026 工程**(性质类比:装配任务/慢速/上装配区);
   2026 英雄、大无人机为历史角色不映射;2027 空中系统无数据基础,保持舱内待机。
3. **不要无人机**:第一年没有攻击无人机,空中系统是摆设,双方阵容去槽位 6。
4. 青岛大学哨兵在代表局(1779582808860)是**故障态**;正常行为=own_low 高地旁巡逻、
   打高台上敌人。巡逻路线取自正常局 1779611369267。
5. **下台阶必须走台阶**,允许计时近似瞬移(现为:台顶 6 s 驻留 + 引擎 place 瞬移到底)。
6. 公路隧道**绕路等同走起伏**;过洞=洞心作途经点、全程折叠。
7. **执行器与策略分离**:驱动器+执行器统一接管双方移动,任何策略(含未来训练策略)
   接入即获得过洞/上台阶/不穿起伏能力;策略只发目标点与射击。
8. 仿真产物一律放 `27BT-UC-simside`,**不污染决策工作区**。
9. 已授权动引擎(加 dev place 接口);引擎是本地改版(上游 e70c1f0 + 既有本地改动)。
10. 命中率目标 10–30%(现在 17mm 2.0°/42mm 1.5° 散布,**未按目标精调**)。
11. 真实数据基线(613 局):前哨阵亡中位 162 s(p10 43 s);**基地 60 s 内首掉仅 2/613 局**
    (中位 245 s)——任何"开场秒拆"都是仿真失真。

## 3. 架构(现行)

- **策略 artifact v4**(`tools/strategy_validation/qdu2027/strategy.py`):路线驻点/巡逻环
  + 驻留逻辑 + 通用自瞄(aim_at/aim_pitch,热量与弹药门控),每槽位只输出
  `goal`(official 系,驻留时 None)与射击字段。沙箱打包 = `cat terrain_executor.py strategy.py`。
- **地形执行器**(`tools/strategy_validation/terrain_executor.py`,`TerrainLocomotor`):
  策略无关。过洞(入口对正→**全程折叠**→洞心→出口→展开;洞口 5 m 内纯直驶;接近段
  导航失败自动换折叠图)、上台阶(0.6 m/s 慢压+`climb:1`+纯轴向,车道漏斗导入)、
  下台阶(6 s 计时驻留→`teleport` 请求)、非重装屏蔽起伏(导航墙内缩 0.1+全框位置推离)、
  队内避让、脱困(角度倒车→横移)、**路程版看门狗**(12 s 累计路程<1.2 m 强制清腿)。
- **驱动器**(`run_exported_2027_match.py`):双队外控,统一经 `build_actions` 驱动双方
  ——己方读 strategy 的 goal,对方(rm_offline_rl)把其 move 向量转意图点;`pump_teleports`
  执行瞬移请求;复活(hp 0→正)清遗留腿;弹道散布、自由阵容(无槽位 6)在此设置。
- **引擎改动**(`rl_workspace/arena1_sim`,已重建):
  `simulation/src/lib.rs` 增 `Engine::teleport`(场界校验+按 training_scenario 同法重建物理),
  `simulation/src/main.rs` 增 `"place"` 协议分支,`rmuc_arena/engine.py` 增 `Match.place`。
  重建:`cargo build --release --manifest-path simulation/Cargo.toml`。
  注意这是 dev 接口,不属于公开比赛协议。
- 关键工程事实(探针实证,细节在设计文档):官方系↔引擎系 = **y 翻转**(双队通用);
  台阶攀爬必须显式 `climb` 动作+慢速;轮足在台缘唇边(x≈10.2 附近)与南坡有**下行物理硬锁**
  (0.6/1.9 m/s、climb、jump 全冻)——这就是下台阶用瞬移的原因;散布默认 0.3° 近乎全中。

## 4. 文件与运行索引(全在 27BT-UC-simside)

| 内容 | 路径 |
|---|---|
| 地形执行器 | `tools/strategy_validation/terrain_executor.py` |
| 2027 策略导出器(路线=代表局驻点,哨兵=巡逻局) | `tools/strategy_validation/export_qdu_2027_strategy.py` |
| 策略 artifact v4 + 数据 | `tools/strategy_validation/qdu2027/` |
| 对抗驱动器(双队执行器接管) | `tools/strategy_validation/run_exported_2027_match.py` |
| 地形通关测试(11 项) | `tools/strategy_validation/terrain_gauntlet.py`(结果 `gauntlet.json`) |
| 2026 移动回放/对照(早轨道) | `tools/strategy_validation/run_replay_match.py`、`compare_replay.py`、`make_match_report.py` |
| 对抗记录 game1–game18(含 match.replay) | `runs/qdu2027_vs_rm_offline_rl/` |
| 2026 回放对照记录 | `runs/strategy_validation_qdu_20261126/` |

复现命令(在 `27BT-UC-simside`,Python 用 `/home/chengdong/rl_workspace/.venv/bin/python`,
须能找到 `rl_workspace/arena1_sim` 与本目录,脚本内已写死路径):

```bash
# 1) 重新生成策略 artifact(需要 RMUC-OfflineRL 的代表局 replay json)
python3 tools/strategy_validation/export_qdu_2027_strategy.py \
  --db /home/chengdong/.zcode/workspace/default/RMUC-OfflineRL/dataset/rmuc_2026_region_dataset.sqlite \
  --replay /home/chengdong/.zcode/workspace/default/RMUC-OfflineRL/exports/qdu_20261126/replay_1779582808860.json \
  --out tools/strategy_validation/qdu2027
# 2) 地形通关测试(当前 11/11)
/home/chengdong/rl_workspace/.venv/bin/python tools/strategy_validation/terrain_gauntlet.py
# 3) 打一局(散布 2.0/1.5,无无人机,seed 42)
/home/chengdong/rl_workspace/.venv/bin/python tools/strategy_validation/run_exported_2027_match.py \
  --strategy tools/strategy_validation/qdu2027/strategy.py \
  --out runs/qdu2027_vs_rm_offline_rl/gameN --seed 42
```

**观战**:服务器可能还在 8931 端口跑(`pgrep -af "rmuc_arena serve"`;重启:
`cd /home/chengdong/rl_workspace/arena1_sim && .venv 的 python -m rmuc_arena serve --port 8931 --trusted-local`)。
"比赛记录"来自 `arena1_sim/.arena_data/arena.sqlite3` 的 `matches` 表,`replay_path`
指向 run 目录的 `match.replay`——注册新录像就是往该表 INSERT 一行(finished + meta + 路径)。
已注册:g4/g7/g12/g14/g16/g18(`qdu2027-v*-g*s42`)。

## 5. 当前状态(2026-11-27,停止修改时)

**已验证可用**(隔离测试 `terrain_gauntlet` 11/11;对抗中均有实证):
- 六洞双向真穿越(2–3 s/条,4 号折叠;蓝方经驱动器包装同样会过洞,单局最多三条);
- 上台阶双车道(5–6 s);下台阶=6 s 计时+瞬移(7 s);
- 非重装不穿起伏(核心区≈0;蓝 1 重装走起伏属例外);红 3 已能满台活动(g18 台上 414 s);
- 节奏:无无人机+散布下,前哨/基地可整局存活,伤害量级真实(g18 为 390:1055);
- 哨兵巡逻、重装工程先验路线、执行器/策略分离架构经对抗运行。

**用户不满/未解决**(接手优先级从这里来,证据在各 game 的 match_result.json):
- **对抗混沌下的楔住长尾**:每局仍有 1–2 台机器人楔住数分钟,且逐局转移
  (g16 红3→g17 红4 384 s→g18 红4 211 s,收敛但未除根)。看门狗救回大部分。
- **碰撞数仍高**(g18 为 651)。
- 蓝 7(不折叠哨兵)偶入起伏核心区(g18 11 s)。
- 命中率未按 10–30% 精调;信息抖动/延迟模型(需求第 5 条)完全未做。
- 执行器内 2027 地图几何(六洞坐标、台阶带、高台多边形)为硬编码,未配置化;
  且高台多边形与包围盒有出入(y≈8.7 处实测在多边形内却是地面高度,曾致误判,见设计文档)。
- 训练奖励适配层未开始(需求第 6 条:先验证执行器/行为,不训练)。

## 6. 边界(不可越)

- 决策工作区 `27BT-UC` 的转接桥、A/B/C 执行器、决策源码受用户保护,不得修改;
  本轨道文件也不得放入该工作区。
- 引擎 `rl_workspace/arena1_sim` 可改(已授权),但每次改动要重建并记录在设计文档;
  对手策略 `rm_offline_rl` 等 submissions 是别的轨道的产物,不修改,只经驱动器包装。
- 数据库与导出产物在 RMUC-OfflineRL 工作区,只读引用。

## 7. 建议接手方式(等用户指令,勿自行开工)

1. 先和用户确认优先项(长尾楔住 / 命中率精调 / 逐战队导出 / 信息抖动模型)。
2. 修长尾建议从"复现→定位→最小修复"循环开始:`terrain_gauntlet` 保持全绿为回归门槛,
   每局对抗用 `match_result.json` 的 traj 做冻结扫描(判据:存活且 20 s 位移<0.2 m;
   注意重装慢爬会误报)。
3. 用户要求的验证标准是"确定一点问题都没有再找我"——汇报前务必自查:双方每洞真穿
  (双侧对正点都到过)、上/下台阶、起伏核心零、无长冻结、节奏对照真实基线。

**Suggested skills**(接手会话可用):`diagnosing-bugs`(楔住长尾的复现-定位循环)、
`implement`(经用户确认后的修复实现)、`collaboration-loop`(如需与协调方对齐范围)。
