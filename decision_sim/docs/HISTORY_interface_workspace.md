# 历史记录：仿真接口工作区（整理前原文）

> 本文是 2026-11 打包整理前的原文快照，其中绝对路径与旧验收结论仅作追溯，
> 当前入口以本模块 README 与仓库根 README 为准。
> 当前可独立复现的 Arena/TDT 仿真命令和依赖见仓库根目录 `README.md` 与
> `HANDOFF_SIMULATION.md`。本文后续主要描述需要外接决策工程与 ROS 2 的旧接口联调；
> 其中的本机绝对路径、旧结果和旧验收结论不适用于干净克隆。

> 2026-11-25 当前 A/B/C 的单次执行器适配入口与交接任务见 [tools/executor_sim/README.md](tools/executor_sim/README.md)。本次未运行仿真，未生成24例套件。下文旧启动器/协议/坐标描述保留作历史记录，不作为当前生产执行器验收入口。

本目录不随车上。决策和训练共用一份物理引擎：`/home/chengdong/rl_workspace/arena1_sim`；生产ROS节点在`/home/chengdong/27BT-UC`。引擎基于上游 `e70c1f010edfd5d2b4454c6d5a21bee71c0baba4`（`0.8.0-beta.2`），保留本地折叠麦轮2773和决策显示。场地采用该版本的原版地图，公路洞下方为15°、抬高0.2m的坡道。

- `tools/run_interface_sim.py`：隔离DDS域启动Arena、生产串口桥、生产决策和接口记录。
- `tools/arena_ros_bridge.py`：定位、导航、雷达、自瞄适配与Arena回放。
- `tools/arena_serial.py`：虚拟电控/裁判；通过PTY传入生产串口解析，接收真实编码指令。不会直接发布裁判摘要或折叠反馈。
- `tools/check_interface_run.py`：断言短局接口证据。
- `docs/field/referee_geometry.yaml`：当前裁判系39点/6洞的可再生来源；`sync_points.py`默认只检查，显式--output生成候选配置。旧candidates.yaml和图像保留作历史勘探，禁止当当前坐标覆盖。
- `runs/`：本轮接口诊断及可在Arena载入的replay.json，不是训练数据集或模型质量证明。

完整启动命令、时钟限制和验收边界见`/home/chengdong/27BT-UC/docs/simulation_interface_20261031.md`。

训练逻辑、奖励、模型和正式训练日志只在`/home/chengdong/rl_workspace/sentry_rl`。训练仍暂停；接口记录不自动进入PPO。`--test-policy`仅输出固定离散目标并注入指定故障；`--model`才调用模型推理。

## 启动当前版本

```bash
/home/chengdong/27BT-UC-simside/run_sim.sh --team red --seconds 34 --domain 194 --replay --output /tmp/sentry-interface
/home/chengdong/27BT-UC-simside/verify_tunnels.sh --team red --domain 195 --output /tmp/sentry-six-tunnels
/home/chengdong/27BT-UC-simside/run_viewer.sh --port 8765
```

开局显式指定 `--team red` 或 `--team blue`；该人工配置决定敌我，不由裁判身份核实或覆盖。训练与推理共用 `referee-to-own-v3` 敌我视角，不训练两套红蓝模型。观战页地址为 `http://127.0.0.1:8765/`，载入运行目录的 `replay.json` 可查看正式决策话题产生的叠加信息。观战脚本使用 `/home/chengdong/rl_workspace/.venv/bin/python`，不依赖已清理的旧引擎虚拟环境。

每次接口运行记录 `source_manifest.json`。六洞验收还会在结束时核对源码和可执行文件未变；验收过程中修改启动脚本或重建车端会使这次验收失效，应在全部改动完成后重新运行。

2773的235mm折叠包络、0.8秒机构时间等属于仿真假设，尚非实车测量；`step_climb_m=0`，没有自动登阶辅助。起伏路段由仿真导航代价地图屏蔽，决策不增加禁区或路径控制。过洞继续走正式ROS目标、折叠接口和生产串口桥。

## 历史演示

以下回放来自旧引擎，仅保留作问题追溯，不能当作当前版本的验收：

- `runs/fallback_tunnel_fix1/replay.json`：2773折叠麦轮哨兵，纯保底，13.8–23.1s折叠/穿越/展开。
- `runs/fallback_tunnel_fix_blue/replay.json`：换边复验，两侧公路洞均通过。
- `runs/wheel_leg_steps_20261031/replay.json`：2731登阶轮足步兵，约14–15s三级台阶，17.15s停稳。
- `tools/check_tunnel_replay.py RUN_DIR red|blue`：校验实际物理穿洞与展开。
- `tests/test_tunnel_navigation.py`：过洞路径目标锁存、取消、精确停稳回归。

超时复现与修改详见车端`docs/tunnel_timeout_fix_20261031.md`。当前中心和出口共用原25秒穿越预算；仿真导航替身的路径跟踪和折叠包络选图只在仿真侧实现。

## 当前坐标接口

决策/雷达/裁判保持固定referee_field，NAV map随出生点和轴向旋转。车端一次红方标定T，蓝方自动组合S∘T；YAML点/洞数值保留红方模板。完整说明：/home/chengdong/27BT-UC/docs/referee_nav_frames_20261101.md。

六洞可加入非零标定验证变换顺序，例如 `./verify_tunnels.sh --team blue --nav-calibration 2.61 1.52 23 --domain 191 --output /新的运行目录`。该数值仅为模拟测试，实车仍须测量标定。训练门禁保持暂停。
