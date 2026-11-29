# decision_sim — 决策联调仿真（自己哨兵）

本模块是仿真侧的决策联调区：让外部决策工程（不在本仓库内）通过生产
ROS / PTY 接口驱动自己的哨兵，并记录接口证据。引擎、地形能力、他队
策略分别在 `../arena1_sim`、`../terrain_sim`、`../strategy_sim`。

## 组成

- `executor_sim/`：A/B/C 执行器单次适配探针——虚拟下位机、协议、适配器。
  运行需要本机 ROS 2 与已构建的决策工作区（`run.sh` 可用 `ROS_SETUP`、
  `DECISION_INSTALL` 环境变量覆盖默认路径）。历史运行记录见其 README。
- `tools/run_interface_sim.py`：隔离 DDS 域启动 Arena、生产串口桥、生产
  决策与接口记录。
- `tools/arena_ros_bridge.py`：定位、导航、雷达、自瞄适配与 Arena 回放。
- `tools/arena_serial.py`：虚拟电控/裁判；通过 PTY 传入生产串口解析。
- `tools/run_tunnel_suite.py` + `verify_tunnels.sh`：六洞穿越验收（生产
  ROS 导航 + 折叠指令 + 物理穿洞）。决策工作区路径用 `DECISION_ROOT`
  覆盖，默认 `../external-decision`。
- `tools/nav_plan.py`、`navigation_constraints.py`、`align_map.py`、
  `sync_points.py`、`audit_map_alignment.py`、`arena_map_dump.py`：
  导航规划约束与场地坐标对齐；`docs/field/` 是裁判系 39 点/6 洞的可再生
  来源与历史勘探图像。
- `run_sim.sh` / `run_viewer.sh`：接口仿真与观战页启动。

## 启动

```sh
./run_sim.sh --team red --seconds 34 --domain 194 --replay --output /tmp/sentry-interface
./verify_tunnels.sh --team red --domain 195 --output /tmp/sentry-six-tunnels
./run_viewer.sh --port 8765
```

## 边界

- 需要决策工程、ROS 2、真实构建产物的入口都属于可选集成；干净克隆上
  只有纯逻辑测试（`tests/`）可直接运行。
- 2773 的 235mm 折叠包络、0.8s 机构时间等是仿真假设，尚非实车测量。
- 场地/坐标细节的旧结论与绝对路径记录见 `docs/HISTORY_interface_workspace.md`、
  `docs/field/README.md` 与 `executor_sim/README.md`，仅作历史追溯，不是
  当前验收。

## 外部仓库禁令

- `Jiu-xiao/rmsim` **仓库本身只读**：严禁修改该仓库任何代码，严禁向其提交/推送任何内容。本机 clone 经所有者授权可拉取、使用、修改，但 rmsim 衍生成果**不进我们的任何仓库（私有的也不行）**，改动只留在它的本机 clone 里，不得公开；其代码、场地、资产严禁复制到任何地方。
- `QDU-Robomaster/bsp-webots-autoaim` 上游同样禁止修改与推送；适配代码只放本仓库。
