# 当前 A/B/C 的单次仿真适配入口

2026-11-25。此入口已由接手 AI 在本机运行红/蓝执行器诊断。记录只覆盖实际运行的场景，不代表 24 例完整验收或真实 Nav2/实车验收。

生产工程 `/home/chengdong/27BT-UC` 不包含这些适配逻辑。生产桥、A/B/C 源码、消息、树及部署配置未因本适配修改。不要启动旧 `run_sim.sh` 作为当前版本验收：旧入口仍依赖历史协议。

## 边界

- 启动生产 `ros2_libxr_node`、`referee_executor_node`、`navigation_executor_node`、`aim_executor_node` 四个二进制；不启动策略决策节点，测试驱动器使用生产意图/action 入口提交任务。
- 裁判快照使用固定 310 字节 `sentry_ref`，通过 PTY 进入生产桥，再进 A。A 的完整四字段命令经生产桥拆成四个 LibXR 话题，虚拟下位机解码后调用 Arena，成功累计只在观察到引擎接受后增加。
- 模式和折叠命令经生产桥/PTY；折叠反馈来自引擎变形进度。底盘模式是虚拟电控状态机收到命令后的确认：Arena 没有等价的真实电控模式控制器，不将其说成硬件实测。
- 定位只发 `/odom`（map），B 自己转为 `/sentry_pose`。测试配置明确使用 identity map→decision 标定；蓝方 Arena→官方→己方→map 映射在仿真定位层完成，与 A 的原始官方坐标输入区分。
- B 使用真实类型的 `/navigate_to_pose` 与 `/navigate_through_poses` action。这里的服务端是 Arena SDK 路径控制器替身，包含物理运动与停稳判断，不是实际 Nav2 栈。不能把通过本适配当成真实 Nav2 的验收。
- 生产桥当前没有速度接口；仿真导航控制器直接驱动 Arena 底盘是模拟 Nav2/电机控制边界，不得捏造串口速度路径，也不绕过 B 直接给它报成功。
- C 经 `/aim_executor/command` 接收，按真实 `AimReceipt` 发布 `/aim_executor/receipt`；由生产 C 发布 result。回执只是收到，不代表击中。
- 没有 RL、奖励、训练器、策略真值输入或奖励话题。以后奖励适配单独放仿真侧，不能加入生产代码。

## 当前字段覆盖范围

本入口专用于执行器诊断，不是完整决策/训练数据适配器。`lower_machine.py` 映射 A/B 执行所需比赛阶段、购买累计、姿态、脱战、操作手点、热量，以及己方位姿和基础血量。其他 `sentry_ref` 字段使用明确的夹具值：有未知哨兵的敌方 HP/弹量/状态用未知哨兵，其余为零。`telemetry_mapping` 事件完整列出 `mapped` 与 `fixture_only`。

**fixture_only 不能作为真实观测或策略输入，不能据此验收对应业务。** 若场景需要控制区、机制、Buff、科技核心、敌方位置等字段，运行者须先在本独立适配层补充对应传感器/裁判来源的映射，再经相同 LibXR 接口输入；不允许直接发布 `/referee/summary`、`/referee/state` 或 RL input。当前入口未启动生产决策，避免夹具量参与策略。

## 运行命令（供执行 AI 使用，本次未运行）

先核对生产构建和接口版本；当前固定协议来自生产桥测试的独立 wire fixture，离线检查会发现布局变化。选择空闲独立 ROS domain 与全新输出目录：

```bash
/home/chengdong/27BT-UC-simside/tools/executor_sim/run.sh \
  --team red --domain 196 --seconds 120 --duration 420 \
  --output /tmp/executor-case-unique
```

`--probe` 会从同一个 ROS 节点低开销提交一次 A 远程买弹、C 禁火收件回执和 B 导航。`--probe-route 119 100` 让 B 在同一局先去点119，再回点100；只有每段 action succeeded 才提交下一点。

默认出生点，不会自动发任务。测试驱动器在同一 domain 连接以下真实入口：

- A：`/referee/intent`，`rm2027_interfaces/msg/RefereeIntent`；检查 `/referee/result`。
- B：`/navigation_executor/navigate`，`rm2027_interfaces/action/NavigationTarget`；检查 feedback/result 和 `/navigation_executor/phase`。
- C：`/aim_executor/intent`，`rm2027_interfaces/msg/AimCommand`；检查 `/aim_executor/result`。

例如用 ROS CLI 发 B 的家点（只示范接口，不代表过洞用例）：

```bash
source /opt/ros/jazzy/setup.bash
source /home/chengdong/27BT-UC/install/setup.bash
export ROS_DOMAIN_ID=196
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 action send_goal /navigation_executor/navigate \
  rm2027_interfaces/action/NavigationTarget '{target_point_id: 100, route_point_ids: []}' --feedback
```

`--scenario case.json` 使用 Arena 公开的初始条件 API，格式如 `{"robots":{"red-7":{"x":9.32,"y":11.0,"heading":0}}}`。这是 Arena 物理坐标，只在 init 设置；不在过洞中瞬移、不伪造定位。

`--operator-plan clicks.json` 使用列表 `[{"at":10,"x":9.32,"y":1.0}]`，at 是启动后的 wall 秒，x/y 是转换前官方坐标。首次点击前发 `(0,0)`，之后持续重发最近值，结束时恢复 `(0,0)`；事件通过虚拟下位机→LibXR→桥→A→B，不直接注入 B。

`--probe-posture` 会通过 `/referee/intent` 发送一次强化防御姿态请求，验证 A→桥→PTY→虚拟下位机→Arena，以及姿态回读后的 A 结果。它只属于仿真适配器，不改变生产接口。

`--round-reset` 会等待第一局自然结束和 B 取消导航，然后调用 Arena 的同进程 `Match.reset()`，并重置虚拟下位机累计值、旧命令、姿态、折叠和操作手坐标。ROS 桥与 A/B/C 二进制保持运行；`--seconds` 至少设为 `2 * --duration + 2`。这是显式的生命周期测试模式。

`--config /absolute/case/decision.yaml` 读取独立场景配置，只生成输出目录内的 `b.sim.yaml`；几何路径转绝对，显式启用折叠能力与 identity 标定。运行者若重排洞优先级，必须复制整个 geometry 目录并记录差异，不能改生产配置。

输出 `events.jsonl` 记录 wire_command、lower_state、A state、B phase、C command、Nav2 action、每帧物理位姿及动作；`source_manifest.json` 固定适配、几何、生产二进制和物理引擎摘要，并在运行结束核对。`status.json` 始终不会自行宣称 PASS：运行时限到达只是停止采集，必须由场景断言验收。

## 尚未覆盖的完整验收

1. 24 个独立初始场景（六洞 × 双向 × 红蓝）尚未全部单独运行；目前六洞的红蓝正反向物理穿越已有记录，部分组合是在一次多洞往返中验证。具体洞表以生产 geometry 为准；检查 B 实际选中的洞，必要时只在测试几何副本中调整同区域候选洞的优先顺序并记录差异。
3. 每例都记录入口停稳→FOLLOW→折叠完成→中心/出口物理轨迹→展开完成→ROTOR→最终 action 成功。几何进洞次数、phase=2 或 action 成功任一项单独都不能证明物理穿洞完成。
4. 再加连续不同洞往返、洞外换点、洞中暂存、人工接管/10秒脱战交还、决策取消，以及 A 采购与姿态/C 命令回执并行。A 的 1.1秒结果窗口只等待兑换接受计数，不等待6秒实际到账。
5. 比赛结束单局行为和同一生产进程的两局 reset 已验证：短 `--duration` 自然产生 stage=5 经桥/A 到 B，A 清队列并停 `/ref_tx`、state 仍发，B 取消导航；`--round-reset` 原进程重置 Arena/虚拟电控后开始第二局。还需扩展不同在途请求与姿态组合的跨局覆盖；重启四个生产节点不算跨局验证。
6. 验蓝方官方 `(0,0)` 不产生人工导航，合法官方坐标转为 decision `(0,0)` 仍有效。明确区分本场“同点重发”和不在用户场景内的重复点击/进程重启。
7. 输出每例 PASS/FAIL/NOT_RUN、原始日志路径、物理轨迹、实际选洞、配置与摘要、失败复现步骤；不修受保护生产模块，不宣称真实 Nav2 或实车已经通过。

## 本次已做的离线检查

```bash
python3 -m unittest discover -s /home/chengdong/27BT-UC-simside/tests -p test_executor_protocol.py
python3 -m py_compile /home/chengdong/27BT-UC-simside/tools/executor_sim/*.py
bash -n /home/chengdong/27BT-UC-simside/tools/executor_sim/run.sh
```

4 项测试检查固定协议布局、CRC/分片恢复、购买接受后计数和红蓝 identity map 往返；另通过 Python/Shell 语法检查。这些离线检查不启动 ROS、Arena、Nav2 或物理仿真。

## 2026-11-25 本机运行记录

六次有效的执行器诊断均通过 source_manifest 结束复核，A/B/C 与桥进程正常退出，未留下进程。Arena Nav2 是 SDK 控制器替身，下面结果只证明生产 A/B/C ROS/LibXR 链路在此替身场景可工作。

| 运行 | 结果 |
|---|---|
| 红方低区→点119高区，90秒采集 | B action status=SUCCEEDED。实际先过 `own_road` 再过 `own_far`；两洞各有 74 个以上核心区物理帧，全部为折叠态。A 远程买弹返回 SUCCEEDED，target/observed 均为1；C request_id 930002 收到结果回执。 |
| 红方高侧初始条件→点100低区，65秒采集 | B action status=SUCCEEDED。实际反向先过 `own_far` 再过 `own_road`；两洞核心区分别75、72帧，全部为折叠态。A/C 同样收到成功回执。 |
| 蓝方低区→点119高区，60秒采集 | B action status=SUCCEEDED。实际蓝侧映射后穿过 `own_road`、`own_far`；两洞核心区100、75帧，全部为折叠态。A/C 回执均成功。 |
| 红方低区→点9敌方高区，85秒采集 | B action status=SUCCEEDED，经 `own_road`、`enemy_far`；核心区100、74帧，全部折叠。A/C 回执成功。 |
| 红方低区→点11敌方低区，90秒采集 | B action status=SUCCEEDED，经 `own_road`、`enemy_near`；`enemy_near` 核心区110帧，全部折叠。A/C 回执成功。 |
| 测试几何副本调整优先级，低区→诊断点999，90秒采集 | B action status=SUCCEEDED，经 `own_near`、`enemy_road`；核心区分别142、73帧，全部折叠。诊断点只加在 `/tmp` 副本 `points.yaml`，生产点表和洞表未改。A/C 回执成功。 |
| 点119 高侧→点100 低侧，75秒采集 | B action status=SUCCEEDED。修复前 own_far 对正点在展开图中不可达；修复后先到可达预点 `(10.5,14.44)`，再到原对正点 `(12.5,14.44)`，随后经 `own_far`、`own_road` 反向穿越。 |
| 5秒短局，B 过洞中结束 | 收到 `game_progress=5` 后 A 继续发 `/referee/state` 且停止 `/ref_tx`；B action 与 Nav2 替身均取消。A 的单笔购买已在结束前成功，因此这次未覆盖结束瞬间的排队请求。 |

记录目录：`/tmp/executor-probe-agent-20261125-01`、`/tmp/executor-roundtrip-agent-20261125-01`、`/tmp/executor-reverse-agent-20261125-02`、`/tmp/executor-blue-agent-20261125-01`、`/tmp/executor-enemyfar-agent-20261125-01`、`/tmp/executor-enemynear-agent-20261125-01`、`/tmp/executor-shadowed-run-agent-20261125-02`、`/tmp/executor-matchend-agent-20261125-01`、`/tmp/executor-final-smoke-agent-20261125-01`。最早四次运行的27项 manifest 在各自结束时自检通过；之后扩展 probe/manifest 时修改了 simside `adapter.py`，所以与当前文件相比各只有这一项不同。后五次运行的32项 manifest 覆盖适配、生产二进制/源码、Arena 引擎源码、场景配置与几何文件，当前逐项仍一致。最初 smoke 目录有两次适配启动失败记录，之后已修正字段映射并重跑通过；不能把失败目录当通过证据。

修复前，Arena SDK 的展开图无法把点119 Arena `(6.24,3.22)` 连到 own_far 高侧对正点 `(12.5,0.56)`：2027 展开图把隧道顶当障碍，两个位置处于不同路网分量；折叠图则连通。simside 适配器现在对这类普通对正点使用严格可达预接近点，并通过车体宽度/高度路径和实际障碍净空检查后走洞轴末段；action 仍等待原目标到点停稳。点119到点100的实跑验证该处理后，完整反向穿越两洞成功。它修的是 Arena 导航替身的对正点接近，不修改也不证明生产 Nav2。

运行期间延迟曾超过0.5秒的 CLI 并发诊断被适配器明确判无效并退出；后续用集成在适配器里的 rclpy probe，未再触发实时门限。生产节点没有因测试失败而修改。

截至 2026-11-25 的记录，六种洞均至少被真实物理轨迹覆盖一次；`own_road`、`own_far` 还覆盖了红方反向和蓝方映射。`own_near`、`enemy_road` 需测试副本重排列表顺序，因为生产最少洞数算法平手按列表优先级固定选择同连接的其他洞。当时尚未覆盖 A 购买/姿态结束清理跨新局、C 自瞄实体目标选择、手动操作坐标链路、真实 Nav2 和完整红蓝双向组合。2026-11-26 的补充结果见下节。`status.json` 保持 `UNVERIFIED` 是有意的：适配器不把采集结束自动判为 PASS，表格中的场景结论依据逐项轨迹检查。

## 2026-11-26 补充运行

本轮没有修改生产桥、A/B/C、决策代码或二进制。每个有效场景结束时的 source manifest 均与当前文件匹配；运行结束后没有遗留适配器、Arena 或 ROS 执行器进程。

另以当前安装的生产 A 节点运行 `src/sentry_decide/test/referee_executor_integration_test.py`，结果 PASS：比赛结束清空 active/queued 请求、结束后停止 `/ref_tx`，prematch 不恢复旧任务，game_progress 回到 running 后从最新累计回读建立新基线。该项是 A 的 ROS 接口集成测试，裁判摘要由测试端发布；桥接输入路径由上面的 Arena 场景另行覆盖。

| 运行 | 结果 |
|---|---|
| 蓝方 low→诊断点999，测试几何副本 | B 最终 action status=SUCCEEDED；依次走 `own_near`、`enemy_road`。两条路线均提交入口和 `[中心, 对侧对正点]`，物理轨迹记录洞内折叠通过。A 远程买弹接受计数为1；C 禁火命令收到匹配回执。配置只重排 `/tmp` 几何副本。 |
| 蓝方 mid→point136 | B 最终 action status=SUCCEEDED，经反向 `own_near`；洞内 130 个物理采样帧均为折叠态。A/C 探针成功。 |
| 红方 mid→point136，测试几何副本 | B 最终 action status=SUCCEEDED，依次反向通过 `own_far`、`own_near`；两个洞分别记录102/122和130/130个折叠物理采样帧。A/C 探针成功。 |
| 蓝方 own_high→point100 | B 最终 action status=SUCCEEDED，依次反向通过 `own_far`、`own_road`；两个洞各记录104个折叠物理采样帧。A/C 探针成功。 |
| 红方 point9→point100 往返 | 两个 B action 均成功；依次经 `own_road`、`enemy_far`，再反向经 `enemy_far`、`own_road`。`enemy_far` 两次分别有105、101个折叠物理采样帧。A/C 探针成功。 |
| 蓝方 point9→point100 往返 | 两个 B action 均成功；物理穿越顺序与红方一致，`enemy_far` 两次分别有105、102个折叠物理采样帧。A/C 探针成功。 |
| 蓝方 point11→point100 往返 | 两个 B action 均成功；依次经 `own_road`、`enemy_near`，再反向经 `enemy_near`、`own_road`。`enemy_near` 两次分别有131/131和176/160个折叠/总物理采样帧。A/C 探针成功。 |
| 红方 point11→point100 往返 | 两个 B action 均成功；物理穿越顺序与蓝方一致，`enemy_near` 两次分别有131/131和176/160个折叠/总物理采样帧。A/C 探针成功。 |
| 红方 point999→point136，测试几何副本 | B action 成功，反向经 `enemy_road`、`own_near`；分别115/115、130/130个折叠/总物理采样帧。A/C 探针成功。 |
| 蓝方 point999→point136，测试几何副本 | B action 成功，反向经 `enemy_road`、`own_near`；分别115/115、130/130个折叠/总物理采样帧。A/C 探针成功。 |
| 蓝方 own_high→point100（首次尝试） | NOT_RUN：物理循环落后超过0.5秒实时门限，适配器中止；不可作为执行器失败或通过。随后换新输出目录重跑并通过。 |
| 蓝方 low→point9 | NOT_RUN：同一实时门限在到达隧道前触发；不可作为执行器失败或通过。异常清理期间 B 日志出现 action result teardown 报错；该异常关停不等价于比赛结束或正常取消，需在独立的有序关停场景复核。 |
| 同一桥/A/B/C 进程两局 | PASS：首局 A 买弹被接受、B 导航在自然 stage=5 后取消；Arena 同一进程 reset、虚拟下位机计数和旧命令归零。四个生产进程 PID 前后相同；第二局 A stage 0→4、购买累计为0，B 保持 idle，没有旧目标恢复。另一次首局强化防御回执成功，第二局下发默认 MOVE/未强化状态，没有复用旧姿态。 |

本轮新增有效记录目录：`/tmp/executor-blue-shadowed-agent-20261126-01`、`/tmp/executor-blue-ownnear-reverse-agent-20261126-01`、`/tmp/executor-red-ownnear-reverse-agent-20261126-01`、`/tmp/executor-blue-ownfar-reverse-agent-20261126-02`、`/tmp/executor-blue-enemynear-roundtrip-agent-20261126-01`、`/tmp/executor-red-enemyfar-roundtrip-agent-20261126-01`、`/tmp/executor-blue-enemyfar-roundtrip-agent-20261126-01`、`/tmp/executor-red-enemynear-roundtrip-agent-20261126-01`、`/tmp/executor-red-enemyroad-reverse-agent-20261126-01`、`/tmp/executor-blue-enemyroad-reverse-agent-20261126-02`。无效记录目录：`/tmp/executor-blue-ownfar-reverse-agent-20261126-01`、`/tmp/executor-blue-enemyfar-forward-agent-20261126-01`、`/tmp/executor-blue-enemyroad-reverse-agent-20261126-01`。所有六洞在红蓝两方、正反方向均有实际物理轨迹覆盖，但部分覆盖来自多洞行程，不等于24个相互独立的验收场景；Arena SDK 替身也不等价于真实 Nav2。

同进程两局记录目录：`/tmp/executor-red-same-process-round-reset-agent-20261126-01`、`/tmp/executor-red-same-process-round-reset-posture-agent-20261126-01`。首局购买累计从0到1，第二局的虚拟下位机和 A 回读都从0开始；生产桥、A/B/C 进程 PID 列表完全一致。姿态扩展运行首局确认强化 DEFENCE (`sentry_state=5`)，第二局回到默认 MOVE/未强化 (`sentry_state=3`)。

B 对入口对正点只依据 Nav2 `NavigateToPose` action 的 `SUCCEEDED` 状态记为到达，不自行计算到隧道轴/对称轴的距离。穿洞阶段提交 `[洞中心, 对侧对正点]`，也只依据 `NavigateThroughPoses` 返回 `SUCCEEDED`；所以 B 的 success 仍依赖真实 Nav2 的 goal checker，仿真替身成功不等于实车/Nav2 验收。

## 2026-11-26 操作手链路补充

生产桥、A/B/C 和决策源码未修改。通过 `--operator-plan` 把坐标写入虚拟下位机回读，完整经过 PTY、生产桥、A `/referee/state` 和 B 输入；所有有效运行的 source manifest 均匹配，运行后无遗留进程。

| 场景 | 结果 |
|---|---|
| 红方官方 `(0,0)` 点击 | A `has_operator_target=false`，B phase 保持 idle，无导航 action。 |
| 蓝方官方 `(0,0)` 点击 | A `has_operator_target=false`，B phase 保持 idle，无导航 action。 |
| 蓝方官方 `(28,15)` 点击 | A 报告人工目标有效，B phase 切到 operator，并提交 `NavigateToPose(0,0)`；证明转换后的合法决策原点不会被当作取消值。 |
| 红方官方 `(9.32,3.5)` 点击 | B 收到同一坐标并成功到达；此前 `(0,0)` 不触发任务。 |
| 到点后持续脱战 | 到点 action 在约2.10秒成功；B phase 持续为 operator，到约12.17秒回 idle，间隔约10.06秒。之后即使 A 持续回读原坐标，也没有重建任务。 |
| 执行中换新坐标 | 第一个目标 action 被取消；B 下发第二个不同坐标，第二个 action 成功。 |
| 洞中换新坐标 | 第二次点击发生在折叠态穿越 `own_road` 期间。B 先成功完成该洞、展开并退出洞流程，之后提交反向入口和穿洞目标，最终到达新人工目标。 |

记录目录：`/tmp/executor-red-operator-zero-agent-20261126-01`、`/tmp/executor-blue-operator-zero-map-agent-20261126-01`、`/tmp/executor-red-operator-valid-agent-20261126-01`、`/tmp/executor-red-operator-hold-release-agent-20261126-01`、`/tmp/executor-red-operator-replace-agent-20261126-01`、`/tmp/executor-red-operator-tunnel-pending-agent-20261126-01`。红蓝 `(0,0)` 的 A/B 判定和 B 提交的 map 目标均有事件日志；蓝方合法 decision 原点的 Arena 物理目标位于场地角落，本场验证接口与目标转换，不把其最终物理可达性当作通过条件。

姿态桥接运行目录：`/tmp/executor-red-posture-bridge-agent-20261126-01`。request_id `930003` 的 POSTURE/DEFENCE/strengthened=true 返回 A `SUCCEEDED`，target/observed 均为2；桥发出的 `sentry_state=5` 与 Arena 物理帧中的 `defense`、`posture_enhanced=true` 一致。新增适配器开关后通过 `python3 -m py_compile tools/executor_sim/adapter.py` 和 `bash -n tools/executor_sim/run.sh`。
