# terrain_sim — 地形物理能力层（共用）

本模块是决策联调与他队策略对局共用的地形运动层：在 Arena 引擎的真实
物理下驱动机器人完成台阶、坡道、隧道的行进配方，并给出可重复的
能力关卡。

## 组成

- `tools/terrain_executor.py`：地形运动执行器——中央高地上下阶、红蓝
  高点侧阶双向、低速连续下行等独立配方；轮腿机器人上下阶都必须保持
  climb 步态，普通移动会卡在阶缘。
- `tools/terrain_gauntlet.py`：地形能力关卡，23 例——12 个隧道方向、
  中央高地上/下、红蓝侧阶上/下、双公路台阶、重载公路、哨兵路点。
  下行用例已显式设置接近朝向（修正记录见根 HANDOFF）。
- `tools/demo_wheel_leg_steps.py`：轮腿登阶物理演示。
- `tests/test_terrain_executor_acceptance.py`：地形执行器验收回归。

## 快速验证

```sh
uv run --project ../arena1_sim python -m unittest discover \
  -s tests -p 'test_terrain_executor_acceptance.py'
uv run --project ../arena1_sim python tools/terrain_gauntlet.py
```

## 外部仓库禁令

- `Jiu-xiao/rmsim` **仓库本身只读**：严禁修改该仓库任何代码，严禁向其提交/推送任何内容。本机 clone 经所有者授权可拉取、使用、修改，但 rmsim 衍生成果**不进我们的任何仓库（私有的也不行）**，改动只留在它的本机 clone 里，不得公开；其代码、场地、资产严禁复制到任何地方。
- `QDU-Robomaster/bsp-webots-autoaim` 上游同样禁止修改与推送；适配代码只放本仓库。
