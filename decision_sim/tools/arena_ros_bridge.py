#!/usr/bin/env python3
"""Arena -> production ROS interfaces and PTY -> ros2_libxr -> decision.

Raw referee/radar coordinates: referee_field=(Arena.x,15-Arena.y).
Decision uses fixed referee coordinates. NAV uses a spawn-relative map;
production composes the red calibration with a field-centre rotation for blue.
Run via run_interface_sim.py for isolated DDS, production decision and recordings.
No direct referee, folding or chassis ROS injection. Navigation uses SDK planning,
then publishes cmd_vel; only chassis_data bytes received over PTY move the robot.
"""
import argparse
import copy
import json
import math
import os
import sys
import threading
import time
from pathlib import Path

# Arena 的 sdk 在 main 里 import 后挂到模块全局，NavController 直接用
sdk = None

BUNDLE_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(BUNDLE_ROOT))
from simulation_paths import ARENA_ROOT  # noqa: E402

WORKSPACE = Path(__file__).resolve().parent.parent
from arena_serial import ArenaSerial, DECISION_ROOT
from navigation_constraints import bumps_clearance, sentry_routing_map
from nav_plan import remaining_route
DEFAULT_CONFIG = DECISION_ROOT / "src/sentry_decide/config/decision.yaml"

FIELD_W = 28.0   # 场地宽，m
FIELD_H = 15.0   # 场地高，m（不是 16：STL 的 16 m 含上下各 0.5 m 场外边距）
SENTRY_SLOT = 7  # 哨兵槽位
# 2027 阵容 = 1 重装 / 3 步兵 / 4 步兵 / 6 空中 / 7 哨兵（引擎 snapshot["roster"] 实测：
# {"blue":[1,3,4,6,7],"red":[1,3,4,6,7]}）。2026 的 "2 工程" 在 2027 已取消，别照抄旧表。
# 注意：Arena 的 slot 号恰好等于官方兵种号，所以这里直接用 slot 当 robot_type。
ROLES = (1, 3, 4, 6, 7)
AERIAL_SLOT = 6  # 空中机器人：damageable=false，只打基地/前哨装甲，决策层不观测
DT = 0.05            # Arena 物理步长，s（20 Hz）
POLICY_INTERVAL = 2  # 每 N 个物理步跑一次策略（10 Hz）


# ============================================================ 坐标映射

class FrameMap:
    """Arena global physics, fixed referee frame, and spawn-relative NAV map.

    T is one red calibration. NAV->referee is T for red and S(T(p)) for
    blue; the inverse is inverse(T)(S(p)). Radar/referee never use NAV axes.
    """
    def __init__(self, own_team, calibration=None):
        if own_team not in ('red', 'blue'):
            raise ValueError(own_team)
        self.own_team = own_team
        self.enemy_team = 'blue' if own_team == 'red' else 'red'
        calibration = calibration or {}
        self.dx = float(calibration.get('dx', 0.))
        self.dy = float(calibration.get('dy', 0.))
        self.angle = math.radians(float(calibration.get('dyaw_deg', 0.)))
        if not all(math.isfinite(v) for v in (self.dx,self.dy,self.angle)):
            raise ValueError('invalid red navigation calibration')
        self.c,self.s = math.cos(self.angle),math.sin(self.angle)

    @staticmethod
    def to_referee_xy(x,y): return (x,FIELD_H-y)

    def canonical_to_nav_xy(self,x,y):
        x,y=x-self.dx,y-self.dy
        return (self.c*x+self.s*y,-self.s*x+self.c*y)

    def referee_to_nav_xy(self,x,y):
        if self.own_team=='blue':x,y=FIELD_W-x,FIELD_H-y
        return self.canonical_to_nav_xy(x,y)

    def nav_to_referee_xy(self,x,y):
        x,y=self.c*x-self.s*y+self.dx,self.s*x+self.c*y+self.dy
        return (x,y) if self.own_team=='red' else (FIELD_W-x,FIELD_H-y)

    def to_nav_xy(self,x,y):return self.referee_to_nav_xy(*self.to_referee_xy(x,y))

    def to_nav_yaw(self,yaw):
        angle=-yaw-self.angle-(math.pi if self.own_team=='blue' else 0.)
        return math.atan2(math.sin(angle),math.cos(angle))

    def to_nav_vec(self,vx,vy):
        x,y=(vx,-vy) if self.own_team=='red' else (-vx,vy)
        return (self.c*x+self.s*y,-self.s*x+self.c*y)

    def nav_to_arena_xy(self,x,y):return self.to_referee_xy(*self.nav_to_referee_xy(x,y))

    def nav_to_arena_yaw(self,yaw):
        angle=-yaw-self.angle-(math.pi if self.own_team=='blue' else 0.)
        return math.atan2(math.sin(angle),math.cos(angle))

    def nav_to_arena_vec(self,vx,vy):
        x,y=self.c*vx-self.s*vy,self.s*vx+self.c*vy
        return (x,-y) if self.own_team=='red' else (-x,y)


def navigation_geometry(cfg,fmap):
    """Red tactical template -> NAV map, for the simulated NAV topology only."""
    cfg=copy.deepcopy(cfg)
    for point in cfg['points']:
        point['x'],point['y']=fmap.canonical_to_nav_xy(point['x'],point['y'])
    for tunnel in cfg['tunnels']:
        tunnel['center']=fmap.canonical_to_nav_xy(*tunnel['center'])
        tunnel['corners']=[fmap.canonical_to_nav_xy(*p) for p in tunnel['corners']]
        for alignment in tunnel['align']:
            alignment['p']=fmap.canonical_to_nav_xy(*alignment['p'])
    return cfg


# ============================================================ 配置读取

def load_decision_config(path):
    """读 decision.yaml，取桥需要的东西：话题表（sim）、点位（算区域）、隧道（算区域兜底）。

    参数 path — decision.yaml 路径。
    返回 dict：{'topics': {...}, 'points': [{'x','y','region'}], 'tunnels': [...]}。
    副作用：读文件；缺 pyyaml 或缺文件时抛异常（桥没有配置就不知道该发到哪个话题）。
    """
    import yaml

    doc = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    root = doc.get("sentry_decide", doc)
    topics = dict(root.get("topics", {}).get("sim", {}) or {})
    points = []
    for p in root.get("points", []) or []:
        if "x" in p and "y" in p:
            points.append({"x": float(p["x"]), "y": float(p["y"]),
                           "region": str(p.get("region", "")).strip()})
    return {"topics": topics, "points": points, "tunnels": root.get("tunnels", []) or [],
            "nav_to_field": root.get("nav_to_field", {})}


# 区域名 → 决策层区域码（与 types.hpp 的 Region 枚举一致）
REGION_CODE = {"own_low": 0, "own_high": 1, "mid": 2, "enemy_low": 3, "enemy_high": 4}


def region_from_points(points, fx, fy):
    """【仿真替身，默认关闭，不是真实接口】按"离车最近的已标注点"编一个区域码。

    这条判据是桥自己发明的，真实定位侧不会这么算：实车定位有自己的位姿和场地地图，
    区域由它的地图拓扑得出，不可能"取离我们标的某个点最近"。所以**默认不发**
    （`--region-source none`），让决策层走它自己的兜底：开局 `start_region`，
    之后由 TunnelAction 过洞记账推进。只在需要单独看区域相关行为时显式打开。

    已知副作用：车绕过隧道北端时会因为离某个标为 mid 的点更近而翻区域，
    **区域翻转 ≠ 过洞**（用过它做过一次验收，1800 拍 0 次真进洞）。要验过洞请用
    TunnelMonitor 的几何判据，不要用这里的区域码。

    参数：
      points — [{'x','y','region'}]，来自 decision.yaml
      fx, fy — 车在场地系的位置，m
    返回：区域码 0–4；点表为空或区域名不认识时返回 -1（未知，决策层会退回 start_region）。
    副作用：无。
    """
    best, best_d = -1, float("inf")
    for p in points:
        code = REGION_CODE.get(p["region"], -1)
        if code < 0:
            continue
        d = math.hypot(p["x"] - fx, p["y"] - fy)
        if d < best_d:
            best, best_d = code, d
    return best


def lane_from_field_y(fy):
    """按场地 y 把友军归到左/中/右车道（0 左 / 1 中 / 2 右）。

    为什么不用常量：`docs/rl_training_doc.md` 对这条通道的定义就是"`lane` 由位置粗分
    （`y` 高→左、中、右）"，所以这是**真实几何**，不是编一个数。场地系 y 向左为正，
    15 m 宽三等分：y ≥ 10 左、5 ≤ y < 10 中、y < 5 右。

    参数 fy — 场地系 y，m。
    返回：0 / 1 / 2。副作用：无。
    """
    if fy >= FIELD_H * 2.0 / 3.0:
        return 0
    if fy >= FIELD_H / 3.0:
        return 1
    return 2


class TunnelMonitor:
    """统计车**真的**进了哪条隧道，供验收用。

    为什么需要：`/current_region` 由"最近已标注点"判定，车绕过隧道北端时也会
    因为离某个标为 mid 的点更近而翻区域——**区域翻转不等于过洞**。上一轮就是
    把区域翻转误当成"过洞成功"（实测 1800 拍采样 0 次进洞）。所以这里另立一个
    纯几何判据：车心是否落在 decision.yaml 的隧道矩形内，只做统计不改任何输出。

    参数 tunnels — decision.yaml 的 tunnels 列表（每项含 name/corners）。
    副作用：内部维护 inside（当前是否在洞内）与 counts（各洞进入次数）。
    """

    def __init__(self, tunnels):
        self.tunnels = []
        self.alignments = []
        self.corridors = []
        for t in tunnels or []:
            self.alignments.extend(tuple(a["p"]) for a in t.get("align", []))
            center=t.get('center');align=t.get('align',[])
            if center is not None and len(align)==2:
                a,b=(tuple(item['p']) for item in align)
                length=math.dist(a,b)
                if length>1e-6:
                    self.alignments.append(tuple(center))
                    self.corridors.append((t.get('name','?'),a,tuple(center),b,
                                           tuple((b[i]-a[i])/length for i in range(2)),length))
            c = t.get("corners") or []
            if len(c) < 3:
                continue
            xs = [p[0] for p in c]
            ys = [p[1] for p in c]
            self.tunnels.append((t.get("name", "?"), min(xs), max(xs), min(ys), max(ys)))
        self.inside = None          # 当前所在洞名，None = 不在洞内
        self.counts = {}            # 洞名 → 进入次数
        self.inside_ticks = 0       # 洞内累计拍数

    def is_alignment(self, goal):
        return goal is not None and any(math.hypot(goal[0]-a[0],goal[1]-a[1]) < .01 for a in self.alignments)

    def crossing(self, px, py, gx, gy, tol=0.35, lat=0.20, reach=6.0):
        """判断"从当前位置去目标点"是否要穿某条隧道，要穿则返回洞名。

        为什么按几何判据而不是折叠状态：决策层**故意**在中止过洞时不展开
        （bt_nodes.cpp `onHalted`：「退出节点不等于离开洞口，不能自动展开」），
        所以"已折叠"不等于"正在过洞"。若把走直线绑在折叠状态上，车一旦被留在
        折叠态，之后所有导航都变直线并撞墙卡死（实测卡在场地南缘 150 s）。

        判据（三个条件同时满足才算过洞）：
          1. **两端分居洞的两侧**：车与目标沿洞轴分别在矩形两端之外
             （如南北走向的洞，一个在 y0 以南、另一个在 y1 以北）。
             对正点正好落在矩形边上，所以两端各放宽 tol；
          2. **两端都对准洞口**：车与目标的横向坐标都落在洞口宽度内
             （放宽 lat=0.20 m）。洞口只有 0.80~1.0 m 宽、车半宽 0.293 m，
             横向可容忍的偏差只有约 0.2 m，再斜就会撞洞壁；
          3. **就近**：两端都在洞口 reach 米内，避免在场地另一头误触发。

        参数：px,py — 车场地系位置；gx,gy — 目标点场地系位置；
              tol — 端点落在矩形边上的容差 m；lat — 横向对准容差 m；
              reach — 就近判定的半径 m。
        返回：要穿的隧道名；不需要穿洞时返回 None。
        副作用：无。
        """
        # Production publishes three separate goals: entry, configured centre,
        # then exit. Only exact corridor waypoints authorize a straight leg;
        # being folded by itself never changes ordinary navigation into a line.
        for name,a,center,b,axis,length in self.corridors:
            lateral=(-axis[1],axis[0])
            along=lambda p:sum((p[i]-a[i])*axis[i] for i in range(2))
            cross=lambda p:abs(sum((p[i]-a[i])*lateral[i] for i in range(2)))
            current=(px,py);goal=(gx,gy)
            p=along(current);c=along(center)
            if cross(current)>lat or not -tol<=p<=length+tol:
                continue
            center_goal=math.dist(goal,center)<.01
            exit_goal=math.dist(goal,b)<.01 and p>=c-tol
            reverse_exit=math.dist(goal,a)<.01 and p<=c+tol
            if center_goal or exit_goal or reverse_exit:
                return name
        for name, x0, x1, y0, y1 in self.tunnels:
            if not (x0 - reach <= px <= x1 + reach and y0 - reach <= py <= y1 + reach
                    and x0 - reach <= gx <= x1 + reach and y0 - reach <= gy <= y1 + reach):
                continue
            if (y1 - y0) >= (x1 - x0):
                # 洞轴沿 y（南北走向）：看 y 是否分居两端，x 是否都对准
                if not ((py <= y0 + tol and gy >= y1 - tol)
                        or (py >= y1 - tol and gy <= y0 + tol)):
                    continue
                if not (x0 - lat <= px <= x1 + lat and x0 - lat <= gx <= x1 + lat):
                    continue
            else:
                # 洞轴沿 x（东西走向）：看 x 是否分居两端，y 是否都对准
                if not ((px <= x0 + tol and gx >= x1 - tol)
                        or (px >= x1 - tol and gx <= x0 + tol)):
                    continue
                if not (y0 - lat <= py <= y1 + lat and y0 - lat <= gy <= y1 + lat):
                    continue
            return name
        return None

    def update(self, fx, fy):
        """按车心位置更新统计。参数 fx,fy — 场地系位置 m。副作用：更新内部计数。"""
        now_in = None
        for name, x0, x1, y0, y1 in self.tunnels:
            if x0 <= fx <= x1 and y0 <= fy <= y1:
                now_in = name
                break
        if now_in is not None:
            self.inside_ticks += 1
        if now_in != self.inside:
            if now_in is not None:
                self.counts[now_in] = self.counts.get(now_in, 0) + 1
            self.inside = now_in

    def summary(self):
        """返回一行人类可读的过洞统计。副作用：无。"""
        if not self.tunnels:
            return "过洞统计：decision.yaml 里没有隧道矩形"
        if not self.counts:
            return f"过洞统计：**一次都没进洞**（洞内拍数 {self.inside_ticks}）"
        parts = ", ".join(f"{k}×{v}" for k, v in sorted(self.counts.items()))
        return f"过洞统计：{parts}（洞内累计 {self.inside_ticks} 拍）"


# ============================================================ 桥本体

class InterfaceBridge:
    """ROS 侧的全部收发。一个节点，扮演实车上的所有外设。

    做什么：
      - 把仿真真值发布成决策层订阅的 8 个话题；
      - 订阅决策层发布的 9 个话题，把最新值锁存下来给策略读取。
    参数：
      node — rclpy 节点
      topics — 话题名表（来自 decision.yaml 的 topics.sim）
      fmap — FrameMap
      own_team / enemy_team — 阵营名
    副作用：创建 publisher/subscriber；订阅回调会加锁写内部锁存值。
    """

    # 话题名默认值：与 decision.yaml 的 topics.sim 默认一致（两边都不写也能跑）
    DEFAULTS = {
        "nav_goal": "/goal_pose", "nav_status": "/nav_status", "nav_cancel": "/nav_cancel",
        "cmd_vel": "/cmd_vel", "chassis_mode": "/move_mode", "spin": "/cmd_spin",
        "odom": "/odom", "region": "/current_region", "gimbal_angle": "/yawmotor_angle",
        "gimbal_target": "/target_euler", "fold_cmd": "/gimbal_fold_cmd",
        "fold_state": "/gimbal_fold_state", "referee": "/referee/summary",
        "aim_cmd": "/sentry/attack_cmd", "aim_view": "/sentry/aim_view",
        "aim_targets": "/sentry/aim_targets", "buy_ammo": "/sentry/buy_ammo",
        "buy_hp": "/sentry/buy_hp", "radar": "/sentry/radar_snapshot",
        "radar_frame_id": "referee_field", "data_source": "/sentry/data_source",
        "iface_status": "/sentry/iface_status",
    }

    def __init__(self, node, topics, fmap, own_team, enemy_team, serial):
        import rclpy
        import rclpy.qos
        import geometry_msgs.msg as gm
        import nav_msgs.msg as nm
        import std_msgs.msg as sm
        from rm2026_vision_interface.msg import SentryRadarSnapshot

        self.serial = serial
        self.node = node
        self.fmap = fmap
        self.own_team = own_team
        self.enemy_team = enemy_team
        self.t = {k: (topics.get(k) or v) for k, v in self.DEFAULTS.items()}
        self.lock = threading.Lock()

        # ---- 决策层 → 桥：锁存最新指令（默认值 = "什么都没收到"）
        self.goal_revision = 0
        self.goal_stamp = None
        self.goal = None          # (x, y) 场地系目标点，None = 无目标
        self.cmd_vel = (0.0, 0.0, 0.0)   # 场地世界系 vx, vy, w
        self.attack = (0, 0, False, False)  # type, id, fire, free_fire
        self.fold_cmd = 0         # 0 保持 / 1 折叠 / 2 展开
        self.buy_ammo = 0         # 待处理的买弹请求（发数），0 = 无
        self.buy_hp = 0           # 待处理的买血请求（点数），0 = 无
        self.move_mode = 0
        self.spin_w = 0.0
        self.rx_count = {}        # 话题 → 收到次数，用于 iface_status 对账

        # ---- 桥 → 决策层：发布器
        self.pub_odom = node.create_publisher(nm.Odometry, self.t["odom"], 10)
        self.pub_region = node.create_publisher(sm.Int32, self.t["region"], 10)
        self.pub_nav = node.create_publisher(sm.Int32, self.t["nav_status"], 10)
        self.pub_aim = node.create_publisher(sm.Float64MultiArray, self.t["aim_targets"], 10)
        self.pub_radar = node.create_publisher(SentryRadarSnapshot, self.t["radar"],
                                              rclpy.qos.QoSProfile(depth=1, reliability=rclpy.qos.ReliabilityPolicy.RELIABLE))
        self.pub_source = node.create_publisher(sm.String, self.t["data_source"], 10)
        self.trace = None
        node.create_subscription(sm.String, "/sentry/decision_trace", self._on_trace, 10)
        self.faults = set()
        self.radar_seq = 0
        self.pipeline_epoch = int(time.time()) & 0xffffffff
        self.attack_rx = -1e9
        self.pub_velocity = node.create_publisher(gm.Twist, self.t["cmd_vel"], 10)

        # ---- 订阅：决策层的输出
        node.create_subscription(gm.PoseStamped, self.t["nav_goal"], self._on_goal, 10)
        node.create_subscription(sm.Empty, self.t["nav_cancel"], self._on_cancel, 10)
        node.create_subscription(sm.Int32MultiArray, self.t["aim_cmd"], self._on_attack, 10)

    # -------------------------------------------------- 订阅回调（只锁存）

    def _bump(self, name):
        """记一次收包。参数 name — 话题逻辑名。副作用：改 rx_count。"""
        self.rx_count[name] = self.rx_count.get(name, 0) + 1

    def _on_trace(self, msg):
        try: trace = json.loads(msg.data)
        except (ValueError, TypeError): trace = None
        with self.lock:
            self.trace = trace

    def _on_goal(self, msg):
        """收到导航目标点（场地系）。副作用：锁存 self.goal。"""
        with self.lock:
            self._bump("nav_goal")
            self.goal_revision += 1
            self.goal = (msg.pose.position.x, msg.pose.position.y)
            self.goal_stamp = copy.deepcopy(msg.header.stamp)
    
    def _on_cancel(self, _msg):
        """收到取消导航。副作用：清掉 self.goal。"""
        with self.lock:
            self._bump("nav_cancel")
            self.goal_revision += 1
            self.goal = None
            self.goal_stamp = None

    def _on_attack(self, msg):
        """收到自瞄指令 [type, id, fire, free_fire]。"""
        with self.lock:
            self._bump("aim_cmd")
            self.attack_rx = time.monotonic()
            if len(msg.data) >= 4:
                self.attack = (int(msg.data[0]), int(msg.data[1]),
                               bool(msg.data[2]), bool(msg.data[3]))

    # -------------------------------------------------- 取指令（消费型）

    def take_orders(self):
        """取走当前所有锁存指令，并把"一次性"的量清零。

        返回 dict：goal / cmd_vel / attack / fold_cmd / buy_ammo / buy_hp / move_mode / spin_w。
        副作用：buy_ammo、buy_hp 清零（避免一次意图被重复下单）。
        """
        with self.lock:
            orders = {
                "goal": self.goal,
                "goal_revision": self.goal_revision,
                "goal_stamp": copy.deepcopy(self.goal_stamp),
                "cmd_vel": self.serial.velocity(),
                "attack": self.attack if time.monotonic()-self.attack_rx <= 0.3 else (0,0,False,False),
                "fold_cmd": self.serial.fold_cmd,
                "buy_ammo": self.buy_ammo,
                "buy_hp": self.buy_hp,
                "move_mode": self.serial.mode,
                "spin_w": self.serial.velocity()[2],
                "decision_trace": copy.deepcopy(self.trace),
            }
            self.buy_ammo = 0
            self.buy_hp = 0
            return orders

    # -------------------------------------------------- 发布

    def announce_source(self):
        """声明数据源：发一次 /sentry/data_source = "sim"。

        为什么要发：实车模式下决策层会订阅这个话题，一旦听到 "sim" 就判定
        "仿真数据在驱动实车"，立刻让裁判快照失效、Guard 停车。桥必须诚实声明。
        副作用：发布一条 String。
        """
        import std_msgs.msg as sm

        msg = sm.String()
        msg.data = "sim"
        self.pub_source.publish(msg)

    def publish_odom(self, x, y, yaw, vx, vy, stamp):
        """发布里程计（出生点相对NAV地图系）。

        参数：x,y — NAV地图位置 m；yaw — NAV偏航 rad；vx,vy — NAV速度 m/s；
              stamp — rclpy Time。
        副作用：发布 Odometry。
        """
        if 'odom' in self.faults: return
        import nav_msgs.msg as nm  # Odometry 在 nav_msgs，不在 geometry_msgs

        msg = nm.Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = "map"
        msg.child_frame_id = "base_link"
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.orientation.z = 0.0  # Fixed virtual navigation heading
        msg.pose.pose.orientation.w = 1.0
        msg.twist.twist.linear.x = float(vx)
        msg.twist.twist.linear.y = float(vy)
        self.pub_odom.publish(msg)

    def publish_region(self, code):
        """发布当前区域码（0–4；-1 = 未知）。参数 code — 区域码。副作用：发布 Int32。"""
        import std_msgs.msg as sm

        msg = sm.Int32()
        msg.data = int(code)
        self.pub_region.publish(msg)

    def publish_velocity(self, ax, ay):
        from geometry_msgs.msg import Twist
        msg=Twist()
        msg.linear.x,msg.linear.y=self.fmap.to_nav_vec(ax,ay)
        self.pub_velocity.publish(msg)

    def publish_nav_status(self, code):
        """发布导航状态：0 idle / 1 running / 2 success / 3 failure。"""
        import std_msgs.msg as sm

        msg = sm.Int32()
        msg.data = int(code)
        self.pub_nav.publish(msg)

    def publish_aim_targets(self, targets, stamp_us):
        """发布自瞄跟踪列表：[count, 然后每组 (id, tracking, distance_m, bearing_body, stamp_us)]。

        参数 targets — [(id, distance_m, bearing_body_rad)]，最多 5 个；
              stamp_us — **这一帧的观测时刻**（微秒），不是发布时刻。
        副作用：发布 Float64MultiArray；bearing_body 是**车体系**方位角，决策层按此解释。

        stamp_us 必须传观测时刻：决策层用它算"这组目标有多旧"（A4 约定：图像曝光时刻）。
        原来这里填 `time.time()` 的发布时刻，等于把目标一直报成"刚看到"，是编的。
        """
        import std_msgs.msg as sm

        n = min(len(targets), 5)
        data = [float(n)]
        for tid, dist, bearing in targets[:n]:
            data += [float(tid), 1.0, float(dist), float(bearing), float(stamp_us)]
        msg = sm.Float64MultiArray()
        msg.data = data
        self.pub_aim.publish(msg)

    def publish_radar(self, frame, obs, fmap, own_team, enemy_team, stamp):
        """发布雷达快照（类型化消息 SentryRadarSnapshot）。

        参数：frame — **全场真值帧**（match.step() 的返回值，含双方所有机器人）；
              obs — 本车 observation（只用来读 teams/referee 这类按阵营裁剪的字段）；
              fmap — FrameMap；own_team/enemy_team — 阵营；stamp — rclpy Time。
        副作用：发布 SentryRadarSnapshot；self.radar_seq 自增。

        为什么用 frame 而不是 obs["enemies"]：
          obs["enemies"] 是**本车摄像头视野**过滤后的结果（引擎里按 seen 过滤），
          实测只有 1 台。而雷达是全局传感器，必须报全场敌人。用错了会让决策层
          在雷达里看不到该看到的敌人。

        为什么只报地面 4 台、不报空中（slot 6）：
          2027 阵容 = 1 重装 / 3 步兵 / 4 步兵 / 6 空中 / 7 哨兵。空中
          `damageable=false`，只打基地/前哨装甲，哨兵打不到它；而决策层挑目标是
          "最近可见敌人"，把空中放进去会让哨兵去锁一个打不死的目标。
          用户口径：无人机完全不纳入观测，只考虑地面。

        关键约定（必须与 ports_adapter.cpp 的校验一致）：
          - header.frame_id 必须等于配置的 radar_frame_id，否则整帧被丢；
          - faction 描述己方；己方red时敌ID为101/103/104/107，己方blue时为1/3/4/7；
          - x_m/y_m始终是红方原点的referee_field，由生产适配层转换一次；
          - 槽位顺序必须与适配层的 roles[5] 一致，否则整槽被丢。
        """
        from rm2026_vision_interface.msg import (SentryRadarEnemy, SentryRadarMate,
                                                 SentryRadarOutpost, SentryRadarSnapshot)

        if "radar" in self.faults: return
        msg = SentryRadarSnapshot()
        msg.header.stamp = stamp
        msg.header.frame_id = self.t["radar_frame_id"]
        msg.faction = SentryRadarSnapshot.FACTION_RED if own_team == "red" else SentryRadarSnapshot.FACTION_BLUE
        # 帧年龄 = 本拍决策时刻 − 这帧雷达数据的产生时刻（都是仿真时钟，单位 s）。
        # 原来写死 0.0，等于宣称"永远 0 延迟"；这里给出真实差值，让决策层的
        # `radar_age_ms` 是真的量出来的。
        try:
            age_s = float(obs.get("time", 0.0)) - float(frame.get("time", 0.0))
        except (TypeError, ValueError):
            age_s = 0.0
        msg.source_age_ms = float(max(0.0, age_s) * 1000.0)
        msg.kills = int(obs["teams"][own_team].get("kills", 0))
        msg.pipeline_epoch = self.pipeline_epoch
        self.radar_seq += 1
        msg.sequence = self.radar_seq

        id_base = 100 if enemy_team == "blue" else 0

        # 敌人：从**全场真值**里筛出敌方地面机器人，按 ROLES 顺序填 5 个槽位。
        # id 必须等于 id_base + 兵种号（适配层按这个校验，对不上整槽丢）。
        by_slot = {}
        for r in frame["robots"]:
            if r["team"] != enemy_team:
                continue
            if int(r["slot"]) == AERIAL_SLOT:
                continue  # 空中不纳入观测（打不到，且会污染"最近敌人"选择）
            by_slot.setdefault(int(r["slot"]), r)
        for i, role in enumerate(ROLES):
            e = SentryRadarEnemy()
            src = by_slot.get(role)
            if src is not None:
                fx, fy = fmap.to_referee_xy(src["x"], src["y"])
                e.known = True
                e.robot_id = id_base + role
                e.robot_type = role
                e.x_m = float(fx)
                e.y_m = float(fy)
                e.visible = True
                e.alive_known = True
                e.alive = bool(src["alive"])
            msg.enemies[i] = e

        # 队友：同队其余 4 台（哨兵自己不放进去，决策层只看别人）
        mates_by_slot = {}
        for r in frame["robots"]:
            if r["team"] != own_team or int(r["slot"]) == SENTRY_SLOT:
                continue  # 哨兵自己不放进去，决策层只看别人
            if int(r["slot"]) == AERIAL_SLOT:
                continue  # 空中不纳入观测
            mates_by_slot.setdefault(int(r["slot"]), r)
        mate_roles = [r for r in ROLES if r != SENTRY_SLOT]
        for i, role in enumerate(mate_roles):
            m = SentryRadarMate()
            src = mates_by_slot.get(role)
            if src is not None:
                fx, fy = fmap.to_referee_xy(src["x"], src["y"])
                m.known = True
                m.alive = bool(src["alive"])
                m.x_m = float(fx)
                m.y_m = float(fy)
                m.lane = lane_from_field_y(fy)  # 0 左 / 1 中 / 2 右，由真实场地 y 粗分（见函数注释）
            msg.mates[i] = m

        # 前哨：0 己方 / 1 对方
        for i, team in enumerate((own_team, enemy_team)):
            o = SentryRadarOutpost()
            src = obs["referee"]["outposts"][team]
            o.known = True
            o.owner = 1 if src["owner"] == own_team else (2 if src["owner"] == enemy_team else 0)
            o.hp = int(src["hp"])
            o.control = int(round(float(obs["referee"]["control"].get(team, 0.0))))
            o.alive = src["hp"] > 0
            msg.outposts[i] = o

        self.pub_radar.publish(msg)


# ============================================================ 导航 / 折叠 / 自瞄

class NavController:
    """把决策层的"目标点"变成 Arena 的"速度方向"，并回报导航状态。

    为什么需要它：决策层下发的是**目标点**（实车上由 Nav2 执行），Arena 只吃
    `move` 速度方向。所以桥必须扮演导航控制器这一层。

    平时为什么不能直着开：实车上这件事由 Nav2 的代价地图 + 全局规划解决，所以桥用
    Arena 自己的 `sdk.navigate()`——它按膨胀后的墙角逐点搜一条无碰撞折线，每拍返回
    "朝下一个航点"的方向，等价于一个路径跟随器。

    **过洞段必须例外（straight=True）**：`sdk.navigate()` 把障碍按 `半径 + 0.08 m`
    膨胀，而公路隧道洞口净宽只有 0.80 m、哨兵半径 0.389 m，膨胀后两侧墙在
    x∈[18.61,18.75] 处重叠 —— 隧道对寻路器是**完全封死**的，它会绕到东侧一大圈、
    从路面北端外穿过区域边界（实测 1800 拍采样 0 次进洞）。所以折叠期间改走
    "朝目标点的直线"：两个对正点都在洞口中线上，直线即洞轴，能真正穿洞。
    实测蹲下直线穿洞可到场地 y=10.53（南侧），不蹲则卡在洞顶北缘 y=13.16。

    参数：
      fmap — FrameMap
      arrive_m — 判定"到达"的距离阈值，m
      max_speed — 车速上限，m/s（Arena 哨兵 speed=4.0）
    副作用：内部维护 state（0 idle / 1 running / 2 success / 3 failure）。
    """

    def __init__(self, fmap, arrive_m=0.08, max_speed=2.9):
        self.fmap = fmap
        self.arrive_m = arrive_m
        self.max_speed = max_speed
        self.state = 0
        self.goal_arena = None
        self.straight = False
        self.goal_key = None
        self.precise = False
        self.routing_source = None
        self.routing_arena = None
        self.plan_arena = []
        self.crossing_axis_arena = None
        self.exit_clear_arena = None
        self.exit_axis_arena = None
        self.corridor = None
        self.lateral_integral=0.
        self.longitudinal_integral=0.

    def prepare(self, arena, robot):
        if self.routing_source is not arena:
            self.routing_source = arena
            self.routing_arena = sentry_routing_map(arena)
            prepare=getattr(sdk,"_prepare_chapter4",None)
            if prepare is not None:
                # Warm both envelopes before live ROS freshness timers start.
                prepare(self.routing_arena,robot["team"],True)
                prepare(self.routing_arena,robot["team"],False)

    def update(self, goal_field, pose_field, robot, arena, straight=False,
               precise=False, revision=0, corridor=None):
        """Navigation goal owns its path until completion/cancel; never replan out of a tunnel.

        Alignment goals require <=8 cm position error and <=0.12 m/s actual speed.
        Success remains latched for that goal; a new ROS goal/cancel resets it.
        """
        key = (tuple(goal_field) if goal_field is not None else None, revision)
        if key != self.goal_key:
            self.goal_key = key
            self.state = 0
            self.straight = bool(straight)
            self.precise = bool(precise)
            self.corridor=corridor
            self.lateral_integral=0.
            self.longitudinal_integral=0.
            self.crossing_axis_arena = None
            if self.straight and goal_field is not None:
                goal=self.fmap.nav_to_arena_xy(*goal_field)
                dx,dy=goal[0]-robot['x'],goal[1]-robot['y']
                length=math.hypot(dx,dy)
                if length>1e-6:self.crossing_axis_arena=(dx/length,dy/length)
            if self.straight and self.corridor is not None:
                _,a,_,b,field_axis,_=self.corridor
                arena_axis=self.fmap.nav_to_arena_vec(*field_axis)
                direction=1. if sum((goal_field[i]-pose_field[i])*field_axis[i] for i in range(2))>=0 else -1.
                self.crossing_axis_arena=tuple(direction*x for x in arena_axis)
        if goal_field is None:
            self.state = 0
            self.goal_arena = None
            self.plan_arena = []
            self.straight = False
            return (0.0, 0.0)
        self.goal_arena = self.fmap.nav_to_arena_xy(*goal_field)
        self.prepare(arena,robot)
        radius=max(.47,float(robot.get('radius',.42)))
        start=(robot["x"],robot["y"])
        self.plan_arena=[start,self.goal_arena]
        if bumps_clearance(arena,self.goal_arena,radius=radius)<=.01:
            self.state=3  # A discrete point never authorizes forbidden terrain.
            return (0.,0.)
        if self.state == 2:
            return (0.0, 0.0)
        gx, gy = goal_field
        px, py = pose_field
        distance = math.hypot(gx-px, gy-py)
        tolerance = 0.025 if self.precise else self.arrive_m
        measured_speed = math.hypot(robot['vx'],robot['vy'])
        cross_error=0.;axis=None
        if self.corridor is not None:
            _,origin,_,_,field_axis,_=self.corridor
            axis=self.fmap.nav_to_arena_vec(*field_axis)
            origin=self.fmap.nav_to_arena_xy(*origin)
            lateral=(-axis[1],axis[0])
            cross_error=sum((start[i]-origin[i])*lateral[i] for i in range(2))
        self.state = 1
        if distance <= tolerance and (axis is None or abs(cross_error)<=.02):
            if measured_speed <= .12:
                self.state = 2
                if self.straight and self.precise and self.crossing_axis_arena is not None:
                    self.exit_clear_arena=tuple(self.goal_arena[i]+.55*self.crossing_axis_arena[i] for i in range(2))
                    self.exit_axis_arena=self.crossing_axis_arena
            return (0.0, 0.0)
        sdk_speed = self.max_speed
        if axis is not None and (self.straight or (self.precise and distance<.45)):
            # The configured corridor axis is fixed. Correct lateral error
            # independently of distance to the intermediate centre goal; a
            # diagonal chord from a 5 cm entrance residual can scrape a roof.
            lateral=(-axis[1],axis[0])
            along=sum((self.goal_arena[i]-start[i])*axis[i] for i in range(2))
            forward=max(-.8,min(.8,1.2*along))
            if abs(along)>.015:forward=math.copysign(max(.2,abs(forward)),along)
            # Close the velocity loop on the exported physical speed. The new
            # road portal is a ramp: a proportional position command alone can
            # balance gravity before the centre target and stall indefinitely.
            measured_forward=robot['vx']*axis[0]+robot['vy']*axis[1]
            self.longitudinal_integral=max(-.65,min(.65,
                self.longitudinal_integral+.1*(forward-measured_forward)))
            forward=max(-.8,min(.8,forward+self.longitudinal_integral))
            measured_lateral=robot['vx']*lateral[0]+robot['vy']*lateral[1]
            if abs(cross_error)>.02:
                self.lateral_integral=max(-.2,min(.2,self.lateral_integral+.1*cross_error))
            else:self.lateral_integral=0.
            lateral_speed=max(-.5,min(.5,-4.*cross_error-2.*self.lateral_integral-1.5*measured_lateral))
            if abs(cross_error)>.02:
                # Alignment is completed before advancing under a narrow roof.
                forward=0.
                self.longitudinal_integral=0.
                if abs(measured_lateral)<.05:
                    lateral_speed=math.copysign(max(.22,abs(lateral_speed)),-cross_error)
            velocity=tuple(axis[i]*forward+lateral[i]*lateral_speed for i in range(2))
            magnitude=math.hypot(*velocity)
            if magnitude>.8:velocity=tuple(v*.8/magnitude for v in velocity)
            end=tuple(start[i]+velocity[i]*.3 for i in range(2))
            if bumps_clearance(arena,start,end,radius+.02)<=0:
                self.state=3;return (0.,0.)
            return velocity
        if self.precise and distance < .45:
            # Near an alignment point, correct the final residual directly;
            # SDK's obstacle margin must not push the target off the tunnel axis.
            dx, dy = self.goal_arena[0]-robot['x'], self.goal_arena[1]-robot['y']
            length = math.hypot(dx,dy)
            ux, uy = dx/length, dy/length
        else:
            if self.exit_clear_arena is not None and math.dist(start,self.exit_clear_arena)<.15:
                self.exit_clear_arena=None
            if self.exit_clear_arena is not None:
                # The exit alignment may lie within a side-wall's inflated
                # turning envelope. Finish an axial exit before turning toward
                # the next tactical point; submit both legs as one real plan.
                initial=self.exit_clear_arena
                self.plan_arena=[]
                for extension in (0.,.25,.5,.75,1.):
                    direction=self.exit_axis_arena
                    if direction is None:direction=(0.,0.)
                    connector=tuple(initial[i]+extension*direction[i] for i in range(2))
                    boundary_margin=float(robot.get('radius',.42))+.02
                    if not boundary_margin<connector[0]<28-boundary_margin or not boundary_margin<connector[1]<15-boundary_margin:
                        continue
                    first=remaining_route(sdk,robot,connector,self.routing_arena,radius)
                    planning_start=dict(robot,x=connector[0],y=connector[1])
                    second=remaining_route(sdk,planning_start,self.goal_arena,self.routing_arena,radius)
                    if first and second:
                        self.plan_arena=first+second[1:];self.exit_clear_arena=connector
                        break
            else:
                self.plan_arena=remaining_route(sdk,robot,self.goal_arena,self.routing_arena,radius)
            if len(self.plan_arena)<2:
                self.state=3
                return (0.,0.)
            waypoint=self.plan_arena[1]
            dx,dy=waypoint[0]-robot['x'],waypoint[1]-robot['y']
            magnitude=math.hypot(dx,dy)
            ux,uy=(dx/magnitude,dy/magnitude) if magnitude>1e-9 else (0.,0.)
            sdk_speed=min(self.max_speed,2.*magnitude)
        # Lower speed inside the narrow corridor; stopping precision is measured.
        limit = .8 if self.straight else self.max_speed
        speed = min(limit, sdk_speed, 1.2*distance)
        velocity=(ux*speed,uy*speed)
        start=(robot['x'],robot['y'])
        # Look ahead beyond the 10 Hz command hold, including braking margin.
        end=(start[0]+velocity[0]*.3,start[1]+velocity[1]*.3)
        if bumps_clearance(arena,start,end,radius+.02)<=0:
            self.state=3
            return (0.,0.)
        return velocity


class EngineFoldReport:
    """把 Arena 的**真实机构状态**翻成决策层要的折叠码。

    为什么不再计时：折叠时长由引擎按型号码的 `transform_time_s` 自己推进
    （`physics.rs`：`transform_progress = approach(..., PHYSICS_DT / transform_time_s)`），
    而且**会被几何挡住**——顶上不够高时引擎拒绝继续变形，进度停在中间。用桥自己的
    计时器回报"已折叠"就是在编数据：车其实没折下去，决策层却以为可以过洞了。
    所以这里只读引擎：`transform_progress`（0→1）+ `crouched`。

    返回值语义（与电控 B1 约定一致）：
      0 未知 / 1 折叠中 / 2 已折叠 / 3 展开中 / 4 已展开
    """

    UNKNOWN, FOLDING, FOLDED, UNFOLDING, UNFOLDED = 0, 1, 2, 3, 4

    def __init__(self):
        self._prev = None
        self._dir = None  # 上一次的变形方向；卡在中间时沿用它

    def update(self, sentry):
        """参数 sentry — 引擎这一拍的我方哨兵状态 dict。返回折叠码 0–4。副作用：记住进度。"""
        if not sentry.get("transform_allowed"):
            # 没有变形执行器的型号（如 2771）：引擎只有 `crouch` 电平，瞬间切换、没有中间态。
            if "crouched" not in sentry:
                return self.UNKNOWN
            return self.FOLDED if sentry["crouched"] else self.UNFOLDED
        progress = float(sentry.get("transform_progress", 0.0))
        prev, self._prev = self._prev, progress
        if progress >= 0.999:
            return self.FOLDED
        if progress <= 0.001:
            return self.UNFOLDED
        # 中间态：方向按进度增量判断；被挡住不动时沿用上一次方向
        if prev is not None and abs(progress - prev) > 1e-9:
            self._dir = self.FOLDING if progress > prev else self.UNFOLDING
        return self._dir or self.FOLDING


class FoldMechanism:
    """折叠**指令**侧：决定这一拍要不要让 Arena 把哨兵压下去（`crouch`）。

    注意这里只产生**动作**，不产生对外数据——折叠状态一律由 `EngineFoldReport`
    从引擎读真实值。计时器只用于内部判断"指令是否还在路上"，不回报给决策层。

    `fold_delay_s` 只用于抑制"指令还在路上时又发反指令"的抖动，**不参与回报**。

    为什么必须接 `crouch`：Arena 2027 哨兵型号 2771 的 `transform_allowed=false`
    （没有折叠执行器），但引擎对哨兵**专门支持 `crouch` 动作**
    （physics.rs：`if r.role == "sentry" && !r.transform_allowed && r.crouched != a.crouch`；
    带 `transform_allowed` 的型号走引擎的 transform 分支，不再吃这条 crouch）：
    蹲下后 `muzzle_height_m` 从 0.45 降到 0.185，车体顶部从 ≈0.665 降到 ≈0.205。
    这是**过洞的硬要求**，不是画面效果——公路隧道洞顶底面只有 0.514 m，
    实测不蹲会卡在洞顶北缘（场地 y=13.16），蹲下才能穿到南侧（y=10.53）。

    参数 fold_delay_s — 折叠/展开各需要的时长，s。
    副作用：内部维护 state 与目标状态、计时；`crouch` 属性供动作组装读取。
    """

    UNKNOWN, FOLDING, FOLDED, UNFOLDING, UNFOLDED = 0, 1, 2, 3, 4

    def __init__(self, fold_delay_s=0.6):
        self.delay = fold_delay_s
        self.state = self.UNFOLDED  # 开局默认已展开
        self._target = None
        self._until = 0.0

    @property
    def crouch(self):
        """这一拍是否该让 Arena 把哨兵蹲下。

        返回：bool。折叠中/已折叠都算蹲下——`crouch` 是电平量，引擎自己按
        `transform_time_s` 平滑过渡，所以指令一到就该置位，不必等计时走完。
        副作用：无。
        """
        return self.state in (self.FOLDING, self.FOLDED)

    def command(self, cmd, now):
        """收到折叠指令：1 折叠 / 2 展开。

        参数：cmd — 1/2，其他值忽略；now — 当前单调秒。
        副作用：切换到"折叠中/展开中"并开始计时。

        注意：决策层会**每 tick 重发**同一条折叠指令（它是电平，不是脉冲）。
        所以这里必须幂等——已经在去往目标状态的路上就直接返回，绝不能重置计时器，
        否则每次重发都把 _until 往后推，状态机永远停在"折叠中"，车会卡在对正点不动。
        """
        if cmd == 1:
            if self.state == self.FOLDED or self._target == self.FOLDED:
                return  # 已折叠 / 正在折叠：重发不重置计时
            self.state = self.FOLDING
            self._target = self.FOLDED
            self._until = now + self.delay
        elif cmd == 2:
            if self.state == self.UNFOLDED or self._target == self.UNFOLDED:
                return  # 已展开 / 正在展开：重发不重置计时
            self.state = self.UNFOLDING
            self._target = self.UNFOLDED
            self._until = now + self.delay

    def tick(self, now):
        """推进状态机。参数 now — 当前单调秒。副作用：到点后切到目标状态。"""
        if self._target is not None and now >= self._until:
            self.state = self._target
            self._target = None


def aim_bearing(own_pose, target_xy):
    """算目标在**车体系**下的方位角。

    参数：own_pose — (x, y, yaw) 场地系；target_xy — (x, y) 场地系。
    返回：方位角 rad，0 = 正前，逆时针为正（车体系 y 向左）。
    副作用：无。
    """
    dx = target_xy[0] - own_pose[0]
    dy = target_xy[1] - own_pose[1]
    return math.atan2(dy, dx) - own_pose[2]


# ============================================================ 回放录制

class ReplayRecorder:
    """把桥跑的这一局录成 Arena 3D 观战页能直接打开的回放文件。

    为什么需要：桥用的是**进程内嵌**的 Arena Match，和 Arena 自带的观战服务器
    （`python -m rmuc_arena serve`，默认 8765）是两条互不相通的通道——
    桥这一局不会出现在浏览器画面里。Arena 前端有个"载入回放"按钮
    （`<input type=file accept=.json>`），所以把这一局录成 `rmuc-replay-v4`
    就能拖进去看真正的 3D 画面。

    格式要求（照 `rmuc_arena/runner.py::Battle.save` 的写法和
    `frontend/src/App.tsx::loadReplay` 的校验实现）：
      - 顶层 `format` 必须是 `rmuc-replay-v4`
      - `metadata` 必须有 `teams.red` / `teams.blue`
      - 每帧要有 `robots` / `arena` / `bases` / `teams` / `events` / `projectiles`
      - 机器人 id 必须形如 `blue-7` / `red-3`；2027 赛季固定 10 台
      - 帧数 ≤ 12001；文件 ≤ 512 MiB

    体积控制：整帧约 109 KB，8400 帧（420 s @ 20 Hz）= 约 900 MB，超限。
    所以做两件事：
      1. 把 `STATIC_FRAME_KEYS`（arena / robot_models 等，占整帧 58%）提到
         static 段只存一份；
      2. 按 `hz` 降采样（默认 10 Hz，与 Arena 自己的 10 Hz 决策同频，
         前端会插值补帧，观感不受影响）。
    降采样后 420 s 约 235 MB，稳在 512 MiB 以内。
    """

    FORMAT = "rmuc-replay-v4"   # 前端只认 v2/v3/v4，v4 才允许 static 分离
    MAX_FRAMES = 12001          # 前端硬上限，超了直接判"无效的回放"

    def __init__(self, path, metadata, static, hz=10.0, step_s=0.05):
        """参数：path — 输出 .json 路径；metadata — 回放元数据；
                 static — 全场不变的键（arena / robot_models 等）；
                 hz — 采样频率 Hz，0 或负数 = 每个物理帧都存；
                 step_s — 物理步长 s（ARENA_DT，由调用方传入，别在这里假设）。"""
        self.path = Path(path)
        self.metadata = dict(metadata)
        self.static = dict(static)
        phys_hz = 1.0 / step_s if step_s > 0 else 20.0  # 物理帧频率，正常就是 20 Hz
        self.stride = max(1, int(round(phys_hz / hz))) if hz and hz > 0 else 1
        self._buf = []  # 紧凑 JSON 字节串；降采样后 4200 帧约 235 MB
        self._count = 0
        self.closed = False

    def maybe_add(self, frame):
        """按采样间隔决定要不要存这一帧。副作用：写入暂存文件。"""
        if self.closed:
            return
        if self._count % self.stride != 0:
            self._count += 1
            return
        self._count += 1
        if len(self._buf) >= self.MAX_FRAMES:
            # 帧数到顶就拉大间隔，宁可稀疏也不能让前端判无效
            self.stride *= 2
            return
        # static 里的键不重复存（v4 播放时前端会把 static 合回来）
        slim = {k: v for k, v in frame.items() if k not in self.static}
        try:
            raw = json.dumps(slim, ensure_ascii=False, separators=(",", ":"),
                             allow_nan=False).encode()
        except ValueError:
            return  # 有 NaN/inf 的帧直接丢掉，写了整份回放都会坏
        self._buf.append(raw)

    def close(self):
        """写出回放文件。副作用：落盘、关闭暂存。"""
        if self.closed:
            return
        self.closed = True
        try:
            frames = self._buf
            if not frames:
                return
            self.path.parent.mkdir(parents=True, exist_ok=True)
            with self.path.open("wb") as out:
                out.write(b'{"format":"' + self.FORMAT.encode() + b'","metadata":')
                out.write(json.dumps(self.metadata, ensure_ascii=False,
                                     separators=(",", ":")).encode())
                out.write(b',"static":')
                out.write(json.dumps(self.static, ensure_ascii=False,
                                     separators=(",", ":")).encode())
                out.write(b',"frames":[')
                out.write(b",".join(frames))
                out.write(b'],"actions":[],"diagnostics":[]}')
        finally:
            self._buf = []


# ============================================================ 策略

def serial_chassis_action(serial,sentry,fmap):
    """Translate the received PTY velocity once, including explicit zero yaw."""
    cvx,cvy,w=serial.velocity()
    ax,ay=fmap.nav_to_arena_vec(cvx,cvy)
    speed=float(sentry['speed_reference_mps'])*(.5 if sentry['crouched'] else 1.)
    if not math.isfinite(speed) or speed<=0:
        raise ValueError('invalid physical chassis speed reference')
    if serial.mode==0:
        ax,ay,w=0.,0.,0.
    magnitude=math.hypot(ax,ay)
    if magnitude>1e-6:
        scale=min(1.,magnitude/speed)
        move=[ax/magnitude*scale,ay/magnitude*scale]
    else:move=[0.,0.]
    # Omitting zero would ask Arena to rotate toward the translation course.
    return dict(move=move,yaw_rate=max(-12.,min(12.,-w))),[cvx,cvy,w]


class SentryPolicy:
    """哨兵这一路的"策略"：把 ROS 指令翻译成 Arena 动作。

    做什么：每 100 ms（Arena 策略周期）被调用一次，输入是仿真 observation，
            输出是哨兵槽位的动作 dict。中间所有真值走 ROS 发布，所有指令从 ROS 读。
    参数：bridge / fmap / nav / fold / own_team / enemy_team / region_source
    副作用：发布 8 个话题；消费 bridge 的锁存指令。
    """

    def __init__(self, bridge, fmap, nav, fold, own_team, enemy_team, region_source="none"):
        self.arena = None  # 由 main 在 Match 建好后灌入（避障寻路要用）
        self.bridge = bridge
        self.fmap = fmap
        self.nav = nav
        self.fold = fold
        self.fold_report = EngineFoldReport()  # 折叠码只从引擎读，不从计时器编
        self.own_team = own_team
        self.enemy_team = enemy_team
        self.region_source = region_source
        self.points = []
        self.tunnel_mon = None      # TunnelMonitor，main() 里用 decision.yaml 的隧道建
        self.last_pose = (0.0, 0.0, 0.0)
        self.ticks = 0
        self.last_execution = None

    def _sentry(self, obs):
        """从 observation 里挑出我方哨兵。返回 RobotState dict；找不到时抛异常。"""
        for r in obs["robots"]:
            if int(r["slot"]) == SENTRY_SLOT:
                return r
        raise RuntimeError("observation 里没有哨兵槽位，检查 --own-team 与阵容")

    def decide(self, obs, frame):
        """一拍：发真值 → 收指令 → 出动作。

        参数 obs — 本车 Arena observation（dict，按阵营/视野裁剪过）；
              frame — 全场真值帧（match.step() 返回值，雷达用）。
        返回：Arena 动作 dict（move/aim/pitch/fire/buy_ammo/remote_heal/...）。
        副作用：发布 ROS 话题；更新内部状态。
        """
        self.ticks += 1
        sentry = self._sentry(obs)
        # 必须用 .to_msg() 换成 builtin_interfaces/msg/Time：直接塞 rclpy.time.Time
        # 会在 rclpy 的 C 层做类型断言时崩掉进程（不是 Python 异常，是 abort）。
        stamp = self.bridge.node.get_clock().now().to_msg()

        # ---- 1. 位姿换算到场地系
        fx, fy = self.fmap.to_nav_xy(sentry["x"], sentry["y"])
        fyaw = self.fmap.to_nav_yaw(sentry["heading"])
        avx, avy = self.fmap.to_nav_vec(sentry["vx"], sentry["vy"])
        pose = (fx, fy, fyaw)
        self.last_pose = pose

        # ---- 2. 发布真值（仿真 → ROS）
        self.bridge.publish_odom(fx, fy, fyaw, avx, avy, stamp)
        self.bridge.serial.pump()
        self.bridge.serial.referee(obs, sentry, frame, self.fmap)
        if self.region_source == "nearest_point":
            self.bridge.publish_region(region_from_points(self.points, fx, fy))
        # 过洞统计（纯诊断，不改任何输出）：区域翻转 ≠ 过洞，必须另立几何判据
        if self.tunnel_mon is not None:
            self.tunnel_mon.update(fx, fy)
        self.bridge.publish_radar(frame, obs, self.fmap, self.own_team, self.enemy_team, stamp)

        # 自瞄跟踪列表：把视野内的敌人按距离排序报上去
        targets = []
        for e in obs["enemies"]:
            if not e["alive"] or int(e["slot"]) not in (1,3,4,7):
                continue
            ex, ey = self.fmap.to_nav_xy(e["x"], e["y"])
            dist = math.hypot(ex - fx, ey - fy)
            targets.append((int(e["slot"]) + (100 if self.enemy_team == "blue" else 0),
                            dist, math.atan2(math.sin(sentry["aim"]-math.atan2(e['y']-sentry['y'],e['x']-sentry['x'])),
                                            math.cos(sentry["aim"]-math.atan2(e['y']-sentry['y'],e['x']-sentry['x'])))))
        targets.sort(key=lambda t: t[1])
        # 曝光时刻 = 这帧观测的仿真时刻，不是发布时刻（A4 约定）
        self.bridge.publish_aim_targets(targets, int(float(obs.get("time", 0.0)) * 1e6))

        # ---- 3. 取决策层指令（ROS → 仿真）
        orders = self.bridge.take_orders()

        # 3a. 折叠指令（先于导航：导航要用本拍的折叠状态决定走不走直线）
        now_s = time.monotonic()
        self.fold.command(orders["fold_cmd"], now_s)
        self.fold.tick(now_s)
        # 回报的是**引擎真实机构状态**，不是桥的计时器：车被洞顶挡住折不下去时，
        # 决策层必须看到"折叠中"并超时兜底，而不是被桥骗成"已折叠"。
        self.bridge.serial.chassis(sentry, self.fmap, self.fold_report.update(sentry))

        # 3b. 导航：目标点 → 速度方向（Arena 系）；回报导航状态。
        #     要穿洞时走直线——sdk.navigate 会把 0.80 m 的洞口判成封死并绕行。
        #     判据是几何的（车与目标分居洞口两侧），**不能**用折叠状态：决策层
        #     中止过洞时故意不展开，用折叠状态会让之后所有导航都变直线并撞墙。
        goal = orders["goal"]
        straight = False
        if goal is not None and self.tunnel_mon is not None:
            straight = self.tunnel_mon.crossing(fx, fy, goal[0], goal[1]) is not None
        corridor=None
        if goal is not None and self.tunnel_mon is not None:
            corridor=next((c for c in self.tunnel_mon.corridors
                           if any(math.dist(goal,p)<.01 for p in c[1:4])),None)
        nvx, nvy = self.nav.update(goal, (fx, fy), sentry, self.arena, straight=straight,
            precise=self.tunnel_mon.is_alignment(goal) if self.tunnel_mon else False,
            revision=orders["goal_revision"],corridor=corridor)
        self.bridge.publish_nav_status(self.nav.state)
        if os.environ.get("BRIDGE_DEBUG_NAV"):
            print(f"[NAV] t={self.ticks} 车=({fx:.2f},{fy:.2f}) z={sentry['z']:.3f} 目标={goal} "
                  f"straight={self.nav.straight} nv=({nvx:.2f},{nvy:.2f}) 折叠={self.fold.state} "
                  f"区域={region_from_points(self.points, fx, fy)}", flush=True)

        # Navigation commands go through the same velocity ROS topic and serial bridge.
        # No goal -> do not fight the decision node's explicit stop command.
        if goal is not None:
            self.bridge.publish_velocity(nvx,nvy)
        self.bridge.serial.pump()
        chassis_action,applied_velocity=serial_chassis_action(self.bridge.serial,sentry,self.fmap)

        # Aim adapter follows typed intentions; outpost indices are not robot IDs.
        kind, tid, fire, free = orders["attack"]
        aim = float(sentry["aim"])
        target = None
        if kind == 1:
            target = next((e for e in obs['enemies'] if e['alive'] and int(e['slot']) in (1,3,4,7)
                and int(e['slot'])+(100 if self.enemy_team=='blue' else 0)==tid), None)
        elif kind == 2 and tid in (0,1):
            candidate = obs['referee']['outposts'][self.own_team if tid==0 else self.enemy_team]
            if candidate['hp'] > 0 and candidate['owner'] == self.enemy_team: target = candidate
        elif free:
            candidates=[e for e in obs['enemies'] if e['alive'] and int(e['slot']) in (1,3,4,7)]
            if candidates: target=min(candidates,key=lambda e:math.hypot(e['x']-sentry['x'],e['y']-sentry['y']))
        if target is not None:
            aim=math.atan2(target['y']-sentry['y'],target['x']-sentry['x'])
        else:
            fire=False

        # ---- 4. 组装 Arena 动作
        action = {
            **chassis_action,
            "aim": aim,
            "pitch": 0.04,   # 平射；仿真里没有弹道下坠需求
            "fire": bool(fire),
        }
        # 折叠 → Arena 的 `crouch`（哨兵专属，physics.rs 里按 role=="sentry" 分支处理）。
        # 这是过洞的硬要求：洞顶底面 0.514 m，站着车体顶部 ≈0.665 m 会卡住。
        # 蹲下后 muzzle_height_m 0.45→0.185、车体顶部 ≈0.205 m，才能穿过去。
        # 电平量：展开时必须显式发 False，否则引擎会一直保持蹲姿。
        action["crouch"] = bool(self.fold.crouch)
        # 小陀螺：/cmd_spin 是底盘自转角速度（rad/s），Arena 的 yaw_rate 语义相同。
        # 注意 aim 控制的是云台（炮塔）绝对角，yaw_rate 控制车体，两者不冲突。
        action.update(self.bridge.serial.purchase_action(sentry))
        trace = orders.pop('decision_trace', None)
        goal_stamp=orders.get('goal_stamp')
        if goal_stamp is not None:
            orders['goal_stamp']={'sec':goal_stamp.sec,'nanosec':goal_stamp.nanosec}
        orders['applied_velocity'] = applied_velocity
        self.last_execution = dict(trace=trace, orders=copy.deepcopy(orders),
                                   action=copy.deepcopy(action))
        return action


# ============================================================ 主循环

def main():
    ap = argparse.ArgumentParser(description="Arena-1 仿真 ↔ ROS 2 决策层桥")
    ap.add_argument("--own-team", choices=["blue", "red"], default="blue",
                    help="我方在 Arena 里的队名（默认 blue；两侧共用同一己方点表和导航标定）")
    ap.add_argument("--config", default=str(DEFAULT_CONFIG), help="decision.yaml 路径")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--duration", type=int, default=420, help="比赛时长 s（420 = 正式）")
    ap.add_argument("--map", default="rmuc2027")
    ap.add_argument("--region-source", choices=["none", "nearest_point"], default="none",
                    help="是否发 /current_region。默认 none：桥不发明区域判据，决策层用 start_region 兜底。"
                         "nearest_point 是仿真替身（按 yaml 最近已标注点编区域码），仅供区域调试")
    ap.add_argument("--speed", type=float, default=1.0, help="仿真倍速（1.0 = 实时）")
    ap.add_argument("--no-realtime", action="store_true", help="不限速，尽可能快跑完")
    ap.add_argument("--fold-delay", type=float, default=0.6, help="折叠/展开耗时 s")
    ap.add_argument("--arrive-m", type=float, default=0.35, help="导航到达判定距离 m")
    ap.add_argument("--replay", default="", metavar="PATH",
                    help="把这一局录成 Arena 3D 观战页可打开的回放 .json（空 = 不录）")
    ap.add_argument("--replay-hz", type=float, default=10.0,
                    help="回放采样频率 Hz（默认 10，与 Arena 决策同频，前端会插值）")
    ap.add_argument("--serial-log", default="/tmp/arena-serial.log")
    ap.add_argument("--wall-seconds", type=float, default=0, help="Stop a full-rule match early for interface tests")
    ap.add_argument("--fault-plan", default="", help="JSON list: {channel,start,end}, simulation seconds")
    ap.add_argument("--result", default="", help="Write interface counters and final pose")
    ap.add_argument("--training-feedback", action="store_true",
                    help="Publish lossless reward/terminal truth over ROS after collector handshake")
    ap.add_argument("--training-log", default="", help="Optional exact training feedback JSONL audit")
    ap.add_argument("--training-ready-timeout", type=float, default=15.)
    args = ap.parse_args()
    if args.no_realtime or args.speed != 1.0:
        ap.error("Production nodes use steady clocks: interface validation requires real time (speed=1)")

    if not ARENA_ROOT.is_dir():
        print(f"找不到 Arena-1：{ARENA_ROOT}（可用 ARENA_ROOT 环境变量指定）", file=sys.stderr)
        return 2
    sys.path.insert(0, str(ARENA_ROOT))

    import rclpy
    from rmuc_arena.engine import DT as ARENA_DT, POLICY_INTERVAL as ARENA_PI, Match
    from rmuc_arena import sdk as arena_sdk  # 避障寻路：sdk.navigate()

    global sdk
    sdk = arena_sdk

    cfg = load_decision_config(args.config)
    fmap = FrameMap(args.own_team,cfg["nav_to_field"])
    cfg = navigation_geometry(cfg,fmap)
    enemy_team = fmap.enemy_team

    rclpy.init()
    node = rclpy.create_node("arena_ros_bridge")
    serial = ArenaSerial(args.own_team, args.serial_log)
    bridge = InterfaceBridge(node, cfg["topics"], fmap, args.own_team, enemy_team, serial)
    nav = NavController(fmap, arrive_m=args.arrive_m)
    fold = FoldMechanism(args.fold_delay)
    policy = SentryPolicy(bridge, fmap, nav, fold, args.own_team, enemy_team, args.region_source)
    policy.points = cfg["points"]
    policy.tunnel_mon = TunnelMonitor(cfg.get("tunnels"))

    # rclpy 的 executor 跑在后台线程，主线程专心推仿真
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    node.get_logger().warn(
        f"仿真数据源：Arena-1 map={args.map} 我方={args.own_team} 敌方={enemy_team}；"
        f"本进程发出的数据仅用于仿真，不得上实车")

    match = Match(seed=args.seed, duration=args.duration, map_name=args.map, lineups={t: [{"slot": k, "model": v} for k, v in ((1,2711),(3,2731),(4,2732),(6,2761),(7,2773))] for t in ("red","blue")})
    rules = json.loads((ARENA_ROOT/"config/rules.json").read_text())
    serial.purchase_cap = int(rules["rulebook_2027"]["economy"]["ammo"]["17mm"]["team_purchase_cap"])
    policy.arena = match.arena
    # 全场真值帧：雷达要报全场敌人，而 obs["enemies"] 只是本车摄像头视野。
    # 先取一帧作为初值，之后每拍用 match.step() 的返回值刷新。
    frame = match.snapshot()
    nav.prepare(match.arena,next(r for r in frame["robots"] if r["id"]==args.own_team+"-7"))
    held = {args.own_team: {}, enemy_team: {}}
    feedback = None
    if args.training_feedback:
        from training_feedback import TrainingFeedback
        feedback = TrainingFeedback(node, args.own_team, args.training_log)
        try:
            feedback.start(frame, match.arena, args.training_ready_timeout)
        except Exception:
            match.close(); serial.close(); executor.shutdown(); spin_thread.join(timeout=3)
            feedback.close(); node.destroy_node(); rclpy.shutdown()
            raise

    # 回放录制（可选）：把这一局存成 Arena 3D 观战页能"载入回放"的 json
    recorder = None
    if args.replay:
        from rmuc_arena.engine import STATIC_FRAME_KEYS
        static = {k: frame[k] for k in STATIC_FRAME_KEYS if k in frame}
        # 阵容要从帧里的 robot.slot / robot.model_slot 反推：
        # robot_models 的键是型号（2711…）不是 slot，直接拿 slot 查会全部落空。
        seen = {}
        for r in frame.get("robots", []):
            if r.get("team") == args.own_team and "slot" in r:
                seen[r["slot"]] = r.get("model_slot", r["slot"])
        lineup = [{"slot": sl, "model": seen.get(sl, sl)} for sl in ROLES]
        recorder = ReplayRecorder(args.replay, {
            "api_version": 3,
            "engine": frame.get("engine", "rust"),
            "rules": frame.get("rules", ""),
            "season": frame.get("season", "2027"),
            "roster": frame.get("roster", {args.own_team: list(ROLES),
                                           enemy_team: list(ROLES)}),
            "test_match": args.duration != 420,
            "dt": ARENA_DT,
            "policy_interval": ARENA_PI,
            "seed": args.seed,
            "duration": args.duration,
            "map": args.map,
            "match_mode": "standard",
            "rules_hash": frame.get("rules_hash", ""),
            "engine_hash": frame.get("engine_hash", ""),
            # 前端要求 teams.red / teams.blue 都在；名字写清楚是桥跑的
            "teams": {
                args.own_team: {"name": f"27BT-UC sentry bridge ({args.own_team})",
                                "version": "bridge", "mode": "team"},
                enemy_team: {"name": "Arena idle (no opponent policy)",
                             "version": "idle", "mode": "team"},
            },
            "lineups": {args.own_team: lineup, enemy_team: lineup},
        }, static, hz=args.replay_hz, step_s=ARENA_DT)
        node.get_logger().info(
            f"回放录制已开启：{args.replay}（{args.replay_hz:g} Hz 采样）")
    faults = json.loads(Path(args.fault_plan).read_text()) if args.fault_plan else []
    started = time.monotonic()
    next_announce = 0.0  # 下次声明数据源的单调秒；0 = 立刻发第一条
    try:
        while match.status != "finished":
            if args.wall_seconds and time.monotonic()-started >= args.wall_seconds:
                break
            active = {f['channel'] for f in faults if f['start'] <= frame['time'] < f['end']}
            serial.suppress_referee = 'referee' in active
            serial.suppress_chassis = 'chassis' in active
            bridge.faults = active
            # 声明数据源：每 1 s 发一次。实车模式下决策层靠它挡住仿真数据，
            # 所以必须周期性重发（晚启动的决策层也要能收到）。
            now_mono = time.monotonic()
            if now_mono >= next_announce:
                bridge.announce_source()
                next_announce = now_mono + 1.0

            if match.tick % ARENA_PI == 0:
                obs = match.observation(args.own_team, [SENTRY_SLOT])
                action = policy.decide(obs, frame)
                held = {args.own_team: {str(SENTRY_SLOT): action}, enemy_team: {}}

            execution = copy.deepcopy(policy.last_execution)
            if execution is not None:
                execution['action'] = copy.deepcopy(held[args.own_team][str(SENTRY_SLOT)])
            frame = match.step(held)
            if feedback is not None:
                feedback.publish(frame, execution)
            # Purchase commands are edge-triggered; held movement may span physics steps.
            for action in held.get(args.own_team, {}).values():
                action.pop('buy_ammo', None); action.pop('remote_heal', None)
            if bridge.trace is not None:
                trace = dict(bridge.trace)
                trace['team'] = args.own_team
                trace['test_policy'] = os.environ.get('SENTRY_TEST_POLICY') == '1'
                trace['target_xy'] = list(fmap.nav_to_referee_xy(*bridge.goal)) if bridge.goal is not None else None
                frame['sentry_decision'] = trace
            if recorder is not None:
                recorder.maybe_add(frame)

            # 实时节流：让仿真按真实时间推进，否则 ROS 时间戳/频率会被压缩
            if not args.no_realtime:
                target = started + (match.tick * ARENA_DT) / args.speed
                delay = target - time.monotonic()
                if delay > 0:
                    time.sleep(delay)

            if match.tick % 40 == 0:
                s = policy.last_pose
                node.get_logger().info(
                    f"t={frame.get('time', 0):6.1f}s tick={match.tick:5d} "
                    f"NAV=({s[0]:6.2f},{s[1]:6.2f}) 区域={region_from_points(policy.points, s[0], s[1])} "
                    f"折叠={fold.state} 导航={nav.state} 指令={len(bridge.rx_count)} 类")
    except KeyboardInterrupt:
        node.get_logger().info("收到 Ctrl-C，收尾退出")
    finally:
        if feedback is not None:
            if frame.get('status') != 'finished': feedback.truncate()
            feedback.close()
        # 过洞验收：区域翻转 ≠ 过洞，这里打印纯几何统计（车心是否真进过隧道矩形）
        try:
            node.get_logger().info(policy.tunnel_mon.summary())
        except Exception:
            pass
        if recorder is not None:
            try:
                recorder.close()
                node.get_logger().info(f"回放已写出：{args.replay}")
            except Exception as exc:            # 录制失败不能拖垮整局收尾
                node.get_logger().warn(f"回放写出失败：{exc}")
        try:
            match.close()
        except Exception:
            pass
        if args.result:
            Path(args.result).write_text(json.dumps({'serial_rx': serial.rx_count, 'serial_tx': serial.tx_count,
                'ros_rx': bridge.rx_count, 'purchases': serial.counts, 'bad_commands': serial.bad_commands,
                'final_pose': policy.last_pose, 'tunnel_entries': policy.tunnel_mon.counts,
                'time': frame.get('time',0)}, indent=2))
        serial.close()
        executor.shutdown()
        spin_thread.join(timeout=3)
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
