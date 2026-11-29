"""Simulation-only navigation substitute, extracted from the legacy Arena adapter.
Uses physical motion and measured stop; not a real Nav2 validation.
FrameMap maps Arena -> official -> own-side -> map, matching current A/B.
Calibration scale is deliberately fixed to 1 for this diagnostic harness.
"""
import math
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from navigation_constraints import bumps_clearance, sentry_routing_map
from nav_plan import remaining_route
FIELD_W, FIELD_H = 28., 15.
sdk = None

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
        self.plan_goal_key = None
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
        # Straight corridor legs follow [start, goal] directly. Any other goal
        # must not seed a direct plan here: a latched detour would be clobbered
        # every tick and the robot would steer straight through forbidden
        # terrain the engine clamps (observed wedged at the base pedestal).
        if self.straight:
            self.plan_arena=[start,self.goal_arena]
        elif self.plan_goal_key != key:
            self.plan_arena=[]
            self.plan_goal_key=None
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
                        self.plan_goal_key=key
                        break
            else:
                # A goal owns its route: replanning every tick let two
                # near-equal detours flip each time the robot crossed a
                # graph vertex's .3 m already-reached ring, commanding
                # antipodal velocities and pinning the robot at spawn.
                # Latch the route per goal; advance waypoints as reached
                # and replan only when the next leg is no longer clear.
                if (self.plan_goal_key != key or len(self.plan_arena) < 2 or
                        bumps_clearance(self.routing_arena, start,
                                        self.plan_arena[1], radius) <= 0):
                    self.plan_arena = remaining_route(sdk, robot, self.goal_arena,
                                                      self.routing_arena, radius)
                    self.plan_goal_key = key if len(self.plan_arena) >= 2 else None
                while (len(self.plan_arena) > 2 and
                        math.dist(start, self.plan_arena[1]) < .25):
                    self.plan_arena.pop(0)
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
