#!/usr/bin/env python3
"""Single-case production A/B/C harness; simulation side only, no RL/rewards.

Nav2 actions are implemented by an Arena navigation substitute, not Nav2 itself.
Use an isolated ROS domain. By default a separate test driver submits A/B/C
interfaces. --decision instead runs the production unified decision+A/C node;
this remains a physical diagnostic without an RL actor or learning updates.
"""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import threading
import time
import yaml

from lower_machine import LowerMachine
import navigation
from navigation_constraints import bumps_clearance

PRODUCTION = Path('/home/chengdong/27BT-UC')
ARENA = Path('/home/chengdong/rl_workspace/arena1_sim')


class OwnMap:
    """Map frame is the production decision frame under explicit identity T."""

    def __init__(self, team):
        self.team = team

    def to_nav_xy(self, arena_x, arena_y):
        if self.team == 'red':
            return arena_x, 15.0-arena_y
        return 28.0-arena_x, arena_y

    @staticmethod
    def to_referee_xy(arena_x, arena_y):
        return arena_x, 15.0-arena_y

    def nav_to_arena_xy(self, x, y):
        if self.team == 'red':
            return x, 15.0-y
        return 28.0-x, y

    def nav_to_arena_vec(self, vx, vy):
        return (vx, -vy) if self.team == 'red' else (-vx, vy)

    def to_nav_yaw(self, yaw):
        result = -yaw if self.team == 'red' else math.pi-yaw
        return math.atan2(math.sin(result), math.cos(result))


def _point_segment_distance(point, start, end):
    dx, dy = end[0]-start[0], end[1]-start[1]
    length2 = dx*dx + dy*dy
    if length2 <= 1e-12:
        return math.dist(point, start)
    u = max(0., min(1., ((point[0]-start[0])*dx + (point[1]-start[1])*dy)/length2))
    return math.hypot(point[0]-start[0]-u*dx, point[1]-start[1]-u*dy)


def _segment_distance(a, b, c, d):
    def cross(p, q, r):
        return (q[0]-p[0])*(r[1]-p[1]) - (q[1]-p[1])*(r[0]-p[0])

    if (cross(a, b, c)*cross(a, b, d) <= 0 and
            cross(c, d, a)*cross(c, d, b) <= 0):
        return 0.
    return min(_point_segment_distance(a, c, d), _point_segment_distance(b, c, d),
               _point_segment_distance(c, a, b), _point_segment_distance(d, a, b))


def _swept_obstacle_clear(arena, start, end, radius):
    for obstacle in arena.get('obstacles', ()):
        angle = float(obstacle.get('rotation', 0.))
        cosine, sine = math.cos(angle), math.sin(angle)
        cx = float(obstacle['x']) + float(obstacle['w'])/2
        cy = float(obstacle['y']) + float(obstacle['h'])/2
        hx, hy = float(obstacle['w'])/2, float(obstacle['h'])/2
        corners = []
        for x, y in ((-hx,-hy),(hx,-hy),(hx,hy),(-hx,hy)):
            corners.append((cx+cosine*x-sine*y, cy+sine*x+cosine*y))
        if min(_segment_distance(start, end, corners[i], corners[(i+1)%4])
               for i in range(4)) <= radius:
            return False
    return True


def _strict_sdk_route_clear(sdk, arena, robot, route):
    if len(route) < 2:
        return False
    folded = float(robot.get('transform_progress', 0.)) >= .99
    _, _, clear, inside = sdk._prepare_chapter4(arena, robot['team'], folded)
    start_ignore = inside(route[0], True)
    goal_ignore = inside(route[-1])
    for index, (start, end) in enumerate(zip(route, route[1:])):
        ignored = {}
        if index == 0:
            ignored.update(start_ignore)
        if index == len(route)-2:
            ignored.update(dict.fromkeys(goal_ignore))
        if not clear(start, end, ignored, True):
            return False
    return True


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--team', required=True, choices=['red', 'blue'])
    ap.add_argument('--output', required=True, type=Path)
    ap.add_argument('--domain', required=True, type=int)
    ap.add_argument('--seconds', type=float, default=120.)
    ap.add_argument('--duration', type=int, default=420)
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--round-reset', action='store_true',
        help='Reset Arena and virtual lower-machine state for one new round without restarting ROS nodes')
    ap.add_argument('--probe', action='store_true', help='Submit one real A request, B goal and C command')
    ap.add_argument('--decision', action='store_true',
        help='Run production fixed-opening decision with its owned A/C; no RL actor or learning')
    ap.add_argument('--probe-posture', action='store_true',
        help='Submit one A posture intent through the production bridge')
    ap.add_argument('--probe-route', nargs='+', type=int, default=[45],
        help='Ordered B point ids for one diagnostic sequence')
    ap.add_argument('--operator-plan', type=Path, help='JSON list: {at: wall seconds, x,y: official coordinates}')
    ap.add_argument('--scenario', type=Path, help='Arena initial conditions JSON; never live teleport')
    ap.add_argument('--config', type=Path, help='Optional simulation-only B configuration copy')
    ap.add_argument('--production-root', type=Path, default=PRODUCTION)
    ap.add_argument('--arena-root', type=Path, default=ARENA)
    args = ap.parse_args()
    if not 1 <= args.domain <= 232: ap.error('use isolated domain 1..232')
    if args.seconds <= 0 or not 1 <= args.duration <= 420: ap.error('invalid duration')
    if args.decision and (args.probe or args.probe_posture):
        ap.error('--decision cannot compete with diagnostic probe intents')
    if args.round_reset and args.seconds < 2*args.duration+2:
        ap.error('--round-reset needs enough wall time for two full rounds and the reset interval')
    if args.output.exists(): ap.error('output must be a new directory')
    operator_plan = json.loads(args.operator_plan.read_text()) if args.operator_plan else []
    if any(set(item) != {'at','x','y'} or not all(math.isfinite(float(item[k])) for k in ('at','x','y'))
           or item['at'] < 0 for item in operator_plan): ap.error('invalid operator plan')
    operator_plan.sort(key=lambda item: item['at'])
    args.output.mkdir(parents=True)
    os.environ['ROS_DOMAIN_ID'] = str(args.domain)
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    sys.path.insert(0, str(args.arena_root))
    from rmuc_arena.engine import Match
    from rmuc_arena import sdk
    navigation.sdk = sdk
    import rclpy
    from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from nav2_msgs.action import NavigateToPose, NavigateThroughPoses
    from nav_msgs.msg import Odometry
    from rm2027_interfaces.action import NavigationTarget
    from rm2027_interfaces.msg import (AimCommand, AimReceipt, RefereeIntent,
                                        RefereeResult, RefereeState)
    from std_msgs.msg import UInt8

    cfg_source = args.config or args.production_root/'src/sentry_decide/config/decision.yaml'
    cfg = yaml.safe_load(cfg_source.read_text())
    geometry = Path(cfg.get('geometry', 'geometry'))
    if not geometry.is_absolute(): geometry = cfg_source.parent/geometry
    cfg['geometry'] = str(geometry.resolve())
    cfg.pop('map_calibration', None)
    # Explicit diagnostic identity calibration; no production file is edited.
    cfg['nav_to_field'] = dict(enabled=True, dx=0., dy=0., dyaw_deg=0., scale=1.)
    cfg.setdefault('caps', {})['has_fold'] = True
    config_path = args.output/'b.sim.yaml'
    config_path.write_text(yaml.safe_dump(cfg, allow_unicode=True))
    tunnels = yaml.safe_load((geometry/'tunnels.yaml').read_text())['tunnels']
    fmap = OwnMap(args.team)
    nav = navigation.NavController(fmap)
    monitor = navigation.TunnelMonitor(tunnels)
    fold_report = navigation.EngineFoldReport()
    stream = (args.output/'events.jsonl').open('w')
    lock = threading.RLock()
    sources = list(Path(__file__).parent.glob('*.py')) + [Path(__file__).with_name('wire_fields.json')]
    sources += list(geometry.glob('*.yaml')) + [cfg_source, config_path, args.arena_root/'config/rules.json',
        args.arena_root/'simulation/target/release/rmuc-sim',
        args.arena_root/'simulation/src/lib.rs', args.arena_root/'simulation/src/physics.rs',
        args.arena_root/'simulation/src/training_scenario.rs',
        args.arena_root/'rmuc_arena/engine.py', args.arena_root/'rmuc_arena/sdk.py',
        Path(__file__).resolve().parents[1]/'tools'/'nav_plan.py',
        Path(__file__).resolve().parents[1]/'tools'/'navigation_constraints.py']
    if args.scenario: sources.append(args.scenario)
    if args.operator_plan: sources.append(args.operator_plan)
    sources += list((args.production_root/'src/sentry_decide/src').glob('*executor*.cpp'))
    sources += [args.production_root/'src/sentry_decide/src/navigation_ros.cpp',
                args.production_root/'src/sentry_decide/src/navigation_bt_nodes.cpp',
                args.production_root/'src/ros2_libxr/include/ros2_libxr/referee_pack.hpp']
    for package, binary in (('ros2_libxr','ros2_libxr_node'),
        ('sentry_decide','referee_executor_node'), ('sentry_decide','navigation_executor_node'),
        ('sentry_decide','aim_executor_node')):
        sources.append(args.production_root/f'install/{package}/lib/{package}/{binary}')
    if args.decision:
        sources.append(args.production_root/'install/sentry_decide/lib/sentry_decide/sentry_decide_node')
        sources += [args.production_root/'src/sentry_decide'/p for p in (
            'src/main.cpp', 'src/bt_nodes.cpp', 'src/fixed_opening.cpp', 'src/navigation_core.cpp',
            'include/sentry_decide/fixed_opening.hpp', 'include/sentry_decide/business_arrival.hpp',
            'trees/main.xml', 'trees/decision.xml')]
    hashes = {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in sources}
    (args.output/'source_manifest.json').write_text(json.dumps(hashes, indent=2)+'\n')
    start = time.monotonic()

    def record(kind, data):
        with lock:
            stream.write(json.dumps(dict(t=time.monotonic()-start, kind=kind, data=data), allow_nan=False)+'\n')

    lower = LowerMachine(args.team, record)
    processes, logs = [], []
    match = None
    ros = None
    thread = None
    failure = None
    ready = False
    stage = 0
    phase = 0
    task = None
    revision = 0
    aim = None
    closed = False
    probe_sent = dict(a=False, b=False, c=False, posture=False)
    probe_route_index = {'sent': -1, 'next': 0}
    round_number = 1
    round_finished_at = None

    def spawn(package, name, params):
        exe = args.production_root/f'install/{package}/lib/{package}/{name}'
        log = (args.output/(name+'.log')).open('w')
        logs.append(log)
        command = [str(exe), '--ros-args']
        for key, value in params.items(): command += ['-p', f'{key}:={value}']
        processes.append(subprocess.Popen(command, stdout=log, stderr=log))

    rclpy.init()
    node = rclpy.create_node('executor_arena_adapter')
    odom_pub = node.create_publisher(Odometry, '/odom', 10)
    receipt_pub = node.create_publisher(AimReceipt, '/aim_executor/receipt', 10)
    referee_intent_pub = node.create_publisher(RefereeIntent, '/referee/intent', 10)
    aim_intent_pub = node.create_publisher(AimCommand, '/aim_executor/intent', 10)
    nav_client = ActionClient(node, NavigationTarget, '/navigation_executor/navigate')

    def on_referee_result(message):
        record('probe_a_result', dict(request_id=message.request_id,
            operation=message.operation, status=message.status,
            target=message.target_value, observed=message.observed_value))

    def on_aim_result(message):
        record('probe_c_result', dict(request_id=message.request_id))

    node.create_subscription(RefereeResult, '/referee/result', on_referee_result, 10)
    node.create_subscription(AimReceipt, '/aim_executor/result', on_aim_result, 10)

    def on_aim(command):
        nonlocal aim
        with lock:
            aim = command
            record('aim_command', dict(id=command.request_id, type=command.target_type,
                target=command.target_id, fire=command.fire, free_fire=command.free_fire))
        receipt_pub.publish(AimReceipt(request_id=command.request_id))

    def on_state(state):
        nonlocal stage
        with lock:
            stage = state.game_progress
        record('a_state', dict(stage=state.game_progress, hp_count=state.exchanged_blood_times,
            ammo_count=state.exchanged_bullet_times, operator=state.has_operator_target))

    def on_phase(message):
        nonlocal phase
        phase = message.data
        record('b_phase', phase)

    def prepare_alignment_approach(current_task, goal, robot):
        if current_task.get('alignment_checked'):
            return
        current_task['alignment_checked'] = True
        if hasattr(current_task['handle'].request, 'poses') or robot.get('crouched'):
            return
        corridor = next((c for c in monitor.corridors
            if any(math.dist(goal, endpoint) < .01 for endpoint in c[1:4])), None)
        if corridor is None:
            return

        radius = max(.47, float(robot.get('radius', .42)))
        goal_arena = fmap.nav_to_arena_xy(*goal)
        if navigation.remaining_route(sdk, robot, goal_arena, nav.routing_arena, radius):
            return

        _, _, _, _, axis, _ = corridor
        current = fmap.to_nav_xy(robot['x'], robot['y'])
        side = 1. if sum((current[i]-goal[i])*axis[i] for i in range(2)) >= 0 else -1.
        for offset in (.75, 1., 1.25, 1.5, 1.75, 2., 2.25, 2.5):
            pregoal = (goal[0]+side*axis[0]*offset, goal[1]+side*axis[1]*offset)
            pregoal_arena = fmap.nav_to_arena_xy(*pregoal)
            route = navigation.remaining_route(sdk, robot, pregoal_arena,
                                               nav.routing_arena, radius)
            if not _strict_sdk_route_clear(sdk, nav.routing_arena, robot, route):
                continue
            if (bumps_clearance(match.arena, pregoal_arena, goal_arena, radius+.02) <= 0 or
                    not _swept_obstacle_clear(match.arena, pregoal_arena, goal_arena,
                                              float(robot.get('radius', .318))+.02)):
                continue
            current_task['alignment_approach'] = {
                'stage': 'pre', 'point': pregoal, 'corridor': corridor,
                'offset': offset,
            }
            record('alignment_preapproach', dict(goal=goal, pregoal=pregoal,
                                                  tunnel=corridor[0], offset=offset))
            return

    def send_probe_goal(index):
        point_id = args.probe_route[index]
        goal = NavigationTarget.Goal(target_point_id=point_id, route_point_ids=[])
        future = nav_client.send_goal_async(goal,
            feedback_callback=lambda msg: record('probe_b_feedback', msg.feedback.phase))
        probe_route_index['sent'] = index
        record('probe_b_sent', dict(index=index, point=point_id))

        def goal_reply(reply):
            handle = reply.result()
            record('probe_b_accepted', dict(index=index, point=point_id,
                accepted=bool(handle and handle.accepted)))
            if handle and handle.accepted:
                result_future = handle.get_result_async()

                def goal_result(result):
                    status = result.result().status
                    record('probe_b_result', dict(index=index, point=point_id, status=status))
                    if status == 4:
                        probe_route_index['next'] = index+1
                result_future.add_done_callback(goal_result)
        future.add_done_callback(goal_reply)

    node.create_subscription(AimCommand, '/aim_executor/command', on_aim, 10)
    node.create_subscription(RefereeState, '/referee/state', on_state, 10)
    node.create_subscription(UInt8, '/navigation_executor/phase', on_phase, 10)

    def accept(request):
        poses = request.poses if hasattr(request, 'poses') else [request.pose]
        valid = bool(poses) and all(p.header.frame_id == 'map' and
            math.isfinite(p.pose.position.x) and math.isfinite(p.pose.position.y) for p in poses)
        return GoalResponse.ACCEPT if valid else GoalResponse.REJECT

    def execute(handle):
        nonlocal task, revision
        request = handle.request
        poses = request.poses if hasattr(request, 'poses') else [request.pose]
        points = [(p.pose.position.x, p.pose.position.y) for p in poses]
        own = dict(handle=handle, points=points, index=0, done=False, failed=False)
        with lock:
            task = own
            revision += 1
            record('nav_goal', dict(points=points, through=hasattr(request, 'poses'), revision=revision))
        result = NavigateThroughPoses.Result() if hasattr(request, 'poses') else NavigateToPose.Result()
        while rclpy.ok():
            with lock:
                canceled = handle.is_cancel_requested
                superseded = task is not own
                done, failed = own['done'], own['failed']
                stopping = closed
                if canceled or stopping:
                    if task is own: task = None
                    if canceled: handle.canceled()
                    else: handle.abort()
                    record('nav_terminal', dict(status='canceled' if canceled else 'shutdown'))
                    return result
                if superseded or failed:
                    if task is own: task = None
                    handle.abort()
                    record('nav_terminal', dict(status='superseded' if superseded else 'unreachable'))
                    return result
                if done:
                    if task is own: task = None
                    handle.succeed()
                    record('nav_terminal', dict(status='succeeded'))
                    return result
            time.sleep(.01)
        return result

    group = ReentrantCallbackGroup()
    servers = [ActionServer(node, typ, topic, execute_callback=execute, goal_callback=accept,
        cancel_callback=lambda h: CancelResponse.ACCEPT, callback_group=group)
        for typ, topic in ((NavigateToPose, '/navigate_to_pose'),
                           (NavigateThroughPoses, '/navigate_through_poses'))]
    try:
        scenario = json.loads(args.scenario.read_text()) if args.scenario else None
        lineup = {t: [dict(slot=s, model=m) for s, m in ((1,2711),(3,2731),(4,2732),(6,2761),(7,2773))]
                  for t in ('red', 'blue')}
        match = Match(seed=args.seed, duration=args.duration, map_name='rmuc2027',
                      lineups=lineup, training_scenario=scenario)
        frame = match.snapshot()
        record('configuration', dict(team=args.team, domain=args.domain, config=str(config_path),
            navigation='Arena SDK substitute, not real Nav2', calibration='identity',
            scenario=scenario, rules_hash=frame.get('rules_hash')))
        spawn('ros2_libxr', 'ros2_libxr_node', dict(port=lower.path))
        if args.decision:
            spawn('sentry_decide', 'sentry_decide_node', dict(own_team=args.team,
                config_file=config_path, data_source='sim',
                tree_file=args.production_root/'src/sentry_decide/trees/main.xml',
                decision_log=args.output/'decision_trace.jsonl'))
        else:
            spawn('sentry_decide', 'referee_executor_node', dict(own_team=args.team))
        spawn('sentry_decide', 'navigation_executor_node', dict(config=config_path))
        if not args.decision:
            spawn('sentry_decide', 'aim_executor_node', {})
        initial_robot = next(r for r in frame['robots'] if r['id'] == args.team+'-7')
        nav.prepare(match.arena, initial_robot)
        ros = MultiThreadedExecutor(num_threads=4)
        ros.add_node(node)
        thread = threading.Thread(target=ros.spin, daemon=True)
        thread.start()
        next_step = time.monotonic()
        deadline = next_step+args.seconds
        while time.monotonic() < deadline:
            if any(p.poll() is not None for p in processes): raise RuntimeError('production process exited; inspect logs')
            lower.pump()
            if args.probe and stage == 4:
                elapsed = time.monotonic()-start
                if elapsed >= 1.0 and not probe_sent['a'] and referee_intent_pub.get_subscription_count():
                    referee_intent_pub.publish(RefereeIntent(request_id=930001,
                        operation=RefereeIntent.REMOTE_AMMO))
                    probe_sent['a'] = True
                    record('probe_a_sent', dict(request_id=930001))
                if elapsed >= 1.1 and not probe_sent['c'] and aim_intent_pub.get_subscription_count():
                    aim_intent_pub.publish(AimCommand(request_id=930002,
                        target_type=0, target_id=0, fire=False, free_fire=False))
                    probe_sent['c'] = True
                    record('probe_c_sent', dict(request_id=930002))
                if (elapsed >= 1.2 and probe_route_index['sent'] < 0 and
                        nav_client.server_is_ready()):
                    probe_sent['b'] = True
                    send_probe_goal(0)
                next_index = probe_route_index['next']
                if (probe_sent['b'] and next_index < len(args.probe_route) and
                        next_index == probe_route_index['sent']+1 and nav_client.server_is_ready()):
                    send_probe_goal(next_index)
            if args.probe_posture and stage == 4:
                elapsed = time.monotonic()-start
                if elapsed >= 1.0 and not probe_sent['posture'] and referee_intent_pub.get_subscription_count():
                    referee_intent_pub.publish(RefereeIntent(request_id=930003,
                        operation=RefereeIntent.POSTURE, posture=RefereeIntent.DEFENCE,
                        strengthened=True))
                    probe_sent['posture'] = True
                    record('probe_a_posture_sent', dict(request_id=930003,
                        posture=RefereeIntent.DEFENCE, strengthened=True))
            while operator_plan and time.monotonic()-start >= operator_plan[0]['at']:
                click = operator_plan.pop(0)
                lower.operator = (click['x'], click['y'])
                record('operator_click', click)
            obs = match.observation(args.team, [7])
            robot = next(r for r in frame['robots'] if r['id'] == args.team+'-7')
            lower.observe_acceptance(robot, frame.get('events', []))
            lower.telemetry(obs, robot, frame, fmap, fold_report.update(robot))
            odom = Odometry()
            odom.header.stamp = node.get_clock().now().to_msg()
            odom.header.frame_id = 'map'
            odom.pose.pose.position.x, odom.pose.pose.position.y = fmap.to_nav_xy(robot['x'], robot['y'])
            yaw = fmap.to_nav_yaw(robot['heading'])
            odom.pose.pose.orientation.z, odom.pose.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
            odom_pub.publish(odom)
            if args.round_reset and obs['referee']['status'] == 'finished':
                now = time.monotonic()
                if round_finished_at is None:
                    round_finished_at = now
                    record('round_finished', dict(round=round_number, game_time=obs['time']))
                elif round_number == 1 and now-round_finished_at >= 1.5:
                    with lock:
                        task_stopped = task is None
                    if task_stopped:
                        pids = [process.pid for process in processes]
                        frame = match.reset(seed=args.seed+1, duration=args.duration,
                            map_name='rmuc2027', lineups=lineup, training_scenario=scenario)
                        previous_counts = lower.counts.copy()
                        lower.reset_for_new_match()
                        round_number = 2
                        round_finished_at = None
                        task = None
                        revision = 0
                        monitor = navigation.TunnelMonitor(tunnels)
                        fold_report = navigation.EngineFoldReport()
                        nav = navigation.NavController(fmap)
                        initial_robot = next(r for r in frame['robots'] if r['id'] == args.team+'-7')
                        nav.prepare(match.arena, initial_robot)
                        record('round_reset', dict(round=round_number, seed=args.seed+1,
                            previous_counts=previous_counts, pids_before=pids,
                            pids_after=[process.pid for process in processes]))
                        continue
                    elif now-round_finished_at > 4.0:
                        raise RuntimeError('B navigation action did not stop after match end')
            # Warm-up sends idle physics commands while ROS endpoints discover.
            ready = stage == 4
            with lock:
                vx = vy = 0.
                if task and ready and not task['done'] and not task['failed']:
                    goal = task['points'][task['index']]
                    corridor = next((c for c in monitor.corridors if any(math.dist(goal,p)<.01 for p in c[1:4])), None)
                    through = hasattr(task['handle'].request, 'poses')
                    if through and task['index'] < len(task['points'])-1 and math.dist(
                            goal, fmap.to_nav_xy(robot['x'],robot['y'])) < .12:
                        task['index'] += 1
                        revision += 1
                        goal = task['points'][task['index']]
                    approach = task.get('alignment_approach')
                    if not through and corridor is not None:
                        prepare_alignment_approach(task, goal, robot)
                        approach = task.get('alignment_approach')
                    pose_map = fmap.to_nav_xy(robot['x'],robot['y'])
                    if approach and approach['stage'] == 'pre':
                        nav_goal = approach['point']
                        vx, vy = nav.update(nav_goal, pose_map, robot, match.arena,
                            revision=revision, corridor=None)
                    elif approach:
                        vx, vy = nav.update(goal, pose_map, robot, match.arena,
                            straight=True, precise=True, revision=revision,
                            corridor=approach['corridor'])
                    else:
                        vx, vy = nav.update(goal, pose_map, robot, match.arena,
                            straight=through, precise=monitor.is_alignment(goal),
                            revision=revision, corridor=corridor)
                    if nav.state == 3: task['failed'] = True
                    elif nav.state == 2:
                        if approach and approach['stage'] == 'pre':
                            approach['stage'] = 'axial'
                            revision += 1
                            nav.exit_clear_arena = None
                            nav.exit_axis_arena = None
                            record('alignment_preapproach_reached', dict(goal=goal,
                                pregoal=approach['point'], tunnel=approach['corridor'][0]))
                        else:
                            if approach:
                                nav.exit_clear_arena = None
                                nav.exit_axis_arena = None
                            task['index'] += 1
                            if task['index'] == len(task['points']): task['done'] = True
                            else: revision += 1
                speed = float(robot['speed_reference_mps'])*(.5 if robot['crouched'] else 1.)
                action = lower.action(robot)
                # NavController returns Arena-world velocity. This replaces the
                # navigation motor controller, NOT a nonexistent production bridge velocity topic.
                mag = math.hypot(vx, vy)
                action.update(move=[vx/max(speed,mag,1e-9), vy/max(speed,mag,1e-9)], yaw_rate=0., fire=False)
                if lower.mode == 0: action['move'] = [0., 0.]
                if aim:
                    candidates = [e for e in obs['enemies'] if e['alive'] and
                        (aim.free_fire or (aim.target_type == 1 and
                         int(e['slot'])+(100 if lower.enemy == 'blue' else 0) == aim.target_id))]
                    if aim.target_type == 2 and aim.target_id in (0,1):
                        side = args.team if aim.target_id == 0 else lower.enemy
                        # Referee HP/control is not an armour detection: use the
                        # public observed structure geometry for the gimbal SDK.
                        post = obs['outposts'][side]
                        if post['hp'] > 0 and post['owner'] == lower.enemy: candidates = [post]
                    if candidates:
                        target = min(candidates,key=lambda e: math.hypot(e['x']-robot['x'],e['y']-robot['y']))
                        # This is the simulated downstream auto-aim controller,
                        # not policy input. Honour the designated target with the
                        # engine SDK's armour/muzzle/ballistic solution in 3D.
                        action.update(aim=sdk.aim_at(robot,target), pitch=sdk.aim_pitch(robot,target),
                                      fire=bool(aim.fire))
            record('physics', dict(time=obs['time'], x=robot['x'], y=robot['y'], z=robot['z'],
                vx=robot['vx'], vy=robot['vy'], folded=robot['crouched'], phase=phase, action=action))
            frame = match.step({args.team: {'7': action}, lower.enemy: {}})
            for event in frame.get('events', []):
                record('engine_event', event)
            if int(frame.get('tick', 0)) % 20 == 0:
                stream.flush()
            next_step += .05
            delay = next_step-time.monotonic()
            if delay > 0: time.sleep(delay)
            elif delay < -.5: raise RuntimeError('physics cannot keep realtime; run invalid')
        if any(hashlib.sha256(Path(p).read_bytes()).hexdigest() != h for p,h in hashes.items()):
            raise RuntimeError('source/binary changed during run; evidence invalid')
        record('run_stopped', dict(reason='wall time limit; not a successful test verdict'))
    except BaseException as error:
        failure = str(error)
        record('failure', failure)
        raise
    finally:
        with lock: closed = True
        for process in reversed(processes):
            if process.poll() is None:
                process.terminate()
                try: process.wait(timeout=4)
                except subprocess.TimeoutExpired: process.kill(); process.wait()
        if ros: ros.shutdown(timeout_sec=3)
        if thread: thread.join(timeout=3)
        for server in servers: server.destroy()
        node.destroy_node()
        rclpy.shutdown()
        if match: match.close()
        lower.close()
        for log in logs: log.close()
        (args.output/'status.json').write_text(json.dumps(dict(error=failure,
            verdict='UNVERIFIED: inspect trace and run scenario assertions'), indent=2)+'\n')
        stream.close()


if __name__ == '__main__':
    main()
