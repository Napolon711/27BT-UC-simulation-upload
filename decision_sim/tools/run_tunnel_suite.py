#!/usr/bin/env python3
"""2773 six-tunnel acceptance, fixed targets, production ROS + PTY interfaces.

Preparation starts at the unmodified Arena spawn and uses ROS navigation/fold
commands. Only physical PTY commands received by SentryPolicy drive the robot.
Each test starts unfolded outside the folding zone, then the production BT
selects the configured existing discrete target and performs the crossing.
"""
import argparse
import copy
import difflib
from collections import deque
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import threading
import time
import traceback
import yaml
from check_tunnel_suite import roof_for,validate
from navigation_constraints import bumps_clearance
from simulation_manifest import manifest

ROOT=Path(__file__).resolve().parents[1]
DECISION=Path(os.environ.get('DECISION_ROOT',ROOT.parent/'external-decision')).resolve()


def case_config(original,index,direction,team,calibration=(0.,0.,0.)):
    cfg=copy.deepcopy(original)
    t=cfg['tunnels'][index]
    a,b=t['align'][::1 if direction=='forward' else -1]
    candidates=[p for p in cfg['points'] if p['region']==b['region'] and p['zone']!='home']
    if not candidates:raise ValueError(f'no existing target in {b["region"]}')
    target=min(candidates,key=lambda p:math.dist([p['x'],p['y']],b['p']))
    for p in cfg['points']:
        if p['zone']!='home':p['zone']='outpost' if p['id']==target['id'] else 'patrol'
    cfg.update(profile=0,side_choice=0,start_region=a['region'])
    cfg['nav_to_field']={'enabled':True,'dx':calibration[0],'dy':calibration[1],'dyaw_deg':calibration[2]}
    # Keep the production vehicle default fail-closed; this isolated Arena run
    # explicitly supplies the simulated fold feedback through ROS/PTY.
    cfg.setdefault('caps', {})['has_fold'] = True
    xy=lambda p:list(p) if team=='red' else [28-p[0],15-p[1]]
    case=dict(tunnel_index=index,tunnel_name=t['name'],direction=direction,team=team,
              entry=xy(a['p']),exit=xy(b['p']),entry_region=a['region'],exit_region=b['region'],
              center=xy(t['center']),
              target_id=target['id'],target_xy=xy([target['x'],target['y']]),
              vehicle_width_m=cfg['safety']['vehicle_width_m'],
              feedback_window_s=cfg['safety']['fold_stale_ms']/1000,
              note='Existing target coordinates and all tunnel geometry unchanged in YAML; runtime blue geometry is rotated globally; task zones are test stimuli.')
    axis=[(case['exit'][i]-case['entry'][i])/math.dist(case['entry'],case['exit']) for i in range(2)]
    case['staging']=[case['entry'][i]-.55*axis[i] for i in range(2)]
    return cfg,case


def preparation_route(tunnels, destination, team):
    """Reach the test side from the unchanged spawn through legal tunnel edges.

    The SDK intentionally treats a narrow folded tunnel as impassable. A single
    long navigation goal could therefore only reach the other side by road
    bumps, which the sentry forbids. Issue each tunnel alignment as a separate
    ROS goal instead; TunnelMonitor then selects the measured straight crossing.
    """
    xy=lambda p:list(p) if team=='red' else [28-p[0],15-p[1]]
    queue=deque([('own_low',[])])
    seen={'own_low'}
    while queue:
        region,path=queue.popleft()
        if region==destination:
            result=[]
            for t,a,b in path:
                result.extend(dict(tunnel=t['name'],side=side,goal=xy(p['p']))
                              for side,p in (('entry',a),('exit',b)))
                length=math.dist(a['p'],b['p'])
                clearance=[b['p'][i]+.55*(b['p'][i]-a['p'][i])/length for i in range(2)]
                result.append(dict(tunnel=t['name'],side='exit_clear',goal=xy(clearance)))
            return result
        for t in tunnels:
            for a,b in (t['align'],t['align'][::-1]):
                if a['region']==region and b['region'] not in seen:
                    seen.add(b['region']);queue.append((b['region'],path+[(t,a,b)]))
    raise ValueError(f'no legal tunnel route from spawn to {destination}')


def run_one(args,index,direction):
    os.environ['ROS_DOMAIN_ID']=str(args.domain)
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE']='LOCALHOST'
    import rclpy
    from geometry_msgs.msg import PoseStamped,Twist
    from std_msgs.msg import UInt8,Empty,Int32
    from rm2027_interfaces.msg import DecisionInput
    import arena_ros_bridge as bridge_module
    from arena_serial import ArenaSerial
    sys.path.insert(0,str(bridge_module.ARENA_ROOT))
    from rmuc_arena.engine import Match,DT,POLICY_INTERVAL,STATIC_FRAME_KEYS
    from rmuc_arena import sdk
    bridge_module.sdk=sdk
    original_text=(DECISION/'src/sentry_decide/config/decision.yaml').read_text()
    config,case=case_config(yaml.safe_load(original_text),index,direction,args.team,args.nav_calibration)
    case['nav_to_field']=config['nav_to_field']
    case['decision_frame']='referee_field'
    case['navigation_frame']='spawn-relative-v1'
    case['exit_region_code']=bridge_module.REGION_CODE[case['exit_region']]
    case['preparation_route']=preparation_route(config['tunnels'],case['entry_region'],args.team)
    case['preparation_route'].append(dict(tunnel=None,side='staging',goal=case['staging']))
    out=args.output/f'{index}_{case["tunnel_name"]}_{direction}_{args.team}'
    out.mkdir(parents=True,exist_ok=False)
    config_text=yaml.safe_dump(config,sort_keys=False,allow_unicode=True)
    (out/'decision.sim.yaml').write_text(config_text)
    (out/'config.diff').write_text(''.join(difflib.unified_diff(original_text.splitlines(True),
        config_text.splitlines(True),fromfile='vehicle decision.yaml',tofile='fixed-target acceptance.yaml')))
    rclpy.init();node=rclpy.create_node('tunnel_acceptance')
    serial=ArenaSerial(args.team,out/'serial.log')
    fmap=bridge_module.FrameMap(args.team,config['nav_to_field'])
    loaded=bridge_module.navigation_geometry(bridge_module.load_decision_config(out/'decision.sim.yaml'),fmap)
    bridge=bridge_module.InterfaceBridge(node,loaded['topics'],fmap,args.team,fmap.enemy_team,serial)
    # Stage outside the folding polygon. Starting unfolded on its boundary
    # correctly triggers the production inside-zone interlock, so the BT must
    # perform its own final approach, folding, crossing and unfolding.
    nav=bridge_module.NavController(fmap, arrive_m=0.12)
    fold=bridge_module.FoldMechanism()
    policy=bridge_module.SentryPolicy(bridge,fmap,nav,fold,args.team,fmap.enemy_team,'none')
    geometry=loaded['tunnels']
    policy.tunnel_mon=bridge_module.TunnelMonitor(geometry)
    policy.points=loaded['points']
    goal_pub=node.create_publisher(PoseStamped,bridge.t['nav_goal'],10)
    cancel_pub=node.create_publisher(Empty,bridge.t['nav_cancel'],10)
    fold_pub=node.create_publisher(UInt8,'/gimbal_fold_cmd',10)
    stop_pub=node.create_publisher(Twist,bridge.t['cmd_vel'],10)
    mode_pub=node.create_publisher(Int32,'/move_mode',10)
    goal_events=[]
    def on_goal(msg):
        goal_events.append(dict(time_s=frame['time'],xy=[msg.pose.position.x,msg.pose.position.y],
                                referee_xy=fmap.nav_to_referee_xy(msg.pose.position.x,msg.pose.position.y),
                                frame_id=msg.header.frame_id,stamp_sec=msg.header.stamp.sec,
                                stamp_nanosec=msg.header.stamp.nanosec))
    node.create_subscription(PoseStamped,bridge.t['nav_goal'],on_goal,100)
    def publish_goal(xy):
        goal=PoseStamped();goal.header.frame_id='map'
        goal.header.stamp=node.get_clock().now().to_msg()
        goal.pose.orientation.w=1.
        goal.pose.position.x,goal.pose.position.y=fmap.referee_to_nav_xy(*xy)
        goal_pub.publish(goal)
    inputs=(out/'interfaces.jsonl').open('w')
    def on_input(msg):
        case['input_count']=case.get('input_count',0)+1
        inputs.write(json.dumps(dict(sequence=msg.sequence,schema_hash=msg.schema_hash,
                                     observation=list(msg.observation),mask=list(msg.mask)))+'\n')
    node.create_subscription(DecisionInput,'/sentry/rl/input',on_input,10)
    executor=rclpy.executors.SingleThreadedExecutor();executor.add_node(node)
    spin=threading.Thread(target=executor.spin,daemon=True);spin.start()
    match=Match(seed=args.seed,duration=420,map_name='rmuc2027', lineups={t: [dict(slot=k,model=v) for k,v in ((1,2711),(3,2731),(4,2732),(6,2761),(7,2773))] for t in ('red','blue')})
    rules=json.loads((bridge_module.ARENA_ROOT/'config/rules.json').read_text())
    serial.purchase_cap=int(rules['rulebook_2027']['economy']['ammo']['17mm']['team_purchase_cap'])
    frame=match.snapshot();policy.arena=match.arena
    # Graph construction can take longer than the production odometry freshness
    # window. Warm the public planning graph before the first timed ROS cycle.
    nav.prepare(match.arena,next(r for r in frame['robots'] if r['id']==args.team+'-7'))
    case['roof']=roof_for(frame['arena'],case['entry'],case['exit'],team=args.team)
    case.update(rules_hash=frame.get('rules_hash'),engine_hash=frame.get('engine_hash'),
                preparation='Physical navigation from default spawn; fold requests use ROS and PTY.',
                routing_constraint='sentry-no-bumps-v1',
                navigation_clearance_radius_m=.47,
                navigation_interface='ros-nav-goal-cmd-vel-v1',
                continuation_timeout_s=args.continuation_timeout)
    metadata=dict(api_version=3,seed=args.seed,duration=420,dt=DT,policy_interval=POLICY_INTERVAL,
        season='2027',map='rmuc2027',match_mode='standard',rules_hash=case['rules_hash'],
        engine_hash=case['engine_hash'],teams={args.team:{'name':'己方2773固定目标过洞验收','mode':'team'},
        fmap.enemy_team:{'name':'静止对照','mode':'team'}},tunnel_acceptance=case)
    rec=bridge_module.ReplayRecorder(out/'replay.json',metadata,
        {k:frame[k] for k in STATIC_FRAME_KEYS if k in frame},hz=5,step_s=DT)
    trajectory=(out/'trajectory.jsonl').open('w');rows=[]
    decision=None;decision_log=(out/'decision.log').open('w')
    started=time.monotonic();next_announce=0.;last_command=-1.;phase='prepare_fold'
    held={};settled=0;complete_at=None;error=None;prep_goal=0
    last_physical_xy=None;last_radius=0.
    case['input_count']=0
    try:
        while frame['time']<min(410,args.prep_timeout+args.test_timeout+5):
            sentry=next(r for r in frame['robots'] if r['id']==args.team+'-7')
            position=fmap.to_referee_xy(sentry['x'],sentry['y'])
            speed=math.hypot(sentry['vx'],sentry['vy'])
            now=time.monotonic()
            if now>=next_announce:bridge.announce_source();next_announce=now+1.
            if phase!='test' and now-last_command>.3:
                mode_pub.publish(Int32(data=1))
                fold_pub.publish(UInt8(data=2 if phase=='prepare_unfold' else 1))
                last_command=now
            if phase=='prepare_fold' and sentry['transform_progress']>=.999:
                publish_goal(case['preparation_route'][prep_goal]['goal'])
                phase='prepare_navigate'
            if phase=='prepare_navigate':
                waypoint=case['preparation_route'][prep_goal]
                tolerance=.09 if waypoint['side'] in ('entry','exit') else .12
                settled=settled+1 if math.dist(position,waypoint['goal'])<tolerance and speed<=.12 else 0
                if settled>=10:
                    waypoint['reached_s']=frame['time'];waypoint['actual_pose']=list(position)
                    prep_goal+=1;settled=0
                    if prep_goal<len(case['preparation_route']):
                        publish_goal(case['preparation_route'][prep_goal]['goal'])
                    else:
                        cancel_pub.publish(Empty());stop_pub.publish(Twist())
                        phase='prepare_unfold';last_command=-1.
            if phase=='prepare_unfold' and sentry['transform_progress']<=.001 and speed<=.12:
                case['test_start_s']=frame['time']
                case['serial_at_test_start']=dict(serial.rx_count)
                command=[str(DECISION/'install/sentry_decide/lib/sentry_decide/sentry_decide_node'),
                    '--ros-args','-p',f'config_file:={out}/decision.sim.yaml','-p','data_source:=sim',
                    '-p',f'own_team:={args.team}',
                    '-p',f'tree_file:={DECISION}/src/sentry_decide/trees/main.xml',
                    '-p',f'decision_log:={out}/decisions.jsonl']
                decision=subprocess.Popen(command,stdout=decision_log,stderr=decision_log)
                phase='test'
            if phase!='test' and frame['time']>args.prep_timeout:
                raise RuntimeError(f'preparation timeout in {phase}, physical pose {position}')
            if phase=='test':
                if decision.poll() is not None:raise RuntimeError('production decision process exited')
                if frame['time']-case['test_start_s']>args.test_timeout:
                    raise RuntimeError('production BT crossing timeout')
            if match.tick%POLICY_INTERVAL==0:
                action=policy.decide(match.observation(args.team,[7]),frame)
                held={args.team:{'7':action}}
            frame=match.step(held)
            for action in held.get(args.team,{}).values():
                action.pop('buy_ammo',None);action.pop('remote_heal',None)
            sentry=next(r for r in frame['robots'] if r['id']==args.team+'-7')
            physical_xy=(sentry['x'],sentry['y'])
            swept_clearance=bumps_clearance(match.arena,last_physical_xy or physical_xy,
                                            physical_xy,max(last_radius,sentry['radius']))
            navigation_swept_clearance=bumps_clearance(match.arena,last_physical_xy or physical_xy,
                                            physical_xy,max(last_radius,sentry['radius'],case['navigation_clearance_radius_m']))
            last_physical_xy=physical_xy;last_radius=sentry['radius']
            trace=bridge.trace
            if trace is not None:
                trace=dict(trace,team=args.team,test_policy=False,
                           target_xy=list(fmap.nav_to_referee_xy(*bridge.goal)) if bridge.goal else None)
                frame['sentry_decision']=trace
            row=dict(time=frame['time'],phase=phase,model=sentry['model_slot'],
                     position=list(fmap.to_referee_xy(sentry['x'],sentry['y'])),z=sentry['z'],
                     bumps_clearance_m=bumps_clearance(match.arena,(sentry['x'],sentry['y']),radius=sentry['radius']),
                     swept_bumps_clearance_m=swept_clearance,
                     navigation_swept_bumps_clearance_m=navigation_swept_clearance,
                     speed=math.hypot(sentry['vx'],sentry['vy']),upright=sentry['upright'],
                     tipped=sentry['tipped'],transform_progress=sentry['transform_progress'],
                     trace=trace,goal=list(bridge.goal) if bridge.goal else None,
                     nav_state=nav.state,serial_velocity=list(serial.velocity()),
                     execution=getattr(policy,'last_execution',None))
            rows.append(row);trajectory.write(json.dumps(row,allow_nan=False)+'\n');rec.maybe_add(frame)
            if navigation_swept_clearance<=0:
                raise RuntimeError(f'forbidden bumps clearance violation at {frame["time"]:.2f}s: {navigation_swept_clearance:.6f} m')
            if phase=='test' and sentry['transform_progress']<=.001 and trace is not None and \
                    len(trace.get('obs',[]))>13 and \
                    trace['safe']['tunnel']==-1 and trace['obs'][13]==case['exit_region_code'] and \
                    math.dist(row['position'],case['exit'])<.12:
                complete_at=complete_at or frame['time']
            if complete_at is not None and frame['time']-complete_at>args.continuation_timeout:break
            target=started+match.tick*DT
            if target>time.monotonic():time.sleep(target-time.monotonic())
    except Exception as exc:
        error=''.join(traceback.format_exception(exc)).strip()
    finally:
        if decision is not None and decision.poll() is None:
            decision.terminate()
            try:decision.wait(timeout=4)
            except subprocess.TimeoutExpired:decision.kill();decision.wait()
        case.update(serial_rx=dict(serial.rx_count),serial_tx=dict(serial.tx_count),
                    ros_rx=dict(bridge.rx_count),bad_commands=serial.bad_commands,
                    final_time_s=frame['time'],error=error,goal_events=goal_events)
        rec.close();trajectory.close();inputs.close();decision_log.close()
        match.close();serial.close();executor.shutdown();spin.join(timeout=3)
        node.destroy_node();rclpy.shutdown()
        (out/'case.json').write_text(json.dumps(case,indent=2,ensure_ascii=False))
    try:
        if error:raise AssertionError(error)
        result=validate(rows,case)
    except (AssertionError,KeyError,ValueError) as exc:
        result=dict(passed=False,tunnel=case['tunnel_name'],direction=direction,error=str(exc))
    (out/'validation.json').write_text(json.dumps(result,indent=2))
    print(json.dumps(dict(folder=str(out),**result)),flush=True)
    return result


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--team','--own-team',dest='team',choices=['red','blue'],default='red',
                    help='Operator-selected own side, passed unchanged to decision and serial bridge')
    ap.add_argument('--nav-calibration',nargs=3,type=float,default=(0.,0.,0.),
                    metavar=('DX','DY','YAW_DEG'),help='One red NAV-to-referee calibration, shared by both sides')
    ap.add_argument('--tunnels',nargs='+',type=int,default=list(range(6)))
    ap.add_argument('--direction',choices=['forward','reverse','both'],default='forward')
    ap.add_argument('--domain',type=int,default=189)
    ap.add_argument('--seed',type=int,default=1)
    ap.add_argument('--prep-timeout',type=float,default=90)
    ap.add_argument('--test-timeout',type=float,default=45)
    ap.add_argument('--continuation-timeout',type=float,default=12.,
                    help='Observe normal navigation to the unchanged discrete target after unfolding.')
    ap.add_argument('--output',type=Path,required=True)
    args=ap.parse_args()
    if any(i not in range(6) for i in args.tunnels):ap.error('tunnel IDs must be 0..5')
    args.output=args.output.resolve();args.output.mkdir(parents=True,exist_ok=True)
    sources=manifest()
    (args.output/'source_manifest.json').write_text(json.dumps(sources,indent=2)+'\n')
    results=[]
    for i in args.tunnels:
        for direction in (('forward','reverse') if args.direction=='both' else (args.direction,)):
            results.append(run_one(args,i,direction))
    (args.output/'suite.json').write_text(json.dumps(results,indent=2))
    if manifest()!=sources:
        raise RuntimeError('Acceptance sources changed during the suite; rerun the final version')
    return 0 if all(r['passed'] for r in results) else 1


if __name__=='__main__':raise SystemExit(main())
