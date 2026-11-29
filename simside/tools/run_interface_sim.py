#!/usr/bin/env python3
"""Launch an isolated Arena/PTY/production decision session and record ROS training inputs.

--test-policy is deterministic interface stimulus, NEVER a trained model or quality test.
Every policy observation comes from DecisionInput over DDS, never from Match internals.
"""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import time
import yaml
from simulation_manifest import manifest

ROOT=Path(__file__).resolve().parents[1]
DECISION=Path(os.environ.get('DECISION_ROOT',ROOT.parent/'external-decision')).resolve()


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--team','--own-team',dest='team',choices=['red','blue'],default='red',
                    help='Operator-selected own side, passed unchanged to decision and serial bridge')
    ap.add_argument('--nav-calibration',nargs=3,type=float,default=(0.,0.,0.),
                    metavar=('DX','DY','YAW_DEG'),help='Single red NAV-to-referee calibration; blue is composed automatically')
    ap.add_argument('--seconds',type=float,default=30)
    ap.add_argument('--duration',type=int,default=420,help='Engine match duration; short matches are explicit diagnostics')
    ap.add_argument('--seed',type=int,default=1)
    ap.add_argument('--profile',type=int,choices=[0,1,2],default=0)
    ap.add_argument('--domain',type=int,default=187)
    ap.add_argument('--output',type=Path,default=ROOT/'runs'/'latest')
    ap.add_argument('--fault-plan',type=Path)
    ap.add_argument('--test-policy',action='store_true')
    ap.add_argument('--model',type=Path)
    ap.add_argument('--test-purchase', action='store_true', help='Inject one remote ammo command, repeated for idempotence test')
    ap.add_argument('--replay',action='store_true')
    ap.add_argument('--training-feedback',action='store_true',
                    help='Enable the separate 20 Hz authoritative training truth stream')
    ap.add_argument('--training-log',default='',help='Optional training truth JSONL audit')
    args=ap.parse_args()
    if not 1 <= args.duration <= 420: ap.error('duration must be in [1,420]')
    if args.test_policy and args.model: ap.error('test policy and learned model are mutually exclusive')
    os.environ['SENTRY_TEST_POLICY']='1' if args.test_policy else '0'
    os.environ['ROS_DOMAIN_ID']=str(args.domain)
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE']='LOCALHOST'
    import rclpy
    from rm2027_interfaces.msg import DecisionInput, RobotStatus, SentryInfo, SentryCommand
    from std_msgs.msg import Int32MultiArray, Float64MultiArray
    from geometry_msgs.msg import PoseStamped
    out=args.output.resolve();out.mkdir(parents=True,exist_ok=True)
    (out/'source_manifest.json').write_text(json.dumps(manifest(),indent=2)+'\n')
    cfg=yaml.safe_load((DECISION/'src/sentry_decide/config/decision.yaml').read_text())
    cfg['nav_to_field']={'enabled':True,'dx':args.nav_calibration[0],
                         'dy':args.nav_calibration[1],'dyaw_deg':args.nav_calibration[2]}
    # The vehicle config fails closed (fold feedback is not installed yet).
    # Simulation is allowed to exercise the real fold/PTY chain only because it
    # declares the simulated mechanism explicitly in its isolated config.
    cfg.setdefault('caps', {})['has_fold'] = True
    cfg['profile']=args.profile  # Deliberately no ROS profile override: exercise YAML loading.
    (out/'decisions.jsonl').write_text('')
    (out/'decision.sim.yaml').write_text(yaml.safe_dump(cfg,allow_unicode=True,sort_keys=False))
    rclpy.init();node=rclpy.create_node('interface_sim_recorder')
    stream=(out/'interfaces.jsonl').open('w')
    started=time.monotonic();latest=None;last_policy=0.;stats={}
    def record(kind, data):
        stats[kind]=stats.get(kind,0)+1
        stream.write(json.dumps({'t':time.monotonic()-started,'kind':kind,'data':data},allow_nan=False)+'\n')
    def observation(msg):
        nonlocal latest
        latest=msg
        record('input',{'sequence':msg.sequence,'schema_hash':msg.schema_hash,
                        'observation':list(msg.observation),'mask':list(msg.mask)})
    node.create_subscription(DecisionInput,'/sentry/rl/input',observation,10)
    node.create_subscription(Int32MultiArray,'/sentry/rl/decision',lambda m:record('rl',list(m.data)),10)
    node.create_subscription(PoseStamped,'/goal_pose',lambda m:record('goal',[m.pose.position.x,m.pose.position.y]),10)
    node.create_subscription(RobotStatus,'/referee/robot_status',lambda m:record('robot_id',m.robot_id),10)
    node.create_subscription(SentryInfo,'/referee/sentry_info',lambda m:record('purchase_ack',
        [m.remote_allowance_exchange_times,m.remote_hp_exchange_times]),10)
    node.create_subscription(Float64MultiArray,'/referee/summary',lambda m:record('referee',list(m.data)),10)
    purchase_pub=node.create_publisher(SentryCommand,'/referee/sentry_command',10)
    purchase_last=0.
    pub=node.create_publisher(Int32MultiArray,'/sentry/rl/decision',10)
    processes=[];logs=[]
    def spawn(command,name):
        log=(out/name).open('w');logs.append(log)
        process=subprocess.Popen(command,stdout=log,stderr=log);processes.append(process);return process
    faults=json.loads(args.fault_plan.read_text()) if args.fault_plan else []
    try:
        decision=spawn([str(DECISION/'install/sentry_decide/lib/sentry_decide/sentry_decide_node'),
            '--ros-args','-p',f'config_file:={out}/decision.sim.yaml','-p','data_source:=sim',
            '-p',f'own_team:={args.team}',
            '-p',f'tree_file:={DECISION}/src/sentry_decide/trees/main.xml',
            '-p',f'decision_log:={out}/decisions.jsonl'],'decision.log')
        command=[sys.executable,str(ROOT/'tools/arena_ros_bridge.py'),'--own-team',args.team,
            '--config',str(out/'decision.sim.yaml'),'--seed',str(args.seed),'--wall-seconds',str(args.seconds),
            '--duration',str(args.duration),'--serial-log',str(out/'serial.log'),'--result',str(out/'result.json')]
        if args.replay: command+=['--replay',str(out/'replay.json'),'--replay-hz','5']
        if args.training_feedback:
            command+=['--training-feedback']
            if args.training_log: command+=['--training-log',str(Path(args.training_log).resolve())]
        if args.fault_plan: command+=['--fault-plan',str(args.fault_plan.resolve())]
        arena=spawn(command,'arena.log')
        if args.model:
            spawn([sys.executable,str(DECISION/'src/sentry_decide/tools/rl_inference_node.py'),
                '--ros-args','-p',f'model:={args.model.resolve()}','-p','dry_run:=false'],'inference.log')
        while arena.poll() is None:
            if decision.poll() is not None: raise RuntimeError('decision exited: inspect decision.log')
            rclpy.spin_once(node,timeout_sec=0.02)
            if args.test_purchase and latest and 3 <= latest.observation[2] < 7 and time.monotonic()-purchase_last >= .2:
                purchase_pub.publish(SentryCommand(remote_allowance_times=1))
                purchase_last=time.monotonic()
            if args.test_policy and latest and time.monotonic()-last_policy>=0.2:
                last_policy=time.monotonic()
                # Match elapsed is observation feature 2; faults use engine elapsed time.
                elapsed=latest.observation[2]
                active={f['channel'] for f in faults if f['start']<=elapsed<f['end']}
                if 'rl' in active: continue
                point=100
                if 'invalid_rl' in active: point=999999
                pub.publish(Int32MultiArray(data=[point,-1,0,0,0,0,0,0,0,0,int(latest.sequence),0,0]))
        if arena.returncode: raise RuntimeError('Arena bridge failed: inspect arena.log')
        if not stats.get('input'): raise RuntimeError('No production DecisionInput received')
        print(json.dumps({'output':str(out),'samples':stats},ensure_ascii=False))
    finally:
        for process in reversed(processes):
            if process.poll() is None:
                process.terminate()
                try:process.wait(timeout=4)
                except subprocess.TimeoutExpired:process.kill();process.wait()
        stream.close()
        for log in logs:log.close()
        node.destroy_node();rclpy.shutdown()
    # Replay-aligned decision trace, read by simside decision viewer / training collectors.
    decisions=[json.loads(line) for line in (out/'decisions.jsonl').read_text().splitlines() if line.strip()]
    (out/'decision_trace.json').write_text(json.dumps({'team':args.team,'schema':json.loads((DECISION/'src/sentry_decide/config/observation_schema.json').read_text())['schema_hash'],
        'coordinate_frame':'referee_field','navigation_frame':'spawn-relative-v1',
        'test_policy':args.test_policy,'model':str(args.model) if args.model else None,'decisions':decisions},ensure_ascii=False))

if __name__=='__main__': main()
