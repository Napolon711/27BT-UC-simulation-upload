"""Virtual lower machine. All production A/B electrical traffic crosses PTY."""
import math
import os
import pty
import struct
import time
import tty
from protocol import COMMANDS, Parser, encode, pack_summary, topic_crc


def integer(value):
    return max(0, min(65535, int(value)))


def official_outpost_control(referee, side, own_team):
    position = referee['positions'][side+'_outpost']
    if position['controller'] not in ('red', 'blue') or position['control'] not in ('full', 'temporary'):
        raise ValueError('missing official outpost control')
    return (0 if position['control'] == 'full' else 1) if position['controller'] == own_team else 2


class LowerMachine:
    def __init__(self, team, record):
        self.team = team
        self.enemy = 'blue' if team == 'red' else 'red'
        self.record = record
        self.master, self.slave = pty.openpty()
        tty.setraw(self.master)
        tty.setraw(self.slave)
        os.set_blocking(self.master, False)
        self.path = os.ttyname(self.slave)
        self.parser = Parser()
        self.pending = bytearray()
        self.names = {topic_crc(n): n for n in COMMANDS}
        self.targets = {}
        self.counts = dict(ammo=0, hp=0, local=0)
        self.mode = 2  # Explicit virtual electrical initial mode ROTOR.
        self.fold = False
        self.operator = (0., 0.)
        self.inflight = {}
        self.latest_event = (0, 0, 0)
        self.referee_event_ids = set()

    def send(self, name, payload):
        self.pending.extend(encode(name, payload, time.monotonic_ns() // 1000))
        self.flush()

    def flush(self):
        if self.pending:
            try:
                n = os.write(self.master, self.pending)
                del self.pending[:n]
            except BlockingIOError:
                pass
        if len(self.pending) > 65536:
            raise RuntimeError('PTY consumer stalled')

    def pump(self):
        self.flush()
        while True:
            try:
                data = os.read(self.master, 65536)
            except BlockingIOError:
                break
            if not data:
                break
            for crc, payload in self.parser.feed(data):
                if crc not in self.names:
                    raise RuntimeError(f'unexpected command CRC {crc:x}')
                name = self.names[crc]
                value, = struct.unpack('<' + COMMANDS[name], payload)
                self.targets[name] = value
                self.record('wire_command', dict(topic=name, value=value))
                if name == 'chassis_mode':
                    if value > 3: raise ValueError('invalid mode')
                    # No physical mode controller in Arena; this is an explicit
                    # virtual electrical state, not a measured hardware response.
                    self.mode = value
                elif name == 'fold_cmd' and value:
                    if value not in (1, 2): raise ValueError('invalid fold')
                    self.fold = value == 1

    def action(self, robot):
        action = {'crouch': self.fold}
        for key, topic in (('ammo', 'sentry_remote_buy_bullet_times'),
                           ('hp', 'sentry_remote_buy_hp_times'),
                           ('local', 'sentry_buy_bullet_num')):
            target = self.targets.get(topic, self.counts[key])
            if key in self.inflight or target <= self.counts[key]:
                continue
            if key == 'hp':
                action['remote_heal'] = True
                self.inflight[key] = robot['pending_heal']
            elif 'buy_ammo' not in action:
                amount = 100 if key == 'ammo' else target - self.counts[key]
                action['buy_ammo'] = dict(amount=amount, remote=key == 'ammo')
                self.inflight[key] = (len(robot['pending_ammo']), robot['ammo'], amount)
        state = self.targets.get('sentry_state')
        if state is not None and state in range(1, 7):
            action['posture'] = ('attack', 'defense', 'move')[(state - 1) % 3]
            action['posture_enhanced'] = state > 3
        return action

    def reset_for_new_match(self):
        self.targets.clear()
        self.counts = dict(ammo=0, hp=0, local=0)
        self.mode = 2
        self.fold = False
        self.operator = (0., 0.)
        self.inflight.clear()
        self.latest_event = (0, 0, 0)
        self.referee_event_ids.clear()
        self.record('lower_match_reset', dict(mode=self.mode, fold=self.fold,
            counts=self.counts.copy(), operator=self.operator))

    def observe_acceptance(self, robot, events=()):
        for key, before in self.inflight.items():
            if key == 'hp':
                accepted = before is None and robot['pending_heal'] is not None
            else:
                accepted = (len(robot['pending_ammo']) > before[0] if key == 'ammo'
                            else any(e.get('kind', e.get('type')) == 'ammo_purchase' and
                                e.get('robot', e.get('data', {}).get('robot')) == self.team+'-7' and
                                e.get('amount', e.get('data', {}).get('amount')) == before[2] and
                                not e.get('remote', e.get('data', {}).get('remote', True))
                                for e in events))
            if accepted:
                self.counts[key] += before[2] if key == 'local' else 1
                self.record('purchase_accepted', dict(kind=key, cumulative=self.counts[key]))
        self.inflight.clear()

    def observe_referee_events(self, events):
        for event in events:
            if event.get('type') != 'outpost_destroyed': continue
            identity = event['id']
            if identity in self.referee_event_ids: continue
            side = event['team']
            if side not in ('red', 'blue'): raise ValueError('invalid destroyed outpost team')
            self.referee_event_ids.add(identity)
            self.latest_event = (2, 11 if side == 'red' else 111, 0)
            self.record('referee_event_mapped', dict(engine_event=event, wire=self.latest_event))

    def telemetry(self, obs, robot, frame, fmap, fold_state, progress=None):
        team = obs['teams'][self.team]
        stage = {'ready': 0, 'running': 4, 'finished': 5}[obs['referee']['status']]
        if progress is not None: stage = progress
        if stage == 5: self.operator = (0., 0.)
        now = float(obs['time'])
        values = dict(referee_alive=1, game_progress=stage,
            stage_remain_time=integer(math.ceil(obs['remaining'])),
            robot_level=integer(robot['level']), remain_hp=integer(robot['hp']),
            max_hp=integer(robot['max_hp']), bullet_17_remain=integer(robot['ammo']),
            current_state={'attack': 1, 'defense': 2, 'defence': 2, 'move': 3}[robot['posture']],
            posture_strengthened=bool(robot.get('posture_enhanced', False)),
            out_of_combat=bool(robot['alive'] and now-robot['last_shot_time'] >= 6 and now-robot['last_damage_time'] >= 6),
            exchanged_bullet_num=self.counts['local'], exchanged_bullet_times=self.counts['ammo'],
            exchanged_blood_times=self.counts['hp'], remaining_gold_coin=integer(team['resources']),
            map_target_x=self.operator[0], map_target_y=self.operator[1],
            self_17mm_barrel_heat=integer(robot['heat']),
            self_shooter_barrel_heat_limit=integer(robot['max_heat']),
            self_shooter_barrel_cooling_value=integer(robot['cooling_rate']))
        for slot, prefix in ((1, 'heavy'), (3, 'standard_3'), (4, 'standard_4')):
            ally = next(r for r in frame['robots'] if r['id'] == f'{self.team}-{slot}')
            values[prefix+'_x'], values[prefix+'_y'] = fmap.to_referee_xy(ally['x'], ally['y'])
        for slot in (1, 3, 4, 7):
            ally = next(r for r in frame['robots'] if r['id'] == f'{self.team}-{slot}')
            values[f'ally_{slot}_hp'] = integer(ally['hp'])
        for side in ('red', 'blue'):
            post = obs['referee']['outposts'][side]
            values['outpost_'+side[0]+'_hp'] = integer(post['hp'])
            values['outpost_'+side[0]+'_control'] = official_outpost_control(obs['referee'], side, self.team)
        self.observe_referee_events(frame.get('events', []))
        values['latest_event_id'], values['latest_event_param_1'], values['latest_event_param_2'] = self.latest_event
        values['ally_base_hp'] = integer(obs['bases'][self.team]['hp'])
        values['enemy_base_hp'] = integer(obs['bases'][self.enemy]['hp'])
        if not hasattr(self, '_reported_mapping'):
            from protocol import FIELDS
            self._reported_mapping = True
            self.record('telemetry_mapping', dict(mapped=sorted(values),
                fixture_only=[name for name,_ in FIELDS if name not in values],
                scope='A/B/C executor diagnostics only; NOT complete decision/training telemetry'))
        self.send('sentry_ref', pack_summary(values))
        self.send('fold_state', bytes([fold_state]))
        self.send('chassis_mode', bytes([self.mode]))
        self.record('lower_state', dict(stage=stage, counts=self.counts.copy(),
                    mode=self.mode, fold=fold_state, operator=self.operator))

    def close(self):
        os.close(self.master)
        os.close(self.slave)
