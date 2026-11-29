"""Lossless simulator truth for rewards; never an actor observation source.

No physical state or controls are changed here. A new Match cannot step until
the collector has initialized the exact tick-zero frame and acknowledged its ID.
"""
import copy
import json
import math
import time
import uuid


class TrainingFeedback:
    def __init__(self, node, team, log_path=''):
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
        from std_msgs.msg import String
        self.node, self.team, self.message_type = node, team, String
        self.episode_id = uuid.uuid4().hex
        self.ready = False
        self.last = None
        self.log = open(log_path, 'w') if log_path else None
        qos = QoSProfile(depth=128, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = node.create_publisher(String, '/sentry/sim/training_frame', qos)
        self.sub = node.create_subscription(String, '/sentry/sim/training_ready',
                                             self.on_ready, 10)

    def on_ready(self, msg):
        try:
            packet = json.loads(msg.data)
            if (packet.get('format') == 'sentry-training-ready-v1' and
                    packet.get('episode_id') == self.episode_id):
                self.ready = True
        except (ValueError, TypeError, AttributeError):
            pass

    def _send(self, packet):
        data = json.dumps(packet, allow_nan=False, separators=(',', ':'))
        self.pub.publish(self.message_type(data=data))
        if self.log:
            self.log.write(data+'\n')
            self.log.flush()

    def publish(self, frame, execution):
        self.last = dict(format='sentry-training-frame-v1', episode_id=self.episode_id,
                         team=self.team, source='arena', frame=copy.deepcopy(frame),
                         execution=copy.deepcopy(execution), truncated=False)
        self._send(self.last)

    def start(self, frame, arena, timeout):
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError('training handshake timeout must be finite and positive')
        initial = copy.deepcopy(frame)
        initial['arena'] = {'zones': copy.deepcopy(arena['zones'])}
        self.publish(initial, None)
        deadline = time.monotonic()+timeout
        while not self.ready:
            if time.monotonic() >= deadline:
                raise TimeoutError('collector did not acknowledge tick-zero episode; refusing to step')
            time.sleep(.05)  # ROS executor runs in the caller's background thread.

    def truncate(self):
        if self.last is not None and not self.last['truncated']:
            self.last = dict(self.last, truncated=True)
            self._send(self.last)

    def close(self):
        if self.log:
            self.log.close()
            self.log = None
