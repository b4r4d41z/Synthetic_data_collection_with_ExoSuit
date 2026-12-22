"""Exact source joins. All calls serialized by Kit, no waits for future frames."""
from dataclasses import dataclass, field
from fractions import Fraction
from math import isfinite
from time import monotonic_ns
from uuid import uuid4

from .bfm_contract import POLICY_HZ
from .sim_policy_clock import SimPolicyClock

TOPIC = '/bfm/observation'
DIAGNOSTICS = TOPIC + '/diagnostics'
CAMERAS = ('head', 'left_wrist', 'right_wrist')
SESSION = uuid4().hex
SECOND = 10**9


def contract():
    return dict(mode='source_synchronized', version=1, frequency_hz=int(POLICY_HZ),
                simulation_session_id=SESSION, topic=TOPIC)


@dataclass
class Capture:
    episode: str
    physics_step: int
    stamp: int
    continuous: int
    started: int
    reference: tuple
    measurement: object
    frames: dict = field(default_factory=dict)


@dataclass(frozen=True)
class Frame:
    episode: str
    name: str
    product: str
    reference: tuple
    stamp: int
    continuous: int
    rgb: bytes


def lookup(samples, reference):
    """Never accept a nearest-neighbour or current-time fallback."""
    matches = [(round(s.data.sim_time * SECOND), round(s.data.sim_time_monotonic * SECOND))
               for s in samples if s.valid and
               (s.time.numerator, s.time.denominator) == reference]
    if len(matches) != 1 or reference[1] <= 0:
        raise ValueError('missing or ambiguous Fabric time sample')
    return matches[0]


class ObservationSynchronizer:
    def __init__(self, episode, publish, clock=monotonic_ns, timeout=SECOND):
        self.episode, self.publish, self.clock, self.timeout = episode, publish, clock, timeout
        self.schedule = SimPolicyClock(int(POLICY_HZ))
        self.pending = {}
        self.last = self.origin = None
        self.last_refs = {}
        self.sequence = self.dropped = self.invalid = self.incomplete = 0
        self.latencies = []
        self.assembly = self.skew = None
        self.reason = ''
        self.missed = 0

    def reject(self, reason, stamp=None):
        self.invalid += 1
        self.reason = reason
        if self.pending.pop(stamp, None) is not None:
            self.dropped += 1

    def flush(self, reason):
        self.incomplete += len(self.pending)
        self.dropped += len(self.pending)
        self.pending.clear()
        self.reason = reason

    def expire(self):
        for stamp, capture in list(self.pending.items()):
            if self.clock() - capture.started >= self.timeout:
                self.incomplete += 1
                self.reject('camera timeout', stamp)

    def step(self, identity, read, current, reference):
        self.expire()
        step, stamp, continuous = identity
        if self.last and any(a <= b for a, b in zip(identity, self.last)):
            self.flush('clock or step reset')
            raise ValueError('non-increasing PhysX identity, restart episode')
        self.last = identity
        if self.origin is None:
            self.origin = stamp, self.clock()
        # Phase is learned once from a real head render, independent of PLAY latency.
        if self.schedule.origin is None:
            return
        previous = self.schedule.index
        if not self.schedule.advance(stamp):
            return
        self.missed += self.schedule.index - previous - 1
        self.dropped += self.schedule.index - previous - 1
        if len(self.pending) >= 16:
            self.reject('capture queue full', next(iter(self.pending)))
        started = self.clock()
        measurement = read()
        if current() != identity or measurement is None:
            self.dropped += 1
            self.reject('physics advanced during measurement')
            return
        self.pending[stamp] = Capture(self.episode, step, stamp, continuous, started, reference, measurement)

    def frame(self, frame):
        self.expire()
        if (frame.episode != self.episode or frame.name not in CAMERAS or
                not self.last or frame.stamp > self.last[1] or frame.stamp < self.origin[0]):
            return self.reject('wrong episode, product or time')
        ref = Fraction(*frame.reference)
        if ref <= self.last_refs.get(frame.name, -1):
            return self.reject('duplicate/stale render', frame.stamp)
        self.last_refs[frame.name] = ref
        if self.schedule.origin is None and frame.name == 'head':
            self.schedule.advance(frame.stamp)
        capture = self.pending.get(frame.stamp)
        if capture is None:
            return  # Off-policy render or already expired.
        if (frame.reference != capture.reference or frame.continuous != capture.continuous or frame.name in capture.frames
                or len(frame.rgb) != 640*480*3 or not frame.product
                or any(other.reference != frame.reference or other.product == frame.product
                       for other, _ in capture.frames.values())):
            return self.reject('inconsistent render evidence', frame.stamp)
        capture.frames[frame.name] = frame, self.clock() - capture.started
        if len(capture.frames) != 3:
            return
        # A later complete set supersedes any holes. Never emit out of order.
        for old in list(self.pending):
            if old < frame.stamp:
                self.incomplete += 1
                self.reject('missed camera deadline', old)
        del self.pending[frame.stamp]
        self.latencies = [capture.frames[name][1] for name in CAMERAS]
        self.skew = max(abs(f.stamp-capture.stamp) for f, _ in capture.frames.values())
        try:
            self.assembly = self.publish(self.sequence + 1, capture)
        except Exception:
            self.dropped += 1
            raise
        self.sequence += 1

    def diagnostics(self):
        sim = self.last[1] - self.origin[0] if self.origin else 0
        wall = self.clock() - self.origin[1] if self.origin else 0
        return dict(episode_id=self.episode, simulation_session_id=SESSION,
                    observation_sync_skew_ns=self.skew, camera_capture_latency_ns=self.latencies,
                    observation_assembly_latency_ns=self.assembly, incomplete_snapshots=self.incomplete,
                    invalid_snapshots=self.invalid, dropped_snapshots=self.dropped,
                    effective_observation_hz=self.sequence*SECOND/sim if sim else 0,
                    real_time_factor=sim/wall if wall else 0, published=self.sequence,
                    missed_deadlines=self.missed, pending=len(self.pending), last_error=self.reason)


def validate_snapshot(msg, episode, session, previous=None):
    """Validate the atomic wire envelope independently at the recording boundary."""
    from .recording_readiness import stamp_ns
    from .bfm_contract import STATE_FIELD_SIZES, LEFT_ARM_JOINTS, RIGHT_ARM_JOINTS
    identity = (msg.step_id, msg.physics_step_id, msg.simulation_timestamp_ns,
                msg.monotonic_simulation_ns)
    if (not msg.valid or msg.contract_version != 1 or msg.episode_id != episode
            or msg.simulation_session_id != session or min(identity) <= 0
            or (previous and any(a <= b for a, b in zip(identity, previous)))
            or msg.completed_simulation_ns < identity[2] or not msg.completed_unix_ns):
        raise ValueError('invalid or duplicate observation identity')
    joints = msg.joints
    if (not joints.name or len(set(joints.name)) != len(joints.name)
            or len(joints.position) != len(joints.name) or len(joints.velocity) != len(joints.name)
            or not msg.task.header.frame_id or stamp_ns(joints.header.stamp) != identity[2]
            or stamp_ns(msg.task.header.stamp) != identity[2]):
        raise ValueError('missing or inconsistent measured state')
    if any(not isfinite(x) for row in (joints.position, joints.velocity) for x in row):
        raise ValueError('nonfinite joint state')
    for field_name, size in STATE_FIELD_SIZES.items():
        row = getattr(msg.task, field_name, ())
        if len(row) != size or not all(map(isfinite, row)):
            raise ValueError('invalid measured task field '+field_name)
    names = list(joints.name)
    for side, arm in [('left', LEFT_ARM_JOINTS), ('right', RIGHT_ARM_JOINTS)]:
        for kind in ('position', 'velocity'):
            measured = [getattr(joints, kind)[names.index(name)] for name in arm]
            if measured != list(getattr(msg.task, side+'_arm_'+kind)):
                raise ValueError('arm state disagrees with joint measurement')
    refs = list(zip(msg.reference_numerators, msg.reference_denominators))
    if (len(set(msg.render_products)) != 3 or not all(msg.render_products)
            or len(refs) != 3 or len(set(refs)) != 1 or refs[0][1] <= 0 or len(msg.images) != 3):
        raise ValueError('invalid camera provenance')
    for name, image in zip(CAMERAS, msg.images):
        if (image.header.frame_id != name+'_camera' or stamp_ns(image.header.stamp) != identity[2]
                or (image.width, image.height, image.step, image.encoding) != (640,480,1920,'rgb8')
                or len(image.data) != 480*1920):
            raise ValueError('invalid observation image')
    return identity
