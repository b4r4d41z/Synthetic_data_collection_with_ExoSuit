"""No Isaac/ROS installation needed. Render values and DDS endpoints are fixtures."""
import json
import sys
from types import SimpleNamespace as NS
import unittest
import numpy  # Load before the ROS fixture snapshots sys.modules.

import test_recording_pipeline as harness

sys.path.insert(0, str(harness.ROOT / 'exo2isaacsim/src/isaac_eff_control'))
from isaac_eff_control.observation_sync import (
    CAMERAS, DIAGNOSTICS, SECOND, SESSION, TOPIC, Frame, ObservationSynchronizer,
    contract, lookup, validate_snapshot,
)

RGB = bytes(640 * 480 * 3)


class SourceTests(unittest.TestCase):
    def setUp(self):
        self.now = 0
        self.output = []
        self.sync = ObservationSynchronizer('e', self.emit, lambda: self.now)
        self.step(0)
        self.frame('head', 0)

    def emit(self, seq, capture):
        self.output.append((seq, capture))
        return self.now - capture.started

    def step(self, index, hz=60, advance=False):
        stamp = SECOND + round(index*SECOND/hz)
        identity = index+1, stamp, stamp+10
        self.sync.step(identity, lambda: ('task', 'joints'),
                       lambda: (index+2, stamp, stamp+10) if advance else identity, (index, 60))

    def frame(self, name, index, episode='e', offset=0, ref=None):
        stamp = SECOND + round(index*SECOND/60)
        self.sync.frame(Frame(episode, name, '/'+name, (index if ref is None else ref, 60),
                              stamp, stamp+10+offset, RGB))

    def complete(self, index):
        for name in reversed(CAMERAS):
            self.frame(name, index)

    def test_rational_long_run_non_divisible(self):
        for i in range(1, 10001):
            self.step(i, 100)
        self.assertEqual(self.sync.schedule.index, 1501)
        self.assertEqual(self.sync.dropped + len(self.sync.pending), 1500)
        self.step(11000, 100)
        self.assertEqual(self.sync.schedule.index, 1651)
        self.assertEqual(self.sync.dropped + len(self.sync.pending), 1650)

    def test_delayed_complete_after_another_step(self):
        self.step(4)
        self.step(5)
        self.complete(4)
        self.complete(4)
        self.assertEqual(len(self.output), 1)
        seq, capture = self.output[0]
        self.assertEqual((seq, capture.physics_step, capture.measurement), (1, 5, ('task','joints')))
        self.assertEqual(self.sync.diagnostics()['observation_sync_skew_ns'], 0)

    def test_timeout_and_recovery(self):
        self.step(4)
        self.frame('head', 4)
        self.now = SECOND
        self.sync.expire()
        self.complete(4)
        self.step(8)
        self.complete(8)
        self.assertEqual(self.sync.incomplete, 1)
        self.assertEqual(self.output[0][1].physics_step, 9)

    def test_wrong_step_stale_and_duplicate(self):
        self.step(4, advance=True)
        self.complete(4)
        self.step(8)
        self.frame('head', 8, offset=1)
        self.complete(8)
        self.step(12)
        self.frame('head', 12, ref=8)
        self.complete(12)
        self.step(16)
        self.frame('head', 16)
        self.frame('left_wrist', 16, ref=15)
        self.complete(16)
        self.assertFalse(self.output)

    def test_boundaries(self):
        self.step(4)
        self.frame('head', 4, episode='previous')
        self.frame('left_wrist', 4)
        self.frame('right_wrist', 4)
        self.assertFalse(self.output)
        self.sync.flush('pause')
        self.frame('head', 4)
        self.assertFalse(self.output)
        self.step(8)
        with self.assertRaises(ValueError):
            self.step(1)
        self.assertFalse(self.sync.pending)

    def test_exact_fabric_evidence(self):
        sample = NS(valid=True, time=NS(numerator=1, denominator=60),
                    data=NS(sim_time=2, sim_time_monotonic=5))
        self.assertEqual(lookup([sample], (1,60)), (2*SECOND,5*SECOND))
        for samples in ([], [sample, sample]):
            with self.assertRaises(ValueError):
                lookup(samples, (1,60))
        with self.assertRaises(ValueError):
            lookup([sample], (2,60))


def snapshot(i):
    def header(frame):
        return NS(frame_id=frame, stamp=NS(sec=1, nanosec=i))
    from isaac_eff_control.bfm_contract import STATE_FIELD_SIZES, LEFT_ARM_JOINTS, RIGHT_ARM_JOINTS
    task = NS(header=header('world'), **{k: [0.]*v for k, v in STATE_FIELD_SIZES.items()})
    return NS(contract_version=1, valid=True, episode_id='e', simulation_session_id=SESSION,
              step_id=i, physics_step_id=i*4, simulation_timestamp_ns=SECOND+i,
              monotonic_simulation_ns=SECOND+i, completed_simulation_ns=SECOND+i, completed_unix_ns=1,
              task=task, joints=NS(header=header(''), name=LEFT_ARM_JOINTS+RIGHT_ARM_JOINTS,
                                                        position=[0.]*14, velocity=[0.]*14),
              render_products=CAMERAS, reference_numerators=[i]*3, reference_denominators=[60]*3,
              images=[NS(header=header(name+'_camera'), encoding='rgb8', width=640, height=480,
                         step=1920, data=RGB) for name in CAMERAS])


class RecorderTests(unittest.TestCase):
    setUp = harness.RecordingPipelineTests.setUp

    def test_disagreeing_state(self):
        msg = snapshot(1)
        msg.task.left_arm_position[0] = 1.
        with self.assertRaises(ValueError):
            validate_snapshot(msg, 'e', SESSION)

    def test_duplicate_and_missing(self):
        msg = snapshot(1)
        previous = validate_snapshot(msg, 'e', SESSION)
        with self.assertRaises(ValueError):
            validate_snapshot(msg, 'e', SESSION, previous)
        msg.images.pop()
        with self.assertRaises(ValueError):
            validate_snapshot(msg, 'e', SESSION)

    def start(self, enabled):
        self.overrides['bfm_collection_mode'] = True
        self.modules['dynamic_biped.msg'].ObservationSnapshot = NS
        node = self.recorder.SimRecorder()
        episode = dict(episode_id='e', object_prim_path='/World/Task/Fruits/lemon1')
        if enabled:
            episode['observation_sync'] = contract()
        node.episode_callback(NS(data=json.dumps(dict(phase='playing', boundary_id='b', episode=episode))))
        node.recording_callback(harness.Bool(True))
        return node

    def test_legacy(self):
        node = self.start(False)
        self.assertNotIn(TOPIC, node.topics)
        harness.complete_startup(node)

    def test_required_topic_identity_readiness_and_shutdown(self):
        node = self.start(True)
        for topic in (TOPIC, DIAGNOSTICS, '/bfm/action', '/bfm/source/input_provenance'):
            self.assertIn(topic, self.popen.call_args.args[0])
        self.assertEqual(node._recording_metadata['bfm']['episode']['observation_sync'], contract())
        node.check_process()
        receive = node.subscriptions[TOPIC].callback
        bad = snapshot(1)
        bad.episode_id = 'old'
        receive(bad)
        self.assertIn(TOPIC, node._readiness.errors)
        receive(snapshot(1))
        self.assertTrue(any(m.startswith(TOPIC) for m in node._readiness.missing()))
        receive(snapshot(2))
        node.subscriptions[DIAGNOSTICS].callback(NS(data=json.dumps(
            dict(episode_id='e', simulation_session_id=SESSION))))
        harness.complete_startup(node)
        harness.finalized_bag(node._bag_path)
        self.assertFalse(node._bag_finalized())
        info = dict(rosbag2_bagfile_information=dict(topics_with_message_count=[
            dict(topic_metadata=dict(name=t), message_count=2) for t in (TOPIC, DIAGNOSTICS)]))
        (node._bag_path/'metadata.yaml').write_text(json.dumps(info))
        self.assertTrue(node._bag_finalized())

    def test_stream_loss_closes_gate(self):
        from unittest.mock import Mock
        node = self.start(True)
        node.check_process()
        node._ready_complete = True
        node._startup_error = Mock()
        node._check_readiness()
        node._startup_error.assert_called_once()
        node.destroy_subscription = Mock()
        node._cancel_readiness()
        self.assertEqual(node.destroy_subscription.call_count, 2)


class WireTests(unittest.TestCase):
    def test_mcap_cdr_roundtrip_reverse_receipt(self):
        try:
            from mcap.writer import CompressionType
            from mcap.reader import make_reader
            from mcap_ros2.writer import Writer
            from mcap_ros2.decoder import DecoderFactory
        except ImportError:
            self.skipTest('optional mcap-ros2-support unavailable')
        from io import BytesIO
        directory = harness.ROOT/'exo2isaacsim/src/dynamic_biped/msg'
        schema = (directory/'ObservationSnapshot.msg').read_text()
        nested = {
            'dynamic_biped/BfmState': (directory/'BfmState.msg').read_text(),
            'sensor_msgs/JointState': 'std_msgs/Header header\nstring[] name\nfloat64[] position\n'
                                      'float64[] velocity\nfloat64[] effort\n',
            'sensor_msgs/Image': 'std_msgs/Header header\nuint32 height\nuint32 width\nstring encoding\n'
                                 'uint8 is_bigendian\nuint32 step\nuint8[] data\n',
            'std_msgs/Header': 'builtin_interfaces/Time stamp\nstring frame_id\n',
            'builtin_interfaces/Time': 'int32 sec\nuint32 nanosec\n',
        }
        for name, definition in nested.items():
            schema += '\n' + '='*80 + '\nMSG: ' + name + '\n' + definition
        buffer = BytesIO()
        with Writer(buffer, compression=CompressionType.NONE) as writer:
            definition = writer.register_msgdef('dynamic_biped/ObservationSnapshot', schema)
            for index in (2, 1):
                msg = snapshot(index)
                msg.joints.effort = []
                msg.observation_assembly_latency_ns = 4
                msg.camera_capture_latency_ns = [1,2,3]
                for image in msg.images:
                    image.is_bigendian = 0
                writer.write_message(TOPIC, definition, msg, log_time=3-index)
        buffer.seek(0)
        records = make_reader(buffer, decoder_factories=[DecoderFactory()]).iter_decoded_messages()
        self.assertEqual([validate_snapshot(msg, 'e', SESSION)[0] for _, _, _, msg in records], [2,1])


class AdapterTests(unittest.TestCase):
    setUp = harness.RecordingPipelineTests.setUp

    def test_post_step_and_three_product_events(self):
        from unittest.mock import MagicMock, patch
        modules = {name: MagicMock() for name in (
            'carb', 'carb.eventdispatcher', 'omni', 'omni.graph', 'omni.graph.core',
            'omni.replicator', 'omni.replicator.core', 'omni.syntheticdata',
            'omni.syntheticdata._syntheticdata', 'omni.usd', 'isaacsim',
            'isaacsim.core', 'isaacsim.core.simulation_manager', 'pxr')}
        def envelope(**kwargs):
            return NS(**kwargs, images=[None]*3, render_products=['']*3,
                      reference_numerators=[0]*3, reference_denominators=[0]*3,
                      camera_capture_latency_ns=[0]*3)

        self.modules['dynamic_biped.msg'].ObservationSnapshot = envelope
        self.modules['sensor_msgs.msg'].Image = lambda **kw: NS(header=NS(stamp=NS()), **kw)
        with patch.dict(sys.modules, modules):
            adapter = harness.load_module('mock_isaac_observation',
                'exo2isaacsim/src/isaac_eff_control/isaac_eff_control/isaac_observation.py')
        source = adapter.IsaacObservation.__new__(adapter.IsaacObservation)
        source.closed = source.failure = False
        source.timeline = NS(is_playing=lambda: True)
        source.sync = ObservationSynchronizer('e', source.publish)
        source.publisher = MagicMock()
        source.graph = MagicMock()
        source.pipeline = 'graph'
        source.sdg = NS(parse_rendered_simulation_event=lambda path, _: (path,))
        source.products = {}
        sample = NS(valid=True, time=NS(numerator=60, denominator=60),
                    data=NS(sim_time=1., sim_time_monotonic=1.))
        source.api = NS(get_current_time=lambda: sample.time, get_all_samples=lambda: [sample])
        source.identity = lambda: (sample.time.numerator, round(sample.data.sim_time*SECOND),
                                   round(sample.data.sim_time_monotonic*SECOND))
        fixture = snapshot(round(SECOND/15))
        source.read = lambda: (fixture.task, fixture.joints)
        reference = NS(get_data=lambda: dict(referenceTimeNumerator=sample.time.numerator,
                                              referenceTimeDenominator=60))
        rgb = NS(get_data=lambda: numpy.zeros((480, 640, 4), dtype='uint8'))
        for name in CAMERAS:
            product = NS(GetCameraRel=lambda n=name: NS(GetForwardedTargets=lambda: [n]))
            source.products[name] = name, rgb, reference, product, name
        source.physics()
        source.render(dict(product_path_handle='head', results=[]))
        sample.time.numerator = 64
        sample.data.sim_time = sample.data.sim_time_monotonic = 64/60
        source.physics()
        for name in CAMERAS:
            source.render(dict(product_path_handle=name, results=[]))
        self.assertEqual(source.sync.reason, '')
        source.publisher.publish.assert_called_once()
        msg = source.publisher.publish.call_args.args[0]
        self.assertEqual((msg.physics_step_id, msg.reference_numerators), (64, [64]*3))
