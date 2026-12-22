"""Isaac 6.x adapter following Camera._data_acquisition_callback's SDG path."""
from array import array
import json
from time import monotonic_ns, time_ns

import carb.eventdispatcher
import omni.graph.core as og
import omni.replicator.core as rep
import omni.syntheticdata._syntheticdata as sd
import omni.usd
from isaacsim.core.simulation_manager import SimulationManager as Manager, IsaacEvents
from pxr import UsdRender
from dynamic_biped.msg import ObservationSnapshot
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import String
from rclpy.qos import QoSProfile, ReliabilityPolicy

from .collection_graph import _camera_bindings, CAMERA_FRAMES
from .observation_sync import (CAMERAS, DIAGNOSTICS, Frame, ObservationSynchronizer,
                               SECOND, SESSION, TOPIC, lookup, validate_snapshot)


class IsaacObservation:
    def __init__(self, node, timeline, episode):
        self.node, self.timeline = node, timeline
        self.sync = ObservationSynchronizer(episode, self.publish)
        self.api = Manager._simulation_manager_interface
        self.api.get_all_samples()  # Required for exact lookups.
        self.sdg = sd.acquire_syntheticdata_interface()
        self.graph = og.Controller()
        self.publisher = node.create_publisher(ObservationSnapshot, TOPIC, QoSProfile(
            depth=2, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.stats = node.create_publisher(String, DIAGNOSTICS, 2)
        self.products = {}
        self.attached = []
        self.observer = self.callback = None
        self.closed = False
        self.next_report = 0
        self.failure = None
        try:
            for name, (camera, creator, _) in _camera_bindings(node.stage).items():
                attr = self.graph.attribute(str(creator.GetPath()) + '.outputs:renderProductPath')
                path = str(self.graph.get(attr))
                product = UsdRender.Product.Get(node.stage, path)
                if (not product or path in self.products or
                        product.GetCameraRel().GetForwardedTargets() != [camera.GetPath()]):
                    raise ValueError(f'unverified live render product for {name}: {path}')
                rgb, reference = [rep.AnnotatorRegistry.get_annotator(key)
                                  for key in ('rgb', 'ReferenceTime')]
                for annotator in (rgb, reference):
                    annotator.attach([path])
                    self.attached.append((annotator, path))
                self.products[path] = name, rgb, reference, product, camera.GetPath()
            self.pipeline = self.graph.graph('/Render/PostProcess/SDGPipeline')
            self.observer = carb.eventdispatcher.get_eventdispatcher().observe_event(
                event_name=omni.usd.get_context().stage_rendering_event_name(
                    omni.usd.StageRenderingEventType.NEW_FRAME, True),
                on_event=self.render, observer_name='bfm.source_observation')
            self.callback = Manager.register_callback(self.physics, IsaacEvents.POST_PHYSICS_STEP, order=100)
        except Exception:
            self.close()
            raise

    def identity(self):
        return (Manager.get_num_physics_steps(), round(Manager.get_simulation_time()*SECOND),
                round(self.api.get_simulation_time_monotonic()*SECOND))

    def read(self):
        if Manager.get_physics_simulation_view() is not self.node.sampler.simulation_view:
            raise RuntimeError('physics view replaced')
        task = self.node.measured_message(Manager.get_simulation_time())
        names, positions, velocities = self.node.sampler.joints
        joints = JointState(name=names, position=positions, velocity=velocities)
        joints.header.stamp = task.header.stamp
        return task, joints

    def physics(self, *_):
        if not self.closed and not self.failure and self.timeline.is_playing():
            try:
                # SimulationManager writes its time sample at post-step order 0.
                key = self.api.get_current_time()
                self.sync.step(self.identity(), self.read, self.identity,
                               (key.numerator, key.denominator))
            except Exception as error:
                self.failure = str(error) or type(error).__name__

    def render(self, event):
        if self.closed or self.failure or not self.timeline.is_playing():
            return
        try:
            path = self.sdg.parse_rendered_simulation_event(
                event['product_path_handle'], event['results'])[0]
            if path not in self.products:
                return
            name, rgb, reference, product, camera = self.products[path]
            if product.GetCameraRel().GetForwardedTargets() != [camera]:
                raise ValueError('camera binding changed')
            self.graph.evaluate_sync(graph_id=self.pipeline)
            data = reference.get_data()
            key = (int(data['referenceTimeNumerator']), int(data['referenceTimeDenominator']))
            stamp, continuous = lookup(self.api.get_all_samples(), key)
            if self.sync.schedule.origin is not None and stamp not in self.sync.pending:
                return
            pixels = rgb.get_data()
            if pixels.dtype.name != 'uint8' or pixels.shape not in ((480,640,4), (480,640,3)):
                raise ValueError('invalid RGB buffer')
            self.sync.frame(Frame(self.sync.episode, name, path, key, stamp, continuous,
                                  pixels[:, :, :3].tobytes()))
        except Exception as error:
            self.sync.reject(str(error) or type(error).__name__)

    def publish(self, sequence, capture):
        task, joints = capture.measurement
        msg = ObservationSnapshot(contract_version=1, valid=True, simulation_session_id=SESSION,
                                  episode_id=capture.episode, step_id=sequence,
                                  physics_step_id=capture.physics_step, simulation_timestamp_ns=capture.stamp,
                                  monotonic_simulation_ns=capture.continuous, task=task, joints=joints)
        for index, name in enumerate(CAMERAS):
            frame, latency = capture.frames[name]
            image = Image(width=640, height=480, encoding='rgb8', step=1920,
                          data=array('B', frame.rgb))
            image.header.frame_id = CAMERA_FRAMES[name]
            image.header.stamp.sec, image.header.stamp.nanosec = divmod(frame.stamp, SECOND)
            msg.images[index] = image
            msg.render_products[index] = frame.product
            msg.reference_numerators[index], msg.reference_denominators[index] = frame.reference
            msg.camera_capture_latency_ns[index] = latency
        msg.completed_simulation_ns = self.identity()[1]
        if msg.completed_simulation_ns < capture.stamp:
            raise ValueError('rollback before publication')
        msg.completed_unix_ns = time_ns()
        msg.observation_assembly_latency_ns = monotonic_ns() - capture.started
        validate_snapshot(msg, capture.episode, SESSION)
        self.publisher.publish(msg)
        return msg.observation_assembly_latency_ns

    def poll(self):
        if self.failure:
            raise RuntimeError(self.failure)
        self.sync.expire()
        if monotonic_ns() >= self.next_report:
            self.stats.publish(String(data=json.dumps(self.sync.diagnostics())))
            self.next_report = monotonic_ns() + SECOND

    def close(self):
        self.closed = True
        self.sync.flush('stop')
        self.observer = None
        if self.callback is not None:
            try:
                Manager.deregister_callback(self.callback)
            except Exception as error:
                self.node.get_logger().warning(f'Physics callback removal failed: {error}')
        for annotator, path in self.attached:
            try:
                annotator.detach([path])
            except Exception as error:
                self.node.get_logger().warning(f'Observation detach failed: {error}')
