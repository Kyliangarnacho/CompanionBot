"""Original YOLO/ByteTrack RGB adapter for the shadow RGB-D contract.

Only standard color pixels and acquisition metadata enter this node. Depth,
TF, simulation actors and person identity are absent from the AI boundary.
A single latest-frame slot bounds inference backlog; source changes fail closed.
"""
from collections import OrderedDict
import copy
import json
from pathlib import Path
import threading
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from companionbot_interfaces.msg import PersonDetection, PersonDetectionArray, RgbdFrameMetadata
from sensor_msgs.msg import Image
from companionbot_contracts.paths import repository_root
from companionbot_perception.core.camera import ColorFrame
from companionbot_perception.core.detection_stream import process_person_frame
from companionbot_perception.core.person_detector import PersonDetector, PersonDetectorConfig
from companionbot_perception.core.person_tracker import PersonTracker
from companionbot_perception.core.ultralytics_bytetrack import UltralyticsByteTrackBackend


def frame_key(header):
    return (header.stamp.sec, header.stamp.nanosec, header.frame_id)


class RgbdDetector(Node):
    def __init__(self):
        super().__init__('rgbd_detector')
        def param(name, default):
            return self.declare_parameter(name, default).value
        self.model_path = str(param('model_path', str(repository_root()/'yolo26n.pt')))
        if not Path(self.model_path).is_file():
            raise FileNotFoundError('existing_person_detector_checkpoint_required:'+self.model_path)
        self.output = str(param('output_file', ''))
        event_file = str(param('event_file', ''))
        self._events = Path(event_file).open('x') if event_file else None
        self._event_lock = threading.Lock()
        self.imgsz = int(param('imgsz', 640))
        self.inference_threads = int(param('inference_threads', 2))
        self._images, self._metadata = OrderedDict(), OrderedDict()
        self._condition = threading.Condition()
        self._pending = None
        self._stop = False
        self.failure = None
        self._identity = None
        self._last_sequence = -1
        self.counts = dict(images=0, paired=0, overwritten=0, processed=0, rejected=0)
        self.pub = self.create_publisher(PersonDetectionArray, 'rgbd/detections', qos_profile_sensor_data)
        self.create_subscription(Image, 'rgbd/color/image_raw', self.image, qos_profile_sensor_data)
        self.create_subscription(RgbdFrameMetadata, 'rgbd/metadata', self.metadata, qos_profile_sensor_data)
        self._worker = threading.Thread(target=self.work, name='rgbd-original-yolo', daemon=True)
        self._worker.start()

    def image(self, msg):
        self.counts['images'] += 1
        self.event('image_received', stamp_ns=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec)
        self._images[frame_key(msg.header)] = (msg, time.perf_counter())
        self.match(frame_key(msg.header))

    def metadata(self, msg):
        self.event('metadata_received', sequence=msg.color_source.sequence,
            source_epoch=msg.color_source.source_epoch,
            stamp_ns=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec)
        self._metadata[frame_key(msg.header)] = msg
        self.match(frame_key(msg.header))

    def match(self, key):
        if key in self._images and key in self._metadata:
            image, arrived = self._images.pop(key)
            meta = self._metadata.pop(key)
            source = meta.color_source
            identity = (source.source_id, source.source_epoch, source.clock_id)
            if (not meta.valid or not source.has_sequence or not source.has_source_time
                    or not all(identity) or (self._identity is not None and identity != self._identity)
                    or source.sequence <= self._last_sequence):
                self.counts['rejected'] += 1
                self.event('pair_rejected', sequence=source.sequence, source_epoch=source.source_epoch)
                return
            self._identity, self._last_sequence = identity, source.sequence
            with self._condition:
                if self._pending is not None:
                    self.counts['overwritten'] += 1
                    old = self._pending[1].color_source
                    self.event('latest_overwritten', sequence=old.sequence, source_epoch=old.source_epoch)
                self._pending = (image, meta, arrived)
                self.counts['paired'] += 1
                self.event('paired', sequence=source.sequence, source_epoch=source.source_epoch)
                self._condition.notify()
        for cache in (self._images, self._metadata):
            while len(cache) > 8:
                evicted, _ = cache.popitem(last=False)
                self.event('unpaired_evicted', stamp_ns=evicted[0]*10**9+evicted[1],
                    cache='image' if cache is self._images else 'metadata')
                self.counts['rejected'] += 1

    def event(self, event, **fields):
        if self._events:
            row = dict(event=event, host_s=time.perf_counter(), **fields)
            with self._event_lock:
                self._events.write(json.dumps(row)+'\n')

    def work(self):
        tracker = None
        log = None
        try:
            import torch
            torch.set_num_threads(self.inference_threads)
            detector = PersonDetector(PersonDetectorConfig(self.model_path, self.imgsz, .25, 'cpu'))
            tracker = PersonTracker(UltralyticsByteTrackBackend())
            if self.output:
                Path(self.output).parent.mkdir(parents=True, exist_ok=True)
                log = Path(self.output).open('w')
            while True:
                with self._condition:
                    self._condition.wait_for(lambda: self._stop or self._pending is not None)
                    if self._stop:
                        return
                    image, meta, arrived = self._pending
                    self._pending = None
                result = PersonDetectionArray(header=copy.deepcopy(image.header),
                    source=copy.deepcopy(meta.color_source), width=image.width, height=image.height)
                started = time.perf_counter()
                cpu_started = time.thread_time()
                detector_result = None
                tracked_at = started
                if (image.encoding not in ('rgb8', 'bgr8') or image.step < image.width*3
                        or len(image.data) != image.step*image.height):
                    result.valid, result.reason = False, 'invalid_color_encoding_or_layout'
                else:
                    pixels = np.frombuffer(image.data, np.uint8).reshape(image.height, image.step)
                    bgr = pixels[:, :image.width*3].reshape(image.height, image.width, 3)
                    if image.encoding == 'rgb8':
                        bgr = bgr[:, :, ::-1]
                    bgr = np.ascontiguousarray(bgr)
                    frame = ColorFrame(bgr, meta.color_source.sequence,
                        meta.color_source.source_id+':'+meta.color_source.source_epoch,
                        image.width, image.height, arrived)
                    detector_result = process_person_frame(frame, detector)
                    tracks = tracker.update(detector_result)
                    tracked_at = time.perf_counter()
                    # Ultralytics' first predict can reset the public CPU thread
                    # setting. Restore once before further calls; no second AI worker.
                    if torch.get_num_threads() != self.inference_threads:
                        torch.set_num_threads(self.inference_threads)
                    result.valid, result.reason = True, 'original_yolo_bytetrack_person_only'
                    result.detections = [PersonDetection(track_id=t.track_id, confidence=t.confidence,
                        x_min=t.bbox_xyxy_px[0], y_min=t.bbox_xyxy_px[1],
                        x_max=t.bbox_xyxy_px[2], y_max=t.bbox_xyxy_px[3]) for t in tracks.tracks]
                publish_begin = time.perf_counter()
                self.pub.publish(result)
                published_at = time.perf_counter()
                self.counts['processed'] += 1
                if log:
                    log.write(json.dumps(dict(sequence=result.source.sequence,
                        source_epoch=result.source.source_epoch, source_id=result.source.source_id,
                        source_time_s=result.source.source_time_s, image_arrival_host_s=arrived,
                        inference_begin_host_s=started, ready_host_s=time.perf_counter(),
                        detector_begin_host_s=detector_result.inference_start_time_s if detector_result else None,
                        detector_end_host_s=detector_result.inference_end_time_s if detector_result else None,
                        tracker_end_host_s=tracked_at, publication_begin_host_s=publish_begin,
                        published_host_s=published_at, torch_threads=torch.get_num_threads(),
                        worker_thread_cpu_s=time.thread_time()-cpu_started,
                        backend='ultralytics_pytorch_cpu',
                        predictor_imgsz=list(detector._model.predictor.imgsz) if detector_result else None,
                        predictor_rect=bool(detector._model.predictor.args.rect) if detector_result else None,
                        imgsz=self.imgsz, raw_person_count=len(detector_result.detections) if detector_result else 0,
                        reason=result.reason, boxes=[dict(track_id=d.track_id,confidence=d.confidence,
                            bbox=[d.x_min,d.y_min,d.x_max,d.y_max]) for d in result.detections],
                        counts=dict(self.counts)))+'\n')
                    log.flush()
        except Exception as error:
            self.get_logger().error('rgbd_detector_failed:'+repr(error))
            self.failure = error
            self._stop = True
        finally:
            if tracker is not None:
                tracker.close()
            if log:
                log.close()

    def destroy_node(self):
        with self._condition:
            self._stop = True
            self._condition.notify_all()
        self._worker.join(timeout=20.)
        if self._worker.is_alive():
            raise RuntimeError('rgbd_inference_worker_did_not_stop')
        if self._events:
            if self._pending:
                source = self._pending[1].color_source
                self.event('pending_shutdown', sequence=source.sequence, source_epoch=source.source_epoch)
            self.event('shutdown', counts=dict(self.counts))
            self._events.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = RgbdDetector()
    try:
        while rclpy.ok() and not node._stop:
            rclpy.spin_once(node, timeout_sec=.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if node.failure is not None:
        raise RuntimeError('rgbd_detector_failed') from node.failure


if __name__ == '__main__':
    main()
