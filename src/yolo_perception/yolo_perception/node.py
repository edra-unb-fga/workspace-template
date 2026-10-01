"""Bounded latest-frame CPU example, isolated from the flight stack."""
import threading
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.qos import qos_profile_sensor_data
from cv_bridge import CvBridge
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2DArray, Detection2D, ObjectHypothesisWithPose


class YoloNode(Node):
    def __init__(self):
        super().__init__('yolo_observer')
        # Only this derived-image process imports inference dependencies.
        import torch
        from ultralytics import YOLO
        self.size = int(self.declare_parameter('input_size', 320).value)
        if self.size not in (320, 640):
            raise ValueError('input_size must be 320 or 640')
        self.max_age = float(self.declare_parameter('max_age_s', .5).value)
        weights = Path(self.declare_parameter('weights', '/opt/models/yolo26n.pt').value)
        if not weights.is_file():
            raise ValueError('pinned local weights missing; build docker/Dockerfile.yolo')
        torch.set_num_threads(2)
        self.model = YOLO(str(weights))
        self.bridge = CvBridge()
        self.lock = threading.Condition()
        self.latest = None
        self.stopped = False
        self.processed = self.replaced = self.stale = 0
        self.duration_ms = self.age_s = 0.
        self.started = self.last_arrival = time.monotonic()
        self.state = 'waiting'
        self.pub = self.create_publisher(Detection2DArray, '/perception/yolo/detections', 10)
        self.diagnostics = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
        self.create_subscription(Image, '/camera/image_raw', self.image, qos_profile_sensor_data)
        self.wall_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(.5, self.health, clock=self.wall_clock)
        self.worker = threading.Thread(target=self.work, daemon=True)
        self.worker.start()

    def image(self, msg):
        with self.lock:
            if self.latest is not None:
                self.replaced += 1
            self.latest = msg
            self.last_arrival = time.monotonic()
            self.lock.notify()

    def age(self, msg):
        stamp = msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        return (self.get_clock().now().nanoseconds-stamp)/1e9

    def work(self):
        while not self.stopped:
            with self.lock:
                self.lock.wait_for(lambda: self.latest is not None or self.stopped, timeout=.5)
                if self.stopped:
                    return
                image, self.latest = self.latest, None
            if image is None:
                continue
            try:
                self.process(image)
            except Exception as exc:
                self.state = 'error: '+str(exc)
                self.get_logger().error(self.state)

    def process(self, image):
        if not 0 <= self.age(image) <= self.max_age:
            self.stale += 1
            self.state = 'stale_input'
            return
        frame = self.bridge.imgmsg_to_cv2(image, desired_encoding='bgr8')
        started = time.monotonic()
        result = self.model.predict(frame, imgsz=self.size, rect=False, device='cpu', verbose=False)[0]
        self.duration_ms = (time.monotonic()-started)*1000
        self.age_s = self.age(image)
        if not 0 <= self.age_s <= self.max_age:
            self.stale += 1
            self.state = 'stale_result'
            return
        output = Detection2DArray()
        output.header = image.header
        # Ultralytics rescales boxes back to the original image dimensions.
        for xyxy, confidence, class_id in zip(result.boxes.xyxy.cpu().tolist(),
                                               result.boxes.conf.cpu().tolist(),
                                               result.boxes.cls.cpu().tolist()):
            x1, y1, x2, y2 = xyxy
            detection = Detection2D()
            detection.header = image.header
            detection.bbox.center.position.x = (x1+x2)/2
            detection.bbox.center.position.y = (y1+y2)/2
            detection.bbox.size_x, detection.bbox.size_y = float(x2-x1), float(y2-y1)
            hypothesis = ObjectHypothesisWithPose()
            hypothesis.hypothesis.class_id = str(int(class_id))
            hypothesis.hypothesis.score = float(confidence)
            # No 3D pose is estimated; consumers must use only class/score/bbox.
            detection.results = [hypothesis]
            output.detections.append(detection)
        self.pub.publish(output)
        self.processed += 1
        self.state = 'processed'

    def health(self):
        state = 'camera_stalled' if time.monotonic()-self.last_arrival > 5 else self.state
        values = {'input_size': self.size, 'processed': self.processed, 'replaced_pending': self.replaced,
                  'stale': self.stale, 'inference_ms': self.duration_ms, 'frame_age_sim_s': self.age_s,
                  'processed_wall_hz': self.processed/max(.001, time.monotonic()-self.started)}
        status = DiagnosticStatus(name='yolo_observer', hardware_id='cpu', message=state,
                                  level=DiagnosticStatus.OK if state == 'processed' else DiagnosticStatus.WARN,
                                  values=[KeyValue(key=key, value=str(value)) for key, value in values.items()])
        output = DiagnosticArray()
        output.header.stamp = self.get_clock().now().to_msg()
        output.status = [status]
        self.diagnostics.publish(output)

    def destroy_node(self):
        with self.lock:
            self.stopped = True
            self.lock.notify_all()
        self.worker.join(timeout=5)
        return super().destroy_node()


def main():
    rclpy.init()
    node = YoloNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
