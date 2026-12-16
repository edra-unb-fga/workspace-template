"""Latest-frame calibrated observations in optical/body frames; never commands PX4."""
import copy
import threading
import time
from collections import deque
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.clock import Clock, ClockType
from cv_bridge import CvBridge
from sensor_msgs.msg import Image,CameraInfo
from vision_msgs.msg import Detection3DArray,Detection3D,ObjectHypothesisWithPose
from visualization_msgs.msg import Marker,MarkerArray
from diagnostic_msgs.msg import DiagnosticArray,DiagnosticStatus,KeyValue
from tf2_ros import Buffer,TransformListener
from tf2_geometry_msgs import do_transform_pose
from camera_tools.probe import calibration_error
from .geometry import pose_candidates,quaternion_from_matrix


def stamp_ns(header):
    return header.stamp.sec*10**9+header.stamp.nanosec


class ArucoNode(Node):
    def __init__(self):
        super().__init__('aruco_observer')
        self.size=float(self.declare_parameter('marker_size_m',.5).value)
        self.dictionary_name=self.declare_parameter('dictionary','DICT_4X4_50').value
        self.target=int(self.declare_parameter('target_id',7).value)
        self.max_age=float(self.declare_parameter('max_age_s',.5).value)
        self.optical_frame=self.declare_parameter('optical_frame','camera_optical_frame').value
        self.body_frame=self.declare_parameter('body_frame','base_link').value
        dictionary=cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco,self.dictionary_name))
        self.detector=cv2.aruco.ArucoDetector(dictionary)
        self.bridge=CvBridge();self.lock=threading.Condition();self.latest=None;self.infos=deque(maxlen=16)
        self.stopped=False;self.last_wall=time.monotonic();self.last_stamp=0;self.state='waiting';self.count=0;self.stale_results=0;self.last_error=float('inf')
        self.visible_ids=[]
        self.tf=Buffer();self.listener=TransformListener(self.tf,self)
        self.optical=self.create_publisher(Detection3DArray,'/perception/aruco/optical',10)
        self.body=self.create_publisher(Detection3DArray,'/perception/aruco/body',10)
        self.markers=self.create_publisher(MarkerArray,'/perception/aruco/markers',10)
        self.diagnostics=self.create_publisher(DiagnosticArray,'/diagnostics',10)
        self.create_subscription(Image,'/camera/image_raw',self.image,qos_profile_sensor_data)
        self.create_subscription(CameraInfo,'/camera/camera_info',self.info,qos_profile_sensor_data)
        self.wall_clock=Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(.2,self.health,clock=self.wall_clock)
        self.worker=threading.Thread(target=self.work,daemon=True);self.worker.start()

    def image(self,msg):
        with self.lock:
            self.latest=msg;self.last_wall=time.monotonic();self.lock.notify()

    def info(self,msg):
        with self.lock:self.infos.append(msg)

    def health(self):
        age=(self.get_clock().now().nanoseconds-self.last_stamp)/1e9 if self.last_stamp else float('inf')
        if time.monotonic()-self.last_wall>5:
            state='stale'
        elif age>self.max_age:
            state='stale_result' if self.state=='stale_result' else 'stale'
        else:
            state=self.state
        status=DiagnosticStatus(name='aruco_observer',hardware_id='camera',level=DiagnosticStatus.OK if state=='observed' else DiagnosticStatus.WARN,message=state,
                                values=[KeyValue(key='frame_age_s',value=str(age)),KeyValue(key='observations',value=str(self.count)),KeyValue(key='stale_results',value=str(self.stale_results)),KeyValue(key='reprojection_error_px',value=str(self.last_error)),KeyValue(key='visible_marker_ids',value=','.join(map(str,self.visible_ids)))])
        out=DiagnosticArray();out.header.stamp=self.get_clock().now().to_msg();out.status=[status];self.diagnostics.publish(out)
        if state!='observed':
            clear=Marker();clear.action=Marker.DELETEALL
            self.markers.publish(MarkerArray(markers=[clear]))

    def work(self):
        while not self.stopped:
            with self.lock:
                self.lock.wait_for(lambda:self.latest is not None or self.stopped,timeout=.5)
                if self.stopped:return
                image,self.latest=self.latest,None
                infos=list(self.infos)
            if image is None:continue
            try:self.process(image,infos)
            except Exception as exc:
                self.state='rejected: '+str(exc);self.get_logger().warning(self.state)

    def _is_fresh(self, stamp):
        return 0 <= (self.get_clock().now().nanoseconds - stamp) / 1e9 <= self.max_age

    def process(self,image,infos):
        stamp=stamp_ns(image.header);self.last_stamp=stamp
        if not self._is_fresh(stamp):
            self.state='stale';return
        if image.header.frame_id!=self.optical_frame:
            self.state='unexpected_frame';return
        matching=[i for i in infos if i.header.frame_id==image.header.frame_id and i.width==image.width and i.height==image.height and abs(stamp_ns(i.header)-stamp)<=50_000_000]
        if not matching:self.state='camera_info_mismatch';return
        info=min(matching,key=lambda i:abs(stamp_ns(i.header)-stamp))
        if calibration_error(info):
            self.state='invalid_calibration';return
        if info.distortion_model not in ('plumb_bob','rational_polynomial',''):
            self.state='unsupported_distortion';return
        k=np.asarray(info.k,dtype=np.float64).reshape(3,3);d=np.asarray(info.d,dtype=np.float64)
        frame=self.bridge.imgmsg_to_cv2(image,desired_encoding='mono8')
        corners,ids,_=self.detector.detectMarkers(frame)
        self.visible_ids=sorted(map(int,ids.flatten())) if ids is not None else []
        optical=Detection3DArray();optical.header=image.header
        body=Detection3DArray();body.header=copy.deepcopy(image.header);body.header.frame_id=self.body_frame
        markers=MarkerArray();clear=Marker();clear.action=Marker.DELETEALL;markers.markers.append(clear)
        pending_state='missing'
        observed_count=0
        if ids is not None and np.count_nonzero(ids == self.target) > 1:
            if not self._is_fresh(stamp):
                self.state='stale_result';self.stale_results+=1;return
            self.state='ambiguous_identity'
            self.optical.publish(optical);self.body.publish(body);self.markers.publish(markers)
            return
        for square,identifier in zip(corners,ids.flatten() if ids is not None else []):
            if int(identifier)!=self.target:continue
            candidates=pose_candidates(square,self.size,k,d)
            if not candidates:pending_state='pose_rejected';continue
            error,rotation,translation=candidates[0];self.last_error=error
            if len(candidates)>1 and candidates[1][0]-error<.1:
                r1=cv2.Rodrigues(rotation)[0];r2=cv2.Rodrigues(candidates[1][1])[0]
                angle=np.arccos(np.clip((np.trace(r1.T@r2)-1)/2,-1,1))
                if angle>np.deg2rad(15):pending_state='ambiguous_pose';continue
            detection=Detection3D();detection.header=image.header;detection.id=str(int(identifier))
            result=ObjectHypothesisWithPose();result.hypothesis.class_id=f'{self.dictionary_name}:{int(identifier)}';result.hypothesis.score=1.0
            pose=result.pose.pose;pose.position.x,pose.position.y,pose.position.z=map(float,translation)
            q=quaternion_from_matrix(cv2.Rodrigues(rotation)[0]);pose.orientation.x,pose.orientation.y,pose.orientation.z,pose.orientation.w=q
            detection.results=[result];detection.bbox.center=pose;detection.bbox.size.x=detection.bbox.size.y=self.size
            optical.detections.append(detection)
            transform=self.tf.lookup_transform(self.body_frame,image.header.frame_id,rclpy.time.Time.from_msg(image.header.stamp))
            converted=copy.deepcopy(detection);converted.header=body.header
            converted.results[0].pose.pose=do_transform_pose(pose,transform)
            converted.bbox.center=converted.results[0].pose.pose;body.detections.append(converted)
            marker=Marker();marker.header=body.header;marker.id=int(identifier);marker.ns='aruco';marker.type=Marker.CUBE;marker.action=Marker.ADD
            marker.pose=converted.bbox.center;marker.scale.x=marker.scale.y=self.size;marker.scale.z=.005
            marker.color.g=1.;marker.color.a=.65;marker.lifetime.sec=1;markers.markers.append(marker)
            pending_state='observed';observed_count+=1
        if not self._is_fresh(stamp):
            self.state='stale_result';self.stale_results+=1;return
        self.state=pending_state;self.count+=observed_count
        self.optical.publish(optical);self.body.publish(body);self.markers.publish(markers)

    def destroy_node(self):
        with self.lock:self.stopped=True;self.lock.notify_all()
        self.worker.join(timeout=2)
        return super().destroy_node()


def main():
    rclpy.init();node=ArucoNode()
    try:rclpy.spin(node)
    finally:node.destroy_node();rclpy.try_shutdown()
