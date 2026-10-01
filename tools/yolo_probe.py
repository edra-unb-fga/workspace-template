#!/usr/bin/env python3
"""Verify actual 2D detection messages, including valid empty results."""
import argparse
import json
import math
import time
from pathlib import Path

import rclpy
from rclpy.parameter import Parameter
from diagnostic_msgs.msg import DiagnosticArray
from vision_msgs.msg import Detection2DArray


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--seconds',type=float,default=20)
    parser.add_argument('--output',default='/artifacts/yolo-observations.json')
    args=parser.parse_args()
    rclpy.init();node=rclpy.create_node('yolo_probe',parameter_overrides=[Parameter('use_sim_time',value=True)])
    samples=[];diagnostics=[];errors=[]
    def observe(msg):
        stamp=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
        if msg.header.frame_id!='camera_optical_frame' or stamp<=0:
            errors.append('invalid detection header')
        for detection in msg.detections:
            bbox=detection.bbox
            if not all(math.isfinite(x) for x in (bbox.center.position.x,bbox.center.position.y,bbox.size_x,bbox.size_y)) or bbox.size_x<=0 or bbox.size_y<=0:
                errors.append('invalid original-image bounding box')
            if not detection.results or not 0<=detection.results[0].hypothesis.score<=1:
                errors.append('invalid confidence')
        now=node.get_clock().now().nanoseconds/1e9
        samples.append({'stamp_s':stamp,'age_sim_s':now-stamp if now>0 else None,'detections':len(msg.detections)})
    def diagnostic(msg):
        for status in msg.status:
            if status.name=='yolo_observer':
                diagnostics.append({'state':status.message,'values':{v.key:v.value for v in status.values}})
    node.create_subscription(Detection2DArray,'/perception/yolo/detections',observe,10)
    node.create_subscription(DiagnosticArray,'/diagnostics',diagnostic,10)
    deadline=time.monotonic()+args.seconds
    try:
        while time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.1)
        progressed=len(samples)>=10 and samples[-1]['stamp_s']>samples[0]['stamp_s']
        report={'delivered_messages':len(samples),'wall_hz':len(samples)/args.seconds,
                'samples':samples,'diagnostics':diagnostics,'errors':errors,
                'scope':'transport and CPU processing only; no recognition accuracy claim'}
        Path(args.output).write_text(json.dumps(report,indent=2))
        print(f'YOLO delivered={len(samples)}, wall_hz={len(samples)/args.seconds:.1f}, errors={errors}',flush=True)
        return 0 if progressed and any(d['state']=='processed' for d in diagnostics) and not errors else 1
    finally:node.destroy_node();rclpy.shutdown()


if __name__=='__main__':raise SystemExit(main())
