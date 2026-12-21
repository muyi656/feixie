#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Full-frame YOLOv8 RKNN detection with timestamped multi-target output.

Every complete camera frame is sent directly to the RKNN model.  There is no
red-pentagon proposal, contour gate, template matching or rotation step.

The return structure is compatible with ``vision_node_time_synced.py``:
``observations`` contains every accepted target from the same frame, while at
most one observation has ``move=True`` and is used for lateral steering.
"""

import math

import cv2

from yolov8_rknn_detector import YOLODetector


TASK1_CLASS_NAMES=[
    "machine_gunner",
    "rocketeer",
    "multirotor",
    "fixed_wing",
    "truck",
    "air_defense",
    "tank",
    "helicopter",
    "fighter",
    "transport",
    "recon",
    "bomber",
]


class VisionDetector:
    def __init__(
        self,
        model_path="task1_v4m_best.rknn",
        conf=0.40,
        nms=0.45,
        input_size=640,
        preprocess_mode="letterbox",
        class_names=None,
        pentagon_min_area_pixels=1000.0,
        pentagon_epsilon=0.02,
        pentagon_kernel=5,
        pentagon_max_candidates=8,
        target_lock_distance_px=250.0,
        target_lock_lost_frames=5,
        multi_target_min_confidence=0.50,
    ):
        # These arguments are accepted only to keep the common detector API.
        _ = (
            pentagon_min_area_pixels,
            pentagon_epsilon,
            pentagon_kernel,
            pentagon_max_candidates,
        )
        if class_names is None:
            class_names=list(TASK1_CLASS_NAMES)
        self.yolo=YOLODetector(
            weight=model_path,
            conf=conf,
            nms=nms,
            input_size=input_size,
            preprocess_mode=preprocess_mode,
            class_names=class_names,
            output_format="auto",
        )
        self.target_lock_distance_px=max(
            1.0,float(target_lock_distance_px)
        )
        self.target_lock_lost_frames=max(
            0,int(target_lock_lost_frames)
        )
        self.multi_target_min_confidence=float(
            multi_target_min_confidence
        )
        self.locked_center=None
        self.lock_lost_count=0

    @staticmethod
    def _center(detection):
        x1,y1,x2,y2=detection["bbox"]
        return (
            (float(x1)+float(x2))*0.5,
            (float(y1)+float(y2))*0.5,
        )

    @staticmethod
    def _area(detection):
        x1,y1,x2,y2=detection["bbox"]
        return (
            max(0.0,float(x2)-float(x1))
            * max(0.0,float(y2)-float(y1))
        )

    @staticmethod
    def _distance(point_a,point_b):
        return math.hypot(
            float(point_a[0])-float(point_b[0]),
            float(point_a[1])-float(point_b[1]),
        )

    @staticmethod
    def _empty(frame):
        return {
            "found":False,
            "dx":0.0,
            "dy":0.0,
            "number":-1,
            "confidence":0.0,
            "bbox":None,
            "image":frame,
            "move":False,
            "observations":[],
        }

    def _select_primary(self,detections):
        """Keep a spatially stable steering target without hiding others."""
        if self.locked_center is not None:
            nearby=[]
            for detection in detections:
                distance=self._distance(
                    self._center(detection),self.locked_center
                )
                if distance <= self.target_lock_distance_px:
                    nearby.append((distance,detection))
            if nearby:
                self.lock_lost_count=0
                return min(nearby,key=lambda item:item[0])[1]

            self.lock_lost_count+=1
            if self.lock_lost_count <= self.target_lock_lost_frames:
                # Continue publishing the other detections for geolocation,
                # but do not jump steering to another physical target yet.
                return None
            self.locked_center=None
            self.lock_lost_count=0

        if not detections:
            return None
        return max(
            detections,
            key=lambda item:(
                float(item.get("conf",0.0)),self._area(item)
            ),
        )

    def detect(self,frame):
        output=self._empty(frame)
        if frame is None or frame.size == 0:
            return output

        image_h,image_w=frame.shape[:2]
        all_detections=self.yolo.detect(frame)
        detections=[
            item for item in all_detections
            if float(item.get("conf",0.0))
            > self.multi_target_min_confidence
        ]
        primary=self._select_primary(detections)

        observations=[]
        for detection in detections:
            center_x,center_y=self._center(detection)
            observations.append({
                "dx":float(center_x-image_w*0.5),
                "dy":float(center_y-image_h*0.5),
                "number":int(detection["class"]),
                "confidence":float(detection.get("conf",0.0)),
                "bbox":tuple(int(value) for value in detection["bbox"]),
                "move":detection is primary,
            })

        debug_frame=self.yolo.draw(frame.copy(),detections)
        image_center=(
            int(round(image_w*0.5)),int(round(image_h*0.5))
        )
        cv2.circle(debug_frame,image_center,6,(255,0,255),-1)

        if primary is not None:
            center_x,center_y=self._center(primary)
            self.locked_center=(center_x,center_y)
            self.lock_lost_count=0
            x1,y1,x2,y2=primary["bbox"]
            selected_center=(
                int(round(center_x)),int(round(center_y))
            )
            cv2.rectangle(
                debug_frame,(x1,y1),(x2,y2),(0,255,255),3
            )
            cv2.circle(debug_frame,selected_center,6,(0,0,255),-1)
            cv2.line(
                debug_frame,image_center,selected_center,(0,255,255),2
            )
            output.update({
                "found":True,
                "dx":float(center_x-image_w*0.5),
                "dy":float(center_y-image_h*0.5),
                "number":int(primary["class"]),
                "confidence":float(primary.get("conf",0.0)),
                "bbox":tuple(int(value) for value in primary["bbox"]),
                "move":True,
            })

        output["image"]=debug_frame
        output["observations"]=observations
        return output

    def reset_mission(self):
        self.locked_center=None
        self.lock_lost_count=0

    def close(self):
        self.yolo.release()

    def __del__(self):
        try:
            self.close()
        except Exception:
            pass
