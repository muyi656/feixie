#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Run full-frame RKNN detection through the synchronized ROS1 node."""

import sys
import traceback
import types

import rospy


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


class _LazyFullFrameVisionDetector:
    def __new__(cls,*args,**kwargs):
        # Delay RKNN import until rospy.init_node() has initialized logging.
        from vision_detector_fullframe_yolov8_multi import VisionDetector
        # Keep this dedicated full-frame entry point on the Task1 12-class
        # model when no explicit private parameter is supplied.
        if not rospy.has_param("~model_path"):
            kwargs["model_path"]="task1_v4m_best.rknn"
        if not rospy.has_param("~class_names"):
            kwargs["class_names"]=list(TASK1_CLASS_NAMES)
        detector=VisionDetector(*args,**kwargs)

        # Some RKNNLite builds replace the standard Python logging names.
        # rosgraph requires these standard maps for subsequent rospy.log calls.
        import logging
        logging._nameToLevel.clear()
        logging._nameToLevel.update({
            "CRITICAL":50,
            "FATAL":50,
            "ERROR":40,
            "WARN":30,
            "WARNING":30,
            "INFO":20,
            "DEBUG":10,
            "NOTSET":0,
        })
        logging._levelToName.clear()
        logging._levelToName.update({
            50:"CRITICAL",
            40:"ERROR",
            30:"WARNING",
            20:"INFO",
            10:"DEBUG",
            0:"NOTSET",
        })
        return detector


_compatibility_module=types.ModuleType("vision_detector")
_compatibility_module.VisionDetector=_LazyFullFrameVisionDetector
sys.modules["vision_detector"]=_compatibility_module

from vision_node_time_synced import VisionNode  # noqa: E402


if __name__ == "__main__":
    try:
        VisionNode().run()
    except rospy.ROSInterruptException:
        pass
    except Exception as exc:
        traceback.print_exc()
        try:
            rospy.logfatal(
                "Full-frame synchronized RKNN node failed: %s",exc
            )
        except Exception:
            pass
        raise SystemExit(1)
