#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Shared timestamped ROS launcher for blue template-recognition profiles."""

import os
import sys
import traceback
import types

import rospy


def run(profile_name, default_hue_min, default_hue_max,
        default_saturation_min=55, default_value_min=45,
        default_white_saturation_max=125,
        default_small_white_saturation_max=145):
    class _LazyBlueVisionDetector:
        def __new__(cls, *args, **kwargs):
            from vision_detector_template_digits_blue import VisionDetector

            base_directory = os.path.dirname(os.path.abspath(__file__))
            kwargs.update({
                "template_dir": rospy.get_param(
                    "~digit_template_dir",
                    os.path.join(base_directory, "digit_templates"),
                ),
                "template_min_red_area_pixels": float(rospy.get_param(
                    "~template_min_red_area_pixels", 40.0
                )),
                "template_min_panel_side_pixels": float(rospy.get_param(
                    "~template_min_panel_side_pixels", 15.0
                )),
                "template_panel_size": int(rospy.get_param(
                    "~template_panel_size", 192
                )),
                "template_min_match_score": float(rospy.get_param(
                    "~template_min_match_score", 0.48
                )),
                "template_min_match_margin": float(rospy.get_param(
                    "~template_min_match_margin", 0.018
                )),
                "template_red_saturation_min": int(rospy.get_param(
                    "~template_red_saturation_min", 55
                )),
                "template_red_value_min": int(rospy.get_param(
                    "~template_red_value_min", 50
                )),
                "template_white_saturation_max": int(rospy.get_param(
                    "~template_white_saturation_max",
                    default_white_saturation_max,
                )),
                "template_white_value_min": int(rospy.get_param(
                    "~template_white_value_min", 145
                )),
                "template_small_target_side_pixels": float(rospy.get_param(
                    "~template_small_target_side_pixels", 45.0
                )),
                "template_small_white_saturation_max": int(rospy.get_param(
                    "~template_small_white_saturation_max",
                    default_small_white_saturation_max,
                )),
                "template_small_white_value_min": int(rospy.get_param(
                    "~template_small_white_value_min", 115
                )),
                "multi_target_min_confidence": float(rospy.get_param(
                    "~multi_target_min_confidence", 0.50
                )),
                "target_hue_min": int(rospy.get_param(
                    "~template_target_hue_min", default_hue_min
                )),
                "target_hue_max": int(rospy.get_param(
                    "~template_target_hue_max", default_hue_max
                )),
                "target_saturation_min": int(rospy.get_param(
                    "~template_target_saturation_min",
                    default_saturation_min,
                )),
                "target_value_min": int(rospy.get_param(
                    "~template_target_value_min", default_value_min
                )),
                "white_adaptive_value_ratio": float(rospy.get_param(
                    "~template_white_adaptive_value_ratio", 0.55
                )),
                "white_adaptive_value_floor": int(rospy.get_param(
                    "~template_white_adaptive_value_floor", 35
                )),
            })
            rospy.loginfo(
                "Template blue profile=%s HSV H=%d..%d S>=%d V>=%d "
                "white_S<=%d adaptive_V_ratio=%.2f floor=%d",
                profile_name,
                kwargs["target_hue_min"],
                kwargs["target_hue_max"],
                kwargs["target_saturation_min"],
                kwargs["target_value_min"],
                kwargs["template_white_saturation_max"],
                kwargs["white_adaptive_value_ratio"],
                kwargs["white_adaptive_value_floor"],
            )
            return VisionDetector(*args, **kwargs)

    compatibility_module = types.ModuleType("vision_detector")
    compatibility_module.VisionDetector = _LazyBlueVisionDetector
    sys.modules["vision_detector"] = compatibility_module

    from vision_node_time_synced import VisionNode

    try:
        VisionNode().run()
    except rospy.ROSInterruptException:
        pass
    except Exception as exc:
        traceback.print_exc()
        try:
            rospy.logfatal(
                "Blue template vision initialization failed (%s): %s",
                profile_name,
                exc,
            )
        except Exception:
            pass
        raise SystemExit(1)

