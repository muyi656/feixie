#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Run timestamped pure-algorithm recognition for the new target shape."""

import os
import sys
import traceback
import types

import rospy


class _LazyTemplateVisionDetector:
    def __new__(cls, *args, **kwargs):
        from vision_detector_template_digits_square_triangle import (
            VisionDetector,
        )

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
                "~template_min_match_margin", 0.012
            )),
            "template_red_saturation_min": int(rospy.get_param(
                "~template_red_saturation_min", 55
            )),
            "template_red_value_min": int(rospy.get_param(
                "~template_red_value_min", 50
            )),
            "template_white_saturation_max": int(rospy.get_param(
                "~template_white_saturation_max", 125
            )),
            "template_white_value_min": int(rospy.get_param(
                "~template_white_value_min", 145
            )),
            "template_small_target_side_pixels": float(rospy.get_param(
                "~template_small_target_side_pixels", 45.0
            )),
            "template_small_white_saturation_max": int(rospy.get_param(
                "~template_small_white_saturation_max", 145
            )),
            "template_small_white_value_min": int(rospy.get_param(
                "~template_small_white_value_min", 115
            )),
            "multi_target_min_confidence": float(rospy.get_param(
                "~multi_target_min_confidence", 0.48
            )),
        })
        return VisionDetector(*args, **kwargs)


_compatibility_module = types.ModuleType("vision_detector")
_compatibility_module.VisionDetector = _LazyTemplateVisionDetector
sys.modules["vision_detector"] = _compatibility_module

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
                "Square-triangle template vision initialization failed: %s",
                exc,
            )
        except Exception:
            pass
        raise SystemExit(1)

