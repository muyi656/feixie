#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""VisionDetector-compatible wrapper for the training-free recognizer."""

import math
import os

import cv2

from template_digit_recognizer import TemplateDigitRecognizer


class VisionDetector:
    """Drop-in replacement for the RKNN VisionDetector implementations."""

    def __init__(
        self,
        model_path=None,
        conf=0.40,
        nms=0.45,
        input_size=640,
        preprocess_mode="letterbox",
        class_names=None,
        pentagon_min_area_pixels=1000.0,
        pentagon_epsilon=0.02,
        pentagon_kernel=5,
        pentagon_max_candidates=8,
        target_lock_distance_px=450.0,
        target_lock_lost_frames=5,
        template_dir=None,
        template_min_red_area_pixels=40.0,
        template_min_panel_side_pixels=15.0,
        template_panel_size=192,
        template_min_match_score=0.48,
        template_min_match_margin=0.018,
        template_red_saturation_min=55,
        template_red_value_min=50,
        template_white_saturation_max=125,
        template_white_value_min=145,
        template_small_target_side_pixels=45.0,
        template_small_white_saturation_max=145,
        template_small_white_value_min=115,
        white_adaptive_value_ratio=0.55,
        white_adaptive_value_floor=35,
        multi_target_min_confidence=0.50,
    ):
        # Preserve the constructor accepted by vision_node.py. These learned-
        # model and strict-pentagon parameters are intentionally unused.
        _ = (
            model_path,
            conf,
            nms,
            input_size,
            preprocess_mode,
            class_names,
            pentagon_min_area_pixels,
            pentagon_epsilon,
            pentagon_kernel,
            pentagon_max_candidates,
        )
        if template_dir is None:
            template_dir = os.path.join(
                os.path.dirname(os.path.abspath(__file__)), "digit_templates"
            )
        self.recognizer = TemplateDigitRecognizer(
            template_dir=template_dir,
            min_red_area_pixels=template_min_red_area_pixels,
            min_panel_side_pixels=template_min_panel_side_pixels,
            panel_size=template_panel_size,
            min_match_score=template_min_match_score,
            min_match_margin=template_min_match_margin,
            red_saturation_min=template_red_saturation_min,
            red_value_min=template_red_value_min,
            white_saturation_max=template_white_saturation_max,
            white_value_min=template_white_value_min,
            small_target_side_pixels=template_small_target_side_pixels,
            small_white_saturation_max=template_small_white_saturation_max,
            small_white_value_min=template_small_white_value_min,
            white_adaptive_value_ratio=white_adaptive_value_ratio,
            white_adaptive_value_floor=white_adaptive_value_floor,
        )
        self.target_lock_distance_px = max(1.0, float(target_lock_distance_px))
        self.target_lock_lost_frames = max(0, int(target_lock_lost_frames))
        self.multi_target_min_confidence = float(
            multi_target_min_confidence
        )
        self.locked_center = None
        self.lock_lost_count = 0

    @staticmethod
    def empty_output(frame):
        return {
            "found": False,
            "dx": 0.0,
            "dy": 0.0,
            "number": -1,
            "confidence": 0.0,
            "bbox": None,
            "image": frame,
            "move": False,
            "observations": [],
        }

    @staticmethod
    def _distance(first, second):
        return math.hypot(
            float(first[0]) - float(second[0]),
            float(first[1]) - float(second[1]),
        )

    def _select_target(self, targets):
        recognized = [target for target in targets if target["recognized"]]
        if self.locked_center is not None:
            nearby = [
                target for target in recognized
                if self._distance(target["center"], self.locked_center)
                <= self.target_lock_distance_px
            ]
            if nearby:
                self.lock_lost_count = 0
                return min(
                    nearby,
                    key=lambda item: self._distance(
                        item["center"], self.locked_center
                    ),
                )
            self.lock_lost_count += 1
            if self.lock_lost_count <= self.target_lock_lost_frames:
                return None
            self.locked_center = None
            self.lock_lost_count = 0

        if not recognized:
            return None
        return max(
            recognized,
            key=lambda item: (
                float(item["confidence"]),
                float(item["panel_short_side"]),
                float(item["red_area"]),
            ),
        )

    def detect(self, frame):
        output = self.empty_output(frame)
        if frame is None or frame.size == 0:
            return output

        targets = self.recognizer.detect_targets(frame)
        qualified = [
            target for target in targets
            if target["recognized"]
            and float(target["confidence"])
            > self.multi_target_min_confidence
        ]
        selected = self._select_target(qualified)
        debug_frame = self.recognizer.draw(frame.copy(), targets, selected)
        image_h, image_w = frame.shape[:2]
        observations = []
        for target in qualified:
            center_x, center_y = target["center"]
            x, y, width, height = target["bbox"]
            observations.append({
                "dx": float(center_x - image_w * 0.5),
                "dy": float(center_y - image_h * 0.5),
                "number": int(target["number"]),
                "confidence": float(target["confidence"]),
                "bbox": (x, y, x + width, y + height),
                "move": True,
                "center": (float(center_x), float(center_y)),
            })
        observations.sort(
            key=lambda item:item["confidence"],reverse=True
        )
        output["observations"] = observations
        if selected is None:
            output["image"] = debug_frame
            return output

        center_x, center_y = selected["center"]
        dx = float(center_x - image_w * 0.5)
        dy = float(center_y - image_h * 0.5)
        self.locked_center = selected["center"]
        self.lock_lost_count = 0

        image_center = (
            int(round(image_w * 0.5)),
            int(round(image_h * 0.5)),
        )
        target_center = (int(round(center_x)), int(round(center_y)))
        cv2.circle(debug_frame, image_center, 6, (255, 0, 255), -1)
        cv2.line(debug_frame, image_center, target_center, (0, 255, 255), 2)
        cv2.putText(
            debug_frame,
            "selected=%02d conf=%.2f dx=%.1f dy=%.1f" % (
                int(selected["number"]),
                float(selected["confidence"]),
                dx,
                dy,
            ),
            (20, 40),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.75,
            (0, 255, 255),
            2,
        )

        x, y, width, height = selected["bbox"]
        output.update({
            "found": True,
            "dx": dx,
            "dy": dy,
            "number": int(selected["number"]),
            "confidence": float(selected["confidence"]),
            "bbox": (x, y, x + width, y + height),
            "image": debug_frame,
            "move": True,
            "observations": observations,
        })
        return output

    def reset_mission(self):
        self.locked_center = None
        self.lock_lost_count = 0

    def close(self):
        pass

    def __del__(self):
        pass
