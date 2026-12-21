#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""HSV-configurable blue target support for the training-free recognizer.

The digit extraction and template matching remain unchanged.  This class only
replaces the coloured-target mask and inherits the square-plus-triangle
135-90-135 shoulder/apex orientation rule.
"""

import cv2
import numpy as np

from template_digit_recognizer_square_triangle import (
    TemplateDigitRecognizer as _SquareTriangleTemplateDigitRecognizer,
)


class TemplateDigitRecognizer(_SquareTriangleTemplateDigitRecognizer):
    """Recognize template digits on a configurable blue target colour."""

    def __init__(
        self,
        *args,
        **kwargs
    ):
        self.target_hue_min = int(kwargs.pop("target_hue_min", 85))
        self.target_hue_max = int(kwargs.pop("target_hue_max", 145))
        target_saturation_min = kwargs.pop(
            "target_saturation_min", None
        )
        target_value_min = kwargs.pop("target_value_min", None)

        super().__init__(*args, **kwargs)

        self.target_hue_min = max(0, min(180, self.target_hue_min))
        self.target_hue_max = max(0, min(180, self.target_hue_max))
        if target_saturation_min is None:
            target_saturation_min = self.red_saturation_min
        if target_value_min is None:
            target_value_min = self.red_value_min
        self.target_saturation_min = max(
            0, min(255, int(target_saturation_min))
        )
        self.target_value_min = max(
            0, min(255, int(target_value_min))
        )

    def _red_mask(self, frame):
        """Return the selected blue HSV mask.

        The method name is retained because the original recognizer calls
        ``self._red_mask`` internally.  No red pixels are selected unless the
        configured hue interval itself includes red.
        """
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        saturation = self.target_saturation_min
        value = self.target_value_min

        if self.target_hue_min <= self.target_hue_max:
            mask = cv2.inRange(
                hsv,
                np.array(
                    [self.target_hue_min, saturation, value],
                    dtype=np.uint8,
                ),
                np.array(
                    [self.target_hue_max, 255, 255],
                    dtype=np.uint8,
                ),
            )
        else:
            # Also support a wrap-around interval for future red profiles.
            lower = cv2.inRange(
                hsv,
                np.array([0, saturation, value], dtype=np.uint8),
                np.array(
                    [self.target_hue_max, 255, 255],
                    dtype=np.uint8,
                ),
            )
            upper = cv2.inRange(
                hsv,
                np.array(
                    [self.target_hue_min, saturation, value],
                    dtype=np.uint8,
                ),
                np.array([180, 255, 255], dtype=np.uint8),
            )
            mask = cv2.bitwise_or(lower, upper)

        # Match the original distant-target behaviour: reconnect one-pixel
        # gaps without opening away thin 2..4 pixel target fragments.
        return cv2.morphologyEx(
            mask,
            cv2.MORPH_CLOSE,
            np.ones((3, 3), dtype=np.uint8),
            iterations=1,
        )

