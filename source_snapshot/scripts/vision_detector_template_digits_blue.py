#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""VisionDetector adapter for configurable-blue template recognition."""

import vision_detector_template_digits as _base_detector

from template_digit_recognizer_blue_square_triangle import (
    TemplateDigitRecognizer as _BlueTemplateDigitRecognizer,
)


class VisionDetector(_base_detector.VisionDetector):
    """Preserve the existing detector API while selecting a blue HSV range."""

    def __init__(
        self,
        *args,
        **kwargs
    ):
        target_hue_min = int(kwargs.pop("target_hue_min", 85))
        target_hue_max = int(kwargs.pop("target_hue_max", 145))
        target_saturation_min = int(kwargs.pop(
            "target_saturation_min", 55
        ))
        target_value_min = int(kwargs.pop("target_value_min", 45))

        class _ConfiguredBlueRecognizer(_BlueTemplateDigitRecognizer):
            def __init__(self, *recognizer_args, **recognizer_kwargs):
                recognizer_kwargs.update({
                    "target_hue_min": target_hue_min,
                    "target_hue_max": target_hue_max,
                    "target_saturation_min": target_saturation_min,
                    "target_value_min": target_value_min,
                })
                super().__init__(*recognizer_args, **recognizer_kwargs)

        # The base detector resolves this module-global class inside its
        # constructor.  Replace it only during construction, then restore it.
        original_recognizer = _base_detector.TemplateDigitRecognizer
        _base_detector.TemplateDigitRecognizer = _ConfiguredBlueRecognizer
        try:
            super().__init__(*args, **kwargs)
        finally:
            _base_detector.TemplateDigitRecognizer = original_recognizer

        self.target_hue_min = target_hue_min
        self.target_hue_max = target_hue_max
        self.target_saturation_min = target_saturation_min
        self.target_value_min = target_value_min


__all__ = ["VisionDetector"]

