#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Use square/triangle orientation in the existing template detector.

The original detector is reused unchanged.  Replacing its recognizer class at
module scope makes its normal constructor instantiate the new orientation
implementation while preserving its public VisionDetector API.
"""

import vision_detector_template_digits as _base_detector

from template_digit_recognizer_square_triangle import TemplateDigitRecognizer


_base_detector.TemplateDigitRecognizer = TemplateDigitRecognizer
VisionDetector = _base_detector.VisionDetector


__all__ = ["VisionDetector"]

