#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Square-plus-triangle orientation for the training-free recognizer.

This module preserves every operation in the existing
``template_digit_recognizer.py`` and overrides only its pentagon-orientation
rule.  The target is a 1 m x 1 m square joined to an isosceles right triangle
whose 1 m hypotenuse is the shared edge.

The ideal contour angles are 90, 90, 135, 90 and 135 degrees.  Consequently
the old minimum-angle rule is ambiguous.  Here the positive vertex is the
roughly 90-degree triangle apex whose two contour neighbours are the roughly
135-degree shoulder vertices.
"""

import math

import numpy as np

from template_digit_recognizer import (
    TemplateDigitRecognizer as _BaseTemplateDigitRecognizer,
    interior_angle_degrees,
)


class TemplateDigitRecognizer(_BaseTemplateDigitRecognizer):
    """Training-free recognizer with shoulder/apex orientation selection."""

    @staticmethod
    def _safe_log_ratio(value_a, value_b):
        value_a = max(float(value_a), 1.0e-6)
        value_b = max(float(value_b), 1.0e-6)
        return abs(math.log(value_a / value_b))

    @classmethod
    def _apex_candidate_score(cls, polygon, angles, panel_center, index):
        """Return a geometry error; the smallest value is the apex."""
        previous = (index - 1) % 5
        following = (index + 1) % 5
        remaining = [
            item for item in range(5)
            if item not in (previous, index, following)
        ]

        # True local signature: shoulder(135) - apex(90) - shoulder(135).
        apex_error = abs(float(angles[index]) - 90.0) / 45.0
        shoulder_error = (
            abs(float(angles[previous]) - 135.0)
            + abs(float(angles[following]) - 135.0)
        ) / (2.0 * 45.0)

        # The remaining two vertices are the lower square corners (90, 90).
        lower_corner_error = sum(
            abs(float(angles[item]) - 90.0) for item in remaining
        ) / (2.0 * 45.0)

        previous_leg = np.linalg.norm(
            polygon[index] - polygon[previous]
        )
        following_leg = np.linalg.norm(
            polygon[index] - polygon[following]
        )
        leg_symmetry_error = cls._safe_log_ratio(
            previous_leg, following_leg
        )

        shoulder_span = np.linalg.norm(
            polygon[previous] - polygon[following]
        )
        mean_leg = (float(previous_leg) + float(following_leg)) * 0.5
        triangle_ratio_error = cls._safe_log_ratio(
            mean_leg / max(float(shoulder_span), 1.0e-6),
            1.0 / math.sqrt(2.0),
        )

        # The apex should also protrude farther from the inner white panel
        # centre than the shoulder vertices.  Keep this cue low-weight because
        # the panel may not be perfectly centred on a fabric target.
        distances = np.linalg.norm(polygon - panel_center, axis=1)
        maximum_distance = max(float(np.max(distances)), 1.0e-6)
        radial_bonus = float(distances[index]) / maximum_distance

        return (
            1.00 * apex_error
            + 1.50 * shoulder_error
            + 0.35 * lower_corner_error
            + 0.35 * leg_symmetry_error
            + 0.20 * triangle_ratio_error
            - 0.15 * radial_bonus
        )

    @classmethod
    def _minimum_angle_orientation(cls, red_contour, panel_center):
        """Compatibility override using shoulder/apex geometry, not min angle.

        The method name is retained because the original base recognizer calls
        it internally.  Its implementation no longer selects a minimum angle.
        """
        polygon, method = cls._fit_pentagon(red_contour)
        panel_center = np.asarray(panel_center, dtype=np.float32).reshape(2)

        if polygon is None:
            # Preserve the old deterministic diagnostic fallback.  ``angle``
            # remains None, so the base recognizer rejects this target instead
            # of trusting an orientation unsupported by five vertices.
            contour_points = red_contour.reshape(-1, 2).astype(np.float32)
            distances = np.linalg.norm(
                contour_points - panel_center, axis=1
            )
            vertex = contour_points[int(np.argmax(distances))]
            return {
                "vertex": vertex,
                "polygon": None,
                "angle": None,
                "method": "farthest-fallback",
                "geometry_score": None,
                "shoulder_indices": None,
            }

        polygon = np.asarray(polygon, dtype=np.float32).reshape(5, 2)
        angles = np.asarray([
            interior_angle_degrees(
                polygon[(index - 1) % 5],
                polygon[index],
                polygon[(index + 1) % 5],
            )
            for index in range(5)
        ], dtype=np.float32)

        scores = [
            cls._apex_candidate_score(
                polygon, angles, panel_center, index
            )
            for index in range(5)
        ]
        apex_index = int(np.argmin(np.asarray(scores, dtype=np.float32)))
        previous = (apex_index - 1) % 5
        following = (apex_index + 1) % 5

        # Wide limits tolerate pixel quantisation, cloth folds and moderate
        # perspective, while still rejecting a contour with no 135-90-135
        # shoulder/apex structure.
        geometry_valid = (
            45.0 <= float(angles[apex_index]) <= 135.0
            and float(angles[previous]) >= 95.0
            and float(angles[following]) >= 95.0
        )

        return {
            "vertex": polygon[apex_index],
            "polygon": polygon,
            # The base recognizer treats None as an invalid orientation.
            "angle": (
                float(angles[apex_index]) if geometry_valid else None
            ),
            "method": "%s-shoulder-apex%s" % (
                method,
                "" if geometry_valid else "-invalid",
            ),
            "geometry_score": float(scores[apex_index]),
            "shoulder_indices": (int(previous), int(following)),
        }

