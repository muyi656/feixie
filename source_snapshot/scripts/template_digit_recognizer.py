#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Training-free two-digit target recognition for the CUADC ground target.

The recognizer uses only OpenCV operations:

1. Locate saturated red/magenta target cloth.
2. Locate the bright number panel inside each red region.
3. Rectify that panel with a homography.
4. Fit a stable five-vertex polygon to the red contour, find its smallest
   interior angle and rotate that vertex to the positive/up direction.
5. Split the panel into tens/ones and compare both glyphs with 0..9
   templates using IoU, symmetric chamfer distance and projections.

It deliberately does not require the real cloth contour to contain exactly
five vertices.  Low-resolution fabric folds make that condition unreliable.
"""

import argparse
import glob
import math
import os

import cv2
import numpy as np


def clamp(value, lower, upper):
    return max(lower, min(upper, value))


def order_quad(points):
    """Return four points as top-left, top-right, bottom-right, bottom-left."""
    points = np.asarray(points, dtype=np.float32).reshape(4, 2)
    result = np.zeros((4, 2), dtype=np.float32)
    sums = points.sum(axis=1)
    differences = np.diff(points, axis=1).reshape(-1)
    result[0] = points[np.argmin(sums)]
    result[2] = points[np.argmax(sums)]
    result[1] = points[np.argmin(differences)]
    result[3] = points[np.argmax(differences)]
    return result


def quad_side_lengths(quad):
    quad = order_quad(quad)
    top = np.linalg.norm(quad[1] - quad[0])
    right = np.linalg.norm(quad[2] - quad[1])
    bottom = np.linalg.norm(quad[2] - quad[3])
    left = np.linalg.norm(quad[3] - quad[0])
    return float((top + bottom) * 0.5), float((left + right) * 0.5)


def interior_angle_degrees(previous, current, following):
    """Return the unsigned interior angle at ``current`` in degrees."""
    first = np.asarray(previous, dtype=np.float32) - current
    second = np.asarray(following, dtype=np.float32) - current
    denominator = float(np.linalg.norm(first) * np.linalg.norm(second))
    if denominator <= 1.0e-6:
        return 180.0
    cosine = clamp(float(np.dot(first, second)) / denominator, -1.0, 1.0)
    return math.degrees(math.acos(cosine))


def reduce_convex_polygon(points, target_vertices=5):
    """Simplify a convex hull by repeatedly removing its weakest corner."""
    polygon = [np.asarray(point, dtype=np.float32) for point in points]
    while len(polygon) > target_vertices:
        triangle_areas = []
        for index, current in enumerate(polygon):
            previous = polygon[(index - 1) % len(polygon)]
            following = polygon[(index + 1) % len(polygon)]
            first = current - previous
            second = following - current
            twice_area = abs(float(first[0] * second[1] - first[1] * second[0]))
            triangle_areas.append(twice_area)
        del polygon[int(np.argmin(triangle_areas))]
    if len(polygon) != target_vertices:
        return None
    return np.asarray(polygon, dtype=np.float32)


def largest_component(mask, minimum_area=2):
    """Keep meaningful foreground components without assuming one contour."""
    count, labels, stats, _centroids = cv2.connectedComponentsWithStats(
        mask, connectivity=8
    )
    if count <= 1:
        return mask

    areas = stats[1:, cv2.CC_STAT_AREA]
    largest = int(areas.max()) if areas.size else 0
    # Compression can split a thin glyph. Keep secondary pieces when they are
    # non-trivial compared with the largest one.
    keep_floor = max(int(minimum_area), int(round(largest * 0.08)))
    result = np.zeros_like(mask)
    for label in range(1, count):
        if int(stats[label, cv2.CC_STAT_AREA]) >= keep_floor:
            result[labels == label] = 255
    return result


def normalize_glyph(mask, width=64, height=96, margin=7):
    """Tight-crop and centre a binary foreground glyph on a fixed canvas."""
    mask = np.asarray(mask, dtype=np.uint8)
    points = cv2.findNonZero(mask)
    if points is None:
        return None
    x, y, glyph_w, glyph_h = cv2.boundingRect(points)
    if glyph_w < 1 or glyph_h < 2:
        return None
    glyph = mask[y:y + glyph_h, x:x + glyph_w]
    available_w = max(1, width - 2 * margin)
    available_h = max(1, height - 2 * margin)
    scale = min(float(available_w) / glyph_w, float(available_h) / glyph_h)
    resized_w = max(1, int(round(glyph_w * scale)))
    resized_h = max(1, int(round(glyph_h * scale)))
    resized = cv2.resize(
        glyph, (resized_w, resized_h), interpolation=cv2.INTER_NEAREST
    )
    canvas = np.zeros((height, width), dtype=np.uint8)
    left = (width - resized_w) // 2
    top = (height - resized_h) // 2
    canvas[top:top + resized_h, left:left + resized_w] = resized
    return canvas


class TemplateDigitRecognizer:
    """Find and recognize two-digit targets without a learned model."""

    def __init__(
        self,
        template_dir=None,
        min_red_area_pixels=40.0,
        max_red_area_ratio=0.20,
        min_panel_side_pixels=15.0,
        panel_size=192,
        min_match_score=0.48,
        min_match_margin=0.018,
        red_saturation_min=55,
        red_value_min=50,
        white_saturation_max=125,
        white_value_min=145,
        small_target_side_pixels=45.0,
        small_white_saturation_max=145,
        small_white_value_min=115,
        white_adaptive_value_ratio=0.55,
        white_adaptive_value_floor=35,
    ):
        if template_dir is None:
            template_dir = os.path.join(
                os.path.dirname(os.path.abspath(__file__)), "digit_templates"
            )
        self.template_dir = os.path.abspath(template_dir)
        self.min_red_area_pixels = max(1.0, float(min_red_area_pixels))
        self.max_red_area_ratio = clamp(float(max_red_area_ratio), 0.01, 1.0)
        self.min_panel_side_pixels = max(4.0, float(min_panel_side_pixels))
        self.panel_size = max(96, int(panel_size))
        self.min_match_score = clamp(float(min_match_score), 0.0, 1.0)
        self.min_match_margin = max(0.0, float(min_match_margin))
        self.red_saturation_min = int(clamp(red_saturation_min, 0, 255))
        self.red_value_min = int(clamp(red_value_min, 0, 255))
        self.white_saturation_max = int(clamp(white_saturation_max, 0, 255))
        self.white_value_min = int(clamp(white_value_min, 0, 255))
        self.small_target_side_pixels = max(
            5.0, float(small_target_side_pixels)
        )
        self.small_white_saturation_max = int(clamp(
            small_white_saturation_max, 0, 255
        ))
        self.small_white_value_min = int(clamp(
            small_white_value_min, 0, 255
        ))
        # Treat the configured white V threshold as a bright-scene ceiling.
        # A local threshold derived from the coloured target keeps the white
        # panel detectable when the same scene moves into cloud or shadow.
        self.white_adaptive_value_ratio = clamp(
            float(white_adaptive_value_ratio), 0.0, 1.0
        )
        self.white_adaptive_value_floor = int(clamp(
            white_adaptive_value_floor, 0, 255
        ))

        self.canvas_width = 64
        self.canvas_height = 96
        self.templates = self._load_templates()
        self.template_features = {
            digit: [self._features(item) for item in variants]
            for digit, variants in self.templates.items()
        }

    def _load_templates(self):
        templates = {}
        missing = []
        for digit in range(10):
            primary_path = os.path.join(self.template_dir, "%d.png" % digit)
            paths = [primary_path]
            # Extra field-font samples use names such as 5_field_20261016.png.
            # They supplement the original template instead of replacing it,
            # so the recognizer continues to support both printed font styles.
            paths.extend(sorted(glob.glob(os.path.join(
                self.template_dir, "%d_*.png" % digit
            ))))
            variants = []
            variant_hashes = set()
            for path in paths:
                image = cv2.imread(path, cv2.IMREAD_GRAYSCALE)
                if image is None:
                    missing.append(path)
                    continue
                _threshold, foreground = cv2.threshold(
                    image, 0, 255, cv2.THRESH_BINARY_INV | cv2.THRESH_OTSU
                )
                base = normalize_glyph(
                    foreground, self.canvas_width, self.canvas_height
                )
                if base is None:
                    missing.append(path)
                    continue
                for variant in self._make_template_variants(base):
                    digest = variant.tobytes()
                    if digest in variant_hashes:
                        continue
                    variant_hashes.add(digest)
                    variants.append(variant)
            if variants:
                templates[digit] = variants
        if missing:
            raise FileNotFoundError(
                "digit template files are missing or empty: %s"
                % ", ".join(missing)
            )
        return templates

    def _make_template_variants(self, base):
        variants = []
        kernel = np.ones((3, 3), dtype=np.uint8)
        variants.extend([
            base,
            cv2.erode(base, kernel, iterations=1),
            cv2.dilate(base, kernel, iterations=1),
        ])

        # The printed competition digits are substantially narrower than the
        # original template font, especially 0/6/8/9.  Add deterministic
        # horizontal-scale variants so this remains template matching (no
        # training or learned weights) while tolerating both font families.
        points = cv2.findNonZero(base)
        if points is not None:
            x, y, glyph_w, glyph_h = cv2.boundingRect(points)
            glyph = base[y:y + glyph_h, x:x + glyph_w]
            for width_scale in (0.55, 0.70, 0.85, 1.15):
                scaled_w = max(1, int(round(glyph_w * width_scale)))
                scaled = cv2.resize(
                    glyph,
                    (scaled_w, glyph_h),
                    interpolation=cv2.INTER_NEAREST,
                )
                canvas = np.zeros_like(base)
                left = (canvas.shape[1] - scaled_w) // 2
                top = (canvas.shape[0] - glyph_h) // 2
                if left >= 0 and left + scaled_w <= canvas.shape[1]:
                    canvas[
                        top:top + glyph_h,
                        left:left + scaled_w,
                    ] = scaled
                    variants.append(canvas)

        # Simulate the aliasing seen when a 16..32 px airborne digit is later
        # enlarged for matching. This is template generation, not training.
        for small_height in (16, 20, 24, 28, 32):
            small_width = max(
                8,
                int(round(self.canvas_width * small_height / self.canvas_height)),
            )
            small = cv2.resize(
                base, (small_width, small_height), interpolation=cv2.INTER_AREA
            )
            restored = cv2.resize(
                small,
                (self.canvas_width, self.canvas_height),
                interpolation=cv2.INTER_LINEAR,
            )
            _threshold, restored = cv2.threshold(
                restored, 96, 255, cv2.THRESH_BINARY
            )
            variants.append(restored)

        unique = []
        hashes = set()
        for variant in variants:
            normalized = normalize_glyph(
                variant, self.canvas_width, self.canvas_height
            )
            if normalized is None:
                continue
            digest = normalized.tobytes()
            if digest not in hashes:
                hashes.add(digest)
                unique.append(normalized)
        return unique

    @staticmethod
    def _hole_descriptors(mask):
        """Describe enclosed glyph holes by normalised centre and area."""
        contours, hierarchy = cv2.findContours(
            mask, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_SIMPLE
        )
        if hierarchy is None:
            return []
        height, width = mask.shape[:2]
        image_area = max(float(height * width), 1.0)
        minimum_hole_area = max(6.0, image_area * 0.0015)
        holes = []
        for index, contour in enumerate(contours):
            if hierarchy[0][index][3] < 0:
                continue
            area = float(cv2.contourArea(contour))
            if area < minimum_hole_area:
                continue
            moments = cv2.moments(contour)
            if abs(moments["m00"]) <= 1.0e-6:
                continue
            holes.append((
                float(moments["m10"] / moments["m00"]) / width,
                float(moments["m01"] / moments["m00"]) / height,
                area / image_area,
            ))
        return sorted(holes, key=lambda item: item[1])

    @staticmethod
    def _features(mask):
        mask = np.asarray(mask, dtype=np.uint8)
        edge = cv2.morphologyEx(
            mask, cv2.MORPH_GRADIENT, np.ones((3, 3), dtype=np.uint8)
        )
        inverse_edge = cv2.bitwise_not(edge)
        distance = cv2.distanceTransform(inverse_edge, cv2.DIST_L2, 3)
        horizontal = mask.astype(np.float32).sum(axis=1)
        vertical = mask.astype(np.float32).sum(axis=0)
        return {
            "mask": mask,
            "edge": edge,
            "distance": distance,
            "horizontal": horizontal,
            "vertical": vertical,
            "holes": TemplateDigitRecognizer._hole_descriptors(mask),
        }

    @staticmethod
    def _correlation(first, second):
        first = np.asarray(first, dtype=np.float32)
        second = np.asarray(second, dtype=np.float32)
        first = first - float(first.mean())
        second = second - float(second.mean())
        denominator = float(np.linalg.norm(first) * np.linalg.norm(second))
        if denominator <= 1.0e-6:
            return 0.0
        return clamp(float(np.dot(first, second) / denominator), -1.0, 1.0)

    def _feature_score(self, query, template):
        query_foreground = query["mask"] > 0
        template_foreground = template["mask"] > 0
        union = int(np.count_nonzero(query_foreground | template_foreground))
        intersection = int(np.count_nonzero(query_foreground & template_foreground))
        iou = float(intersection) / union if union else 0.0

        query_edge = query["edge"] > 0
        template_edge = template["edge"] > 0
        if not np.any(query_edge) or not np.any(template_edge):
            return 0.0
        forward = float(template["distance"][query_edge].mean())
        backward = float(query["distance"][template_edge].mean())
        chamfer = 0.5 * (forward + backward)
        chamfer_score = math.exp(-chamfer / 2.8)

        projection = 0.5 * (
            self._correlation(query["horizontal"], template["horizontal"])
            + self._correlation(query["vertical"], template["vertical"])
        )
        projection = 0.5 * (projection + 1.0)
        shape_score = clamp(
            0.55 * chamfer_score + 0.35 * iou + 0.10 * projection,
            0.0,
            1.0,
        )

        # Hole count and vertical placement reliably separate otherwise
        # similar narrow glyphs: 6 has one lower hole, 9 one upper hole, 0 one
        # central hole and 8 two holes.  Only apply the extra term when the
        # query still contains a closed hole; distant compression can open a
        # loop, in which case the original shape score remains authoritative.
        query_holes = query["holes"]
        template_holes = template["holes"]
        if not query_holes:
            return shape_score
        if len(query_holes) != len(template_holes):
            topology_score = 0.05 ** abs(
                len(query_holes) - len(template_holes)
            )
        else:
            descriptor_distance = 0.0
            for query_hole, template_hole in zip(
                query_holes, template_holes
            ):
                descriptor_distance += (
                    abs(query_hole[0] - template_hole[0])
                    + 3.0 * abs(query_hole[1] - template_hole[1])
                    + 2.0 * abs(query_hole[2] - template_hole[2])
                )
            descriptor_distance /= max(len(query_holes), 1)
            topology_score = math.exp(-3.0 * descriptor_distance)
        return clamp(
            0.80 * shape_score + 0.20 * topology_score,
            0.0,
            1.0,
        )

    def recognize_glyph(self, foreground):
        normalized = normalize_glyph(
            foreground, self.canvas_width, self.canvas_height
        )
        if normalized is None:
            return {
                "digit": -1,
                "score": 0.0,
                "margin": 0.0,
                "confidence": 0.0,
                "normalized": None,
                "scores": {},
            }
        query = self._features(normalized)
        scores = {}
        for digit, variants in self.template_features.items():
            scores[digit] = max(
                self._feature_score(query, variant) for variant in variants
            )
        ranked = sorted(scores.items(), key=lambda item: item[1], reverse=True)
        best_digit, best_score = ranked[0]
        second_score = ranked[1][1] if len(ranked) > 1 else 0.0
        margin = best_score - second_score
        confidence = clamp(0.65 * best_score + 2.5 * margin, 0.0, 1.0)
        accepted = (
            best_score >= self.min_match_score
            and margin >= self.min_match_margin
        )
        return {
            "digit": int(best_digit) if accepted else -1,
            "best_digit": int(best_digit),
            "score": float(best_score),
            "margin": float(margin),
            "confidence": float(confidence) if accepted else 0.0,
            "normalized": normalized,
            "scores": scores,
        }

    def _red_mask(self, frame):
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        lower_one = np.array(
            [0, self.red_saturation_min, self.red_value_min], dtype=np.uint8
        )
        upper_one = np.array([14, 255, 255], dtype=np.uint8)
        lower_two = np.array(
            [150, self.red_saturation_min, self.red_value_min], dtype=np.uint8
        )
        upper_two = np.array([180, 255, 255], dtype=np.uint8)
        mask = cv2.bitwise_or(
            cv2.inRange(hsv, lower_one, upper_one),
            cv2.inRange(hsv, lower_two, upper_two),
        )
        # Closing reconnects folds in the cloth. Opening is intentionally not
        # used because it deletes distant 2..4 px-wide target fragments.
        return cv2.morphologyEx(
            mask,
            cv2.MORPH_CLOSE,
            np.ones((3, 3), dtype=np.uint8),
            iterations=1,
        )

    def _white_panel(self, frame, red_contour):
        frame_h, frame_w = frame.shape[:2]
        x, y, width, height = cv2.boundingRect(red_contour)
        pad = max(2, int(round(max(width, height) * 0.05)))
        x1 = max(0, x - pad)
        y1 = max(0, y - pad)
        x2 = min(frame_w, x + width + pad)
        y2 = min(frame_h, y + height + pad)
        if x2 <= x1 or y2 <= y1:
            return None

        roi = frame[y1:y2, x1:x2]
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        small_target = min(width, height) < self.small_target_side_pixels
        if small_target:
            white_saturation_max = self.small_white_saturation_max
            white_value_min = self.small_white_value_min
        else:
            # Nearby/larger targets retain the original strict white mask.
            # This keeps shadows and the red/white border out of the panel
            # quad, so a clear target such as 02 is not recropped differently.
            white_saturation_max = self.white_saturation_max
            white_value_min = self.white_value_min
        shifted = red_contour.astype(np.int32).copy()
        shifted[:, 0, 0] -= x1
        shifted[:, 0, 1] -= y1
        inside = np.zeros(hsv.shape[:2], dtype=np.uint8)
        cv2.drawContours(inside, [shifted], -1, 255, thickness=-1)

        inside_values = hsv[:, :, 2][inside > 0]
        if inside_values.size:
            local_bright_value = float(np.percentile(inside_values, 90.0))
            adaptive_value_min = int(round(
                local_bright_value * self.white_adaptive_value_ratio
            ))
            adaptive_value_min = max(
                self.white_adaptive_value_floor,
                adaptive_value_min,
            )
            white_value_min = min(white_value_min, adaptive_value_min)

        white = cv2.inRange(
            hsv,
            np.array([0, 0, white_value_min], dtype=np.uint8),
            np.array([180, white_saturation_max, 255], dtype=np.uint8),
        )
        white = cv2.bitwise_and(white, inside)
        # A fixed 3x3 opening removes isolated noise, but it can also erase the
        # white panel of a distant target near the top of an oblique camera
        # image.  Preserve those small panels and only close one-pixel gaps;
        # keep the original opening for larger, nearby targets.
        if small_target:
            white = cv2.morphologyEx(
                white,
                cv2.MORPH_CLOSE,
                np.ones((2, 2), dtype=np.uint8),
                iterations=1,
            )
        else:
            white = cv2.morphologyEx(
                white,
                cv2.MORPH_OPEN,
                np.ones((3, 3), dtype=np.uint8),
                iterations=1,
            )

        contours, _hierarchy = cv2.findContours(
            white, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
        )
        red_area = max(float(cv2.contourArea(red_contour)), 1.0)
        red_center = np.asarray([x + width * 0.5, y + height * 0.5])
        # The competition target can use either one continuous white number
        # board or two separate, adjacent white digit cards.  Keep small card
        # contours here and pair them below instead of requiring every white
        # contour to cover at least four percent of the coloured target.
        components = []
        for contour in contours:
            area = float(cv2.contourArea(contour))
            if area < max(6.0, red_area * 0.010):
                continue
            perimeter = float(cv2.arcLength(contour, True))
            if perimeter <= 0.0:
                continue
            hull = cv2.convexHull(contour)
            approx = cv2.approxPolyDP(hull, 0.045 * perimeter, True)
            if len(approx) == 4 and cv2.isContourConvex(approx):
                local_quad = approx.reshape(4, 2).astype(np.float32)
            else:
                local_quad = cv2.boxPoints(cv2.minAreaRect(hull)).astype(
                    np.float32
                )
            quad = local_quad + np.asarray([x1, y1], dtype=np.float32)
            panel_w, panel_h = quad_side_lengths(quad)
            short_side = min(panel_w, panel_h)
            long_side = max(panel_w, panel_h)
            if short_side < 3.0 or long_side / short_side > 4.0:
                continue
            panel_center = quad.mean(axis=0)
            center_distance = float(np.linalg.norm(panel_center - red_center))
            area_ratio = area / red_area
            if area_ratio > 0.80:
                continue

            ordered = order_quad(quad)
            horizontal_axis = ordered[1] - ordered[0]
            vertical_axis = ordered[3] - ordered[0]
            if panel_w >= panel_h:
                long_axis = horizontal_axis
            else:
                long_axis = vertical_axis
            axis_norm = float(np.linalg.norm(long_axis))
            if axis_norm <= 1.0e-6:
                continue
            long_axis = long_axis / axis_norm

            components.append({
                "area": area,
                "area_ratio": area_ratio,
                "quad": ordered,
                "center": panel_center,
                "center_distance": center_distance,
                "panel_w": panel_w,
                "panel_h": panel_h,
                "short_side": short_side,
                "long_side": long_side,
                "long_axis": long_axis,
            })

        center_scale = max(float(max(width, height)), 1.0)
        single_candidates = []
        for component in components:
            short_side = component["short_side"]
            long_side = component["long_side"]
            area_ratio = component["area_ratio"]
            if (
                short_side < 5.0
                or long_side / short_side > 2.4
                or not 0.04 <= area_ratio <= 0.80
            ):
                continue
            score = (
                component["area"]
                * clamp(
                    1.0 - component["center_distance"] / center_scale,
                    0.2,
                    1.0,
                )
                * clamp(
                    1.0 - abs(math.log(max(
                        component["panel_w"] / component["panel_h"],
                        1.0e-3,
                    ))),
                    0.25,
                    1.0,
                )
            )
            single_candidates.append({
                "score": score,
                "quad": component["quad"],
                "short_side": short_side,
                "area": component["area"],
                "layout": "single",
            })

        paired_candidates = []
        for first_index, first in enumerate(components):
            for second in components[first_index + 1:]:
                area_balance = min(first["area"], second["area"]) / max(
                    first["area"], second["area"]
                )
                long_balance = min(
                    first["long_side"], second["long_side"]
                ) / max(first["long_side"], second["long_side"])
                short_balance = min(
                    first["short_side"], second["short_side"]
                ) / max(first["short_side"], second["short_side"])
                if (
                    area_balance < 0.18
                    or long_balance < 0.50
                    or short_balance < 0.30
                ):
                    continue

                parallel = abs(float(np.dot(
                    first["long_axis"], second["long_axis"]
                )))
                if parallel < 0.75:
                    continue

                centre_delta = second["center"] - first["center"]
                centre_distance = float(np.linalg.norm(centre_delta))
                if centre_distance <= 1.0e-6:
                    continue
                centre_direction = centre_delta / centre_distance
                # The two digit cards must sit beside one another, not form a
                # stack along their long axes.  Absolute dot products make the
                # check independent of card/target rotation in the image.
                along_long_axis = max(
                    abs(float(np.dot(
                        centre_direction, first["long_axis"]
                    ))),
                    abs(float(np.dot(
                        centre_direction, second["long_axis"]
                    ))),
                )
                if along_long_axis > 0.65:
                    continue

                mean_short_side = 0.5 * (
                    first["short_side"] + second["short_side"]
                )
                mean_long_side = 0.5 * (
                    first["long_side"] + second["long_side"]
                )
                if not (
                    mean_short_side * 0.35
                    <= centre_distance
                    <= mean_long_side * 1.65
                ):
                    continue

                combined_points = np.vstack((
                    first["quad"], second["quad"]
                )).astype(np.float32)
                combined_quad = cv2.boxPoints(
                    cv2.minAreaRect(combined_points)
                ).astype(np.float32)
                combined_quad = order_quad(combined_quad)
                combined_w, combined_h = quad_side_lengths(combined_quad)
                combined_short = min(combined_w, combined_h)
                combined_long = max(combined_w, combined_h)
                if (
                    combined_short < 5.0
                    or combined_long / combined_short > 2.8
                ):
                    continue

                combined_box_area = max(combined_w * combined_h, 1.0)
                combined_area_ratio = combined_box_area / red_area
                white_fill = (
                    first["area"] + second["area"]
                ) / combined_box_area
                if (
                    not 0.04 <= combined_area_ratio <= 0.80
                    or not 0.22 <= white_fill <= 1.25
                ):
                    continue

                combined_center = combined_quad.mean(axis=0)
                combined_center_distance = float(np.linalg.norm(
                    combined_center - red_center
                ))
                score = (
                    combined_box_area
                    * clamp(
                        1.0 - combined_center_distance / center_scale,
                        0.2,
                        1.0,
                    )
                    * (0.60 + 0.40 * parallel)
                    * (0.55 + 0.45 * area_balance)
                    * clamp(white_fill, 0.35, 1.0)
                )
                # White segmentation follows the bright pixels rather than
                # the physical card edge.  A black digit close to an outside
                # edge can therefore shrink the contour and be cropped.  Add
                # symmetric context around the paired cards before warping.
                expanded_quad = combined_center + 1.30 * (
                    combined_quad - combined_center
                )
                paired_candidates.append({
                    "score": score,
                    "quad": expanded_quad,
                    "short_side": combined_short * 1.30,
                    "area": first["area"] + second["area"],
                    "layout": "paired",
                })

        # A valid pair is a stronger structural match for the current two-card
        # competition target than any one of its cards considered alone.  If
        # no pair exists, retain compatibility with a continuous white board.
        candidates = paired_candidates or single_candidates
        if not candidates:
            return None
        selected = max(candidates, key=lambda item: item["score"])
        return {
            "quad": order_quad(selected["quad"]),
            "short_side": float(selected["short_side"]),
            "area": float(selected["area"]),
            "layout": selected["layout"],
        }

    @staticmethod
    def _fit_pentagon(red_contour):
        """Fit five stable vertices without requiring a raw 5-point contour."""
        hull = cv2.convexHull(red_contour).reshape(-1, 2).astype(np.float32)
        if len(hull) < 5:
            return None, "unavailable"

        hull_contour = hull.reshape(-1, 1, 2)
        perimeter = float(cv2.arcLength(hull_contour, True))
        candidates = []
        if perimeter > 1.0e-6:
            # A sweep is more stable than one fixed epsilon for folded cloth
            # observed at very different pixel sizes.
            for ratio in np.linspace(0.004, 0.100, 97):
                approx = cv2.approxPolyDP(
                    hull_contour, float(ratio) * perimeter, True
                ).reshape(-1, 2)
                if len(approx) == 5:
                    area = abs(float(cv2.contourArea(approx.reshape(-1, 1, 2))))
                    candidates.append((area, approx.astype(np.float32)))

        if candidates:
            # Keep the five-corner approximation retaining the most hull area.
            _area, polygon = max(candidates, key=lambda item: item[0])
            return polygon, "approx"

        polygon = reduce_convex_polygon(hull, target_vertices=5)
        return polygon, "reduced" if polygon is not None else "unavailable"

    @classmethod
    def _minimum_angle_orientation(cls, red_contour, panel_center):
        polygon, method = cls._fit_pentagon(red_contour)
        if polygon is None:
            # Extremely small contours may contain fewer than five distinct
            # hull vertices.  Preserve a deterministic low-resolution fallback.
            contour_points = red_contour.reshape(-1, 2).astype(np.float32)
            distances = np.linalg.norm(contour_points - panel_center, axis=1)
            vertex = contour_points[int(np.argmax(distances))]
            return {
                "vertex": vertex,
                "polygon": None,
                "angle": None,
                "method": "farthest-fallback",
            }

        angles = [
            interior_angle_degrees(
                polygon[(index - 1) % 5],
                polygon[index],
                polygon[(index + 1) % 5],
            )
            for index in range(5)
        ]
        # Perspective, cloth folds and a one-pixel contour change can make a
        # side corner appear a few degrees sharper than the real pentagon tip.
        # Treat vertices close to the measured minimum as equivalent, then use
        # the one protruding farthest from the white panel centre.  A genuinely
        # unique sharp tip still wins by itself, while cases such as 02 no
        # longer flip by 180 degrees between otherwise identical runs.
        minimum_angle = min(angles)
        near_minimum = [
            index for index, angle in enumerate(angles)
            if angle <= minimum_angle + 10.0
        ]
        minimum_index = max(
            near_minimum,
            key=lambda index: float(np.linalg.norm(
                polygon[index] - panel_center
            )),
        )
        return {
            "vertex": polygon[minimum_index],
            "polygon": polygon,
            "angle": float(angles[minimum_index]),
            "method": method,
        }

    @staticmethod
    def _rotate_point(point, size, quarter_turns):
        x, y = map(float, point)
        last = float(size - 1)
        quarter_turns %= 4
        if quarter_turns == 0:
            return x, y
        if quarter_turns == 1:
            return y, last - x
        if quarter_turns == 2:
            return last - x, last - y
        return last - y, x

    def _rectify_panel(self, frame, red_contour, panel_quad):
        size = self.panel_size
        source = order_quad(panel_quad)
        destination = np.asarray(
            [[0, 0], [size - 1, 0], [size - 1, size - 1], [0, size - 1]],
            dtype=np.float32,
        )
        matrix = cv2.getPerspectiveTransform(source, destination)
        panel = cv2.warpPerspective(
            frame,
            matrix,
            (size, size),
            flags=cv2.INTER_CUBIC,
            borderMode=cv2.BORDER_REPLICATE,
        )

        panel_center = np.asarray(panel_quad, dtype=np.float32).mean(axis=0)
        orientation = self._minimum_angle_orientation(red_contour, panel_center)
        positive_vertex = orientation["vertex"]
        vertex_warped = cv2.perspectiveTransform(
            positive_vertex.reshape(1, 1, 2), matrix
        ).reshape(2)

        centre = (size - 1) * 0.5
        best_turn = 0
        best_score = -float("inf")
        for turns in range(4):
            vertex_x, vertex_y = self._rotate_point(vertex_warped, size, turns)
            score = (centre - vertex_y) - 0.35 * abs(vertex_x - centre)
            if score > best_score:
                best_score = score
                best_turn = turns
        if best_turn:
            panel = np.ascontiguousarray(np.rot90(panel, best_turn))
        return panel, best_turn, orientation

    def _digit_masks(self, panel, panel_layout="single"):
        size = panel.shape[0]
        margin_x = max(3, int(round(size * 0.055)))
        margin_top = max(3, int(round(size * 0.055)))
        margin_bottom = max(3, int(round(size * 0.055)))
        inner = panel[
            margin_top:size - margin_bottom,
            margin_x:size - margin_x,
        ]
        if inner.size == 0:
            return None

        gray = cv2.cvtColor(inner, cv2.COLOR_BGR2GRAY)
        gray = cv2.GaussianBlur(gray, (3, 3), 0)
        middle = gray.shape[1] // 2
        halves = [gray[:, :middle], gray[:, middle:]]
        results = []
        for half in halves:
            side_margin = max(1, int(round(half.shape[1] * 0.05)))
            work = half[:, side_margin:half.shape[1] - side_margin]
            if work.size == 0:
                return None
            _threshold, foreground = cv2.threshold(
                work, 0, 255, cv2.THRESH_BINARY_INV | cv2.THRESH_OTSU
            )
            # Clear a narrow border left by the panel edge or shadow.
            border = max(1, int(round(min(work.shape[:2]) * 0.025)))
            foreground[:border, :] = 0
            foreground[-border:, :] = 0
            foreground[:, :border] = 0
            foreground[:, -border:] = 0

            # Paired cards are deliberately expanded before rectification and
            # may carry a long outer card edge into a half-image.  Remove that
            # edge only for the paired layout.  A continuous number board does
            # not need expansion; treating its digit-plus-frame component as a
            # border deleted the real left digit 5 in the red 51 flight video.
            if panel_layout == "paired":
                component_count, labels, stats, _centroids = (
                    cv2.connectedComponentsWithStats(
                        foreground, connectivity=8
                    )
                )
                edge_tolerance = max(2, border * 2)
                work_h, work_w = foreground.shape[:2]
                for label in range(1, component_count):
                    component_x = int(stats[label, cv2.CC_STAT_LEFT])
                    component_y = int(stats[label, cv2.CC_STAT_TOP])
                    component_w = int(stats[label, cv2.CC_STAT_WIDTH])
                    component_h = int(stats[label, cv2.CC_STAT_HEIGHT])
                    near_left = component_x <= edge_tolerance
                    near_top = component_y <= edge_tolerance
                    near_right = (
                        component_x + component_w
                        >= work_w - edge_tolerance
                    )
                    near_bottom = (
                        component_y + component_h
                        >= work_h - edge_tolerance
                    )
                    horizontal_frame = (
                        component_w >= work_w * 0.75
                        and (near_top or near_bottom)
                    )
                    vertical_frame = (
                        component_h >= work_h * 0.75
                        and (near_left or near_right)
                    )
                    if horizontal_frame or vertical_frame:
                        foreground[labels == label] = 0
            foreground = largest_component(foreground, minimum_area=3)
            foreground = cv2.morphologyEx(
                foreground,
                cv2.MORPH_CLOSE,
                np.ones((2, 2), dtype=np.uint8),
                iterations=1,
            )
            results.append(foreground)
        return results

    def _recognize_panel(self, panel, panel_layout="single"):
        masks = self._digit_masks(panel, panel_layout=panel_layout)
        if masks is None:
            return None
        left = self.recognize_glyph(masks[0])
        right = self.recognize_glyph(masks[1])
        accepted = left["digit"] >= 0 and right["digit"] >= 0
        number = left["digit"] * 10 + right["digit"] if accepted else -1
        confidence = min(left["confidence"], right["confidence"]) if accepted else 0.0
        return {
            "number": int(number),
            "text": "%02d" % number if accepted else "??",
            "confidence": float(confidence),
            "accepted": bool(accepted),
            "left": left,
            "right": right,
            "masks": masks,
        }

    def detect_targets(self, frame):
        if frame is None or frame.size == 0:
            return []
        frame_h, frame_w = frame.shape[:2]
        image_area = float(frame_h * frame_w)
        red = self._red_mask(frame)
        contours, _hierarchy = cv2.findContours(
            red, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
        )
        targets = []
        for contour in contours:
            red_area = float(cv2.contourArea(contour))
            if red_area < self.min_red_area_pixels:
                continue
            if red_area > image_area * self.max_red_area_ratio:
                continue
            x, y, width, height = cv2.boundingRect(contour)
            # Distant targets in the upper image are strongly foreshortened.
            # Five pixels still leaves enough structure for the later white-
            # panel and orientation checks, which reject red background noise.
            if min(width, height) < 5:
                continue
            if x <= 0 or y <= 0 or x + width >= frame_w or y + height >= frame_h:
                # A clipped target cannot provide trustworthy orientation.
                continue

            panel_info = self._white_panel(frame, contour)
            if panel_info is None:
                continue
            panel, turns, orientation = self._rectify_panel(
                frame, contour, panel_info["quad"]
            )
            recognition = None
            panel_large_enough = (
                panel_info["short_side"] >= self.min_panel_side_pixels
            )
            orientation_valid = orientation["angle"] is not None
            if panel_large_enough and orientation_valid:
                recognition = self._recognize_panel(
                    panel,
                    panel_layout=panel_info.get("layout", "single"),
                )
            if recognition is None:
                rejected_text = "ANGLE?" if panel_large_enough else "SMALL"
                recognition = {
                    "number": -1,
                    "text": rejected_text,
                    "confidence": 0.0,
                    "accepted": False,
                    "left": None,
                    "right": None,
                    "masks": None,
                }

            moments = cv2.moments(contour)
            if abs(moments["m00"]) > 1.0e-6:
                center = (
                    float(moments["m10"] / moments["m00"]),
                    float(moments["m01"] / moments["m00"]),
                )
            else:
                center = (x + width * 0.5, y + height * 0.5)
            targets.append({
                "bbox": (int(x), int(y), int(width), int(height)),
                "center": center,
                "red_area": red_area,
                "contour": contour,
                "panel_quad": panel_info["quad"],
                "panel_short_side": panel_info["short_side"],
                "panel_layout": panel_info.get("layout", "single"),
                "panel": panel,
                "quarter_turns": int(turns),
                "orientation_vertex": orientation["vertex"],
                "orientation_polygon": orientation["polygon"],
                "minimum_inner_angle": orientation["angle"],
                "orientation_method": orientation["method"],
                "recognition": recognition,
                "number": recognition["number"],
                "confidence": recognition["confidence"],
                "recognized": recognition["accepted"],
            })
        targets.sort(
            key=lambda item: (
                bool(item["recognized"]),
                float(item["confidence"]),
                float(item["panel_short_side"]),
                float(item["red_area"]),
            ),
            reverse=True,
        )
        return targets

    @staticmethod
    def draw(frame, targets, selected=None):
        result = frame
        for target in targets:
            recognized = bool(target["recognized"])
            is_selected = target is selected
            color = (0, 255, 255) if is_selected else (
                (0, 255, 0) if recognized else (0, 128, 255)
            )
            thickness = 3 if is_selected else 2
            cv2.drawContours(result, [target["contour"]], -1, color, thickness)
            quad = np.rint(target["panel_quad"]).astype(np.int32)
            cv2.polylines(result, [quad.reshape(-1, 1, 2)], True, color, thickness)
            orientation_polygon = target.get("orientation_polygon")
            if orientation_polygon is not None:
                polygon = np.rint(orientation_polygon).astype(np.int32)
                cv2.polylines(
                    result,
                    [polygon.reshape(-1, 1, 2)],
                    True,
                    (255, 255, 0),
                    1,
                )
            positive_vertex = tuple(
                int(round(value)) for value in target["orientation_vertex"]
            )
            cv2.circle(result, positive_vertex, 5, (255, 0, 255), -1)
            center = tuple(int(round(value)) for value in target["center"])
            cv2.circle(result, center, 5, color, -1)
            angle = target.get("minimum_inner_angle")
            angle_text = "?" if angle is None else "%.0f" % float(angle)
            label = "%s conf=%.2f panel=%.0fpx angle=%s" % (
                target["recognition"]["text"],
                target["confidence"],
                target["panel_short_side"],
                angle_text,
            )
            x, y, _width, _height = target["bbox"]
            cv2.putText(
                result,
                label,
                (max(0, x), max(20, y - 7)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6,
                color,
                2,
            )
        return result


def main():
    parser = argparse.ArgumentParser(
        description="Training-free CUADC 00-99 target recognizer"
    )
    parser.add_argument("--templates", default=None)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--image")
    source.add_argument("--video")
    parser.add_argument("--output", default="template_digit_result.mp4")
    parser.add_argument("--min-red-area", type=float, default=40.0)
    parser.add_argument("--min-panel-side", type=float, default=15.0)
    parser.add_argument("--min-score", type=float, default=0.48)
    parser.add_argument("--min-margin", type=float, default=0.018)
    args = parser.parse_args()

    recognizer = TemplateDigitRecognizer(
        template_dir=args.templates,
        min_red_area_pixels=args.min_red_area,
        min_panel_side_pixels=args.min_panel_side,
        min_match_score=args.min_score,
        min_match_margin=args.min_margin,
    )

    if args.image:
        frame = cv2.imread(args.image)
        if frame is None:
            raise RuntimeError("cannot read image: %s" % args.image)
        targets = recognizer.detect_targets(frame)
        for target in targets:
            print(
                "number=%s confidence=%.3f panel=%.1f bbox=%s"
                % (
                    target["recognition"]["text"],
                    target["confidence"],
                    target["panel_short_side"],
                    target["bbox"],
                )
            )
        output = args.output
        if os.path.splitext(output)[1].lower() not in (".png", ".jpg", ".jpeg"):
            output = os.path.splitext(output)[0] + ".png"
        cv2.imwrite(output, recognizer.draw(frame.copy(), targets))
        print("saved:", output)
        return

    capture = cv2.VideoCapture(args.video)
    if not capture.isOpened():
        raise RuntimeError("cannot open video: %s" % args.video)
    fps = float(capture.get(cv2.CAP_PROP_FPS)) or 15.0
    width = int(capture.get(cv2.CAP_PROP_FRAME_WIDTH))
    height = int(capture.get(cv2.CAP_PROP_FRAME_HEIGHT))
    writer = cv2.VideoWriter(
        args.output,
        cv2.VideoWriter_fourcc(*"mp4v"),
        fps,
        (width, height),
    )
    if not writer.isOpened():
        capture.release()
        raise RuntimeError("cannot create output video: %s" % args.output)
    frame_index = 0
    try:
        while True:
            ok, frame = capture.read()
            if not ok:
                break
            frame_index += 1
            targets = recognizer.detect_targets(frame)
            summary = [
                "%s(%.2f/%.0fpx)" % (
                    item["recognition"]["text"],
                    item["confidence"],
                    item["panel_short_side"],
                )
                for item in targets
            ]
            if summary:
                print("frame=%d %s" % (frame_index, " ".join(summary)))
            writer.write(recognizer.draw(frame.copy(), targets))
    finally:
        capture.release()
        writer.release()
    print("frames=%d saved=%s" % (frame_index, args.output))


if __name__ == "__main__":
    main()
