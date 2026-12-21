#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Pure-algorithm node for the light cyan-blue target profile."""

from vision_node_template_digits_blue_common import run


if __name__ == "__main__":
    # 2026-10-10 OV13855 flight video: the cyan cloth stays centred near
    # H=100, while exposure changes mainly affect saturation and value.  The
    # wider hue window tolerates white-balance drift; a stricter white-panel
    # saturation threshold prevents overexposed cyan cloth from being
    # mistaken for the white number panel.
    run(
        "cyan",
        80,
        120,
        45,
        35,
        default_white_saturation_max=65,
        default_small_white_saturation_max=80,
    )

