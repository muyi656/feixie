#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Pure-algorithm node for the deep blue/blue-violet target profile."""

from vision_node_template_digits_blue_common import run


if __name__ == "__main__":
    # OV13855 flight footage (2026-10-02) measured the dark-blue cloth at
    # H=104..117 for most pixels, with a median near H=112.  The previous
    # H=113 lower bound split the real target into disconnected fragments.
    run("deepblue", 100, 125, 55, 40)
