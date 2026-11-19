#!/usr/bin/env python3
"""TEMPORARY test: knee_forward front walk with the hip roll (IDs 9, 10) mirrored.

Only front.txt in this folder differs from the installed walk: l_hip_roll and
r_hip_roll angles are negated (tick = 4096 - tick around 2048). Everything
else (stance, neutral, other joints, timing) is a copy of the installed files.
Takes the same options as nino_hw.py; delete this folder after the test.

    cd ~/nino/hardware_test/test_hip_roll_inverted
    python3 run_test.py --knee forward run front --cycles 3
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
import nino_hw  # noqa: E402

nino_hw.ACTIONS_DIR = HERE
print(f'TEST: actions from {HERE} (hip roll mirrored in front.txt)')
sys.exit(nino_hw.main())
