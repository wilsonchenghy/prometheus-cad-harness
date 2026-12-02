"""cad_bench.reference.match on its benchmark: the owner's head rebuilt from dimensions, against the owner's STEP."""
import os
import runpy
import sys

import pytest

BACKEND = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
HEADS = os.path.join(BACKEND, "cad_bench", "projects", "bimanual_head")

