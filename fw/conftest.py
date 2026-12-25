"""pytest path setup for the firmware tests (fw/*/test_*.py)."""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for p in (ROOT, os.path.join(ROOT, "test"), os.path.join(ROOT, "model"), os.path.join(ROOT, "asm")):
    if p not in sys.path:
        sys.path.insert(0, p)
