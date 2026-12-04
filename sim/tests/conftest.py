import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "sim"))

LIB = ROOT / "firmware" / "build" / "libvoltguard_sil.so"


def pytest_collection_modifyitems(config, items):
    if not LIB.exists():
        skip = pytest.mark.skip(reason="build the firmware first: cmake -S firmware -B firmware/build && cmake --build firmware/build")
        for item in items:
            if "sil" in item.keywords:
                item.add_marker(skip)
