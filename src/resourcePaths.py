import sys
from pathlib import Path

# get the absolute path to a resource file
def resource_path(filename):
    base = Path(__file__).resolve().parent
    if not getattr(sys, "frozen", False):
        base = base.parent
    return str(base / "resources" / filename)