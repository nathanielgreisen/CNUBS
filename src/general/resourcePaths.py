import sys
from pathlib import Path

# get the absolute path to a resource file, this is just for building into executable
def resource_path(filename):
    bundle_root = getattr(sys, "_MEIPASS", None)
    base = Path(bundle_root) if bundle_root is not None else Path(__file__).resolve().parents[2]
    return str(base / "resources" / filename)

# apply the styles from styles.qss
def apply_styles(app):
    stylesheet = Path(resource_path("styles.qss"))
    app.setStyleSheet(stylesheet.read_text(encoding="utf-8"))
    
def get_version():
    bundle_root = getattr(sys, "_MEIPASS", None)
    base = Path(bundle_root) if bundle_root is not None else Path(__file__).resolve().parents[2]
    return (base / "VERSION").read_text(encoding="utf-8").strip()