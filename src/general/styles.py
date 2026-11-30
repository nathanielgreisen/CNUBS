from pathlib import Path
from general.resourcePaths import resource_path

def apply_styles(app):
    stylesheet = Path(resource_path("styles.qss"))
    app.setStyleSheet(stylesheet.read_text(encoding="utf-8"))