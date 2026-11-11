import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from localization.config import Settings  # noqa: E402


@pytest.fixture
def settings(tmp_path) -> Settings:
    s = Settings()
    s.data_dir = tmp_path / "data"
    s.camera_url = "http://127.0.0.1:9/stream"  # nothing listens here
    s.ensure_dirs()
    return s
