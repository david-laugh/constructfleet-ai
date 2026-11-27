"""Regenerate the tag36h11 marker files in this directory (PNG x6 + A4 PDF) and verify them.

    cd services/localization
    ..\\..\\.venv\\Scripts\\python markers/generate_tags.py [--size-m 0.07] [--ids 0-5]

Same as `python -m localization.apriltag generate` (PYTHONPATH=src). The implementation lives in
src/localization/apriltag/tags.py; this wrapper only fixes the import path.
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from localization.apriltag.__main__ import main  # noqa: E402

if __name__ == "__main__":
    sys.exit(main(["generate", "--out", str(Path(__file__).resolve().parent), *sys.argv[1:]]))
