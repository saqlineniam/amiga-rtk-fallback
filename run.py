"""The background service without installing a package: python3 -I run.py '<json>' (rtk_fallback/service.py says what goes in it)."""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from rtk_fallback.service import main  # noqa: E402

if __name__ == "__main__":
    sys.exit(main())
