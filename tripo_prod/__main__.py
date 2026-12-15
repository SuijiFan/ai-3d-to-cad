"""Allows running `python -m tripo_prod`."""

import sys
from .cli import main

if __name__ == "__main__":
    sys.exit(main())
