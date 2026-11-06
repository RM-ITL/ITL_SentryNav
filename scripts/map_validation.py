#!/usr/bin/env python3
"""Source CLI compatibility wrapper for the shared pure map validator."""
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'src/sentry_config'))
from sentry_config.map_validation import *
if __name__ == '__main__':
    raise SystemExit(main())
