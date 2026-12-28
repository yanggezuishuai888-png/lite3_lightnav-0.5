"""Compatibility imports for the ROS node."""
from pathlib import Path
import sys

# Keep the existing script entry points usable from any working directory.
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from lightnav_core.client import (HOST, LightNavAPI, encode_frame, finite_number,
                                  require_vln_session, validate_prediction)
