#!/usr/bin/env python3
"""Offline raw image check. Source the workspace to use a base vehicle profile."""
import argparse
from dataclasses import asdict
import json
from pathlib import Path
import sys

import cv2

source = Path(__file__).resolve().parents[1] / "src"
if source.is_dir():
    sys.path.insert(0, str(source))

from precision_vision.detector import Detector
from precision_vision.model import Board, Camera, load_yaml
from precision_vision.profile import base_camera


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("image")
    parser.add_argument("--vehicle", help="YAML containing measured or simulated board dimensions")
    source_group = parser.add_mutually_exclusive_group()
    source_group.add_argument("--base-vehicle", help="Base vehicle directory with camera/ calibration")
    source_group.add_argument("--camera-info", help="Standalone calibration YAML matching this image")
    args = parser.parse_args()
    if (args.base_vehicle or args.camera_info) and not args.vehicle:
        parser.error("Metric output requires --vehicle for the measured board dimensions")
    board = Board(**load_yaml(args.vehicle)["board"]) if args.vehicle else Board(0.07, 0.20, 0.70)
    if args.base_vehicle:
        camera = base_camera(args.base_vehicle)["intrinsics"]
    else:
        camera = Camera.from_yaml(args.camera_info) if args.camera_info else None
    gray = cv2.imread(args.image, cv2.IMREAD_GRAYSCALE)
    result = Detector(board).detect(gray, camera)
    print(json.dumps(dict(asdict(result), size=[gray.shape[1], gray.shape[0]]),
                     allow_nan=False, indent=2))
    return 0 if result.pixel is not None else 1


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (ValueError, KeyError, OSError, TypeError, ImportError, cv2.error) as exc:
        sys.exit("Image check failed: %s" % exc)
