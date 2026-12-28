#!/usr/bin/env python3
"""Headless image check. Runs from source without ROS or Catkin."""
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


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("image")
    parser.add_argument("--vehicle", help="YAML containing measured or simulated board dimensions")
    parser.add_argument("--camera-info", help="Calibration YAML matching this image")
    args = parser.parse_args()
    if args.camera_info and not args.vehicle:
        parser.error("Metric output requires --vehicle and --camera-info")
    board = Board(**load_yaml(args.vehicle)["board"]) if args.vehicle else Board(0.07, 0.20, 0.70)
    camera = Camera.from_yaml(args.camera_info) if args.camera_info else None
    gray = cv2.imread(args.image, cv2.IMREAD_GRAYSCALE)
    result = Detector(board).detect(gray, camera)
    print(json.dumps(dict(asdict(result), size=[gray.shape[1], gray.shape[0]]),
                     allow_nan=False, indent=2))
    return 0 if result.pixel is not None else 1


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (ValueError, KeyError, OSError, TypeError, cv2.error) as exc:
        sys.exit("Image check failed: %s" % exc)
