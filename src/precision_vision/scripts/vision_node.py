#!/usr/bin/env python3
"""Process only the newest synchronized raw image when requested by the mission."""
from collections import deque
from pathlib import Path
import time

import cv2
import message_filters
import numpy as np
import rospy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, String

from precision_vision.detector import Detection, Detector
from precision_vision.model import Board, Camera, load_yaml
from precision_vision.msg import LandingTarget
from precision_vision.overlay import annotate


def view_pixels(image):
    channels = {"mono8": 1, "bgr8": 3, "rgb8": 3}.get(image.encoding)
    if channels is None or image.step < image.width * channels:
        raise ValueError("Expected mono8, bgr8 or rgb8 raw input")
    pixels = np.frombuffer(image.data, np.uint8).reshape(image.height, image.step)
    pixels = pixels[:, :image.width * channels]
    if channels == 1:
        return pixels
    return pixels.reshape(image.height, image.width, 3)


def mono(pixels, encoding):
    if encoding == "mono8":
        return pixels
    code = cv2.COLOR_BGR2GRAY if encoding == "bgr8" else cv2.COLOR_RGB2GRAY
    return cv2.cvtColor(pixels, code)


def message(header, result):
    msg = LandingTarget(header=header, ids=list(result.ids), reason=result.reason)
    msg.detected = result.pixel is not None
    msg.metric_valid = result.camera_m is not None
    nan = float("nan")
    msg.u, msg.v = result.pixel or (nan, nan)
    msg.du, msg.dv = result.delta or (nan, nan)
    p = msg.center_camera
    p.x, p.y, p.z = result.camera_m or (nan, nan, nan)
    msg.reprojection_px = result.rms if result.rms is not None else nan
    return msg


class Vision:
    def __init__(self):
        path = rospy.get_param("~vehicle_file", "")
        self.expected = None
        self.frame = "camera_optical_frame"
        if path:
            data = load_yaml(path)
            self.detector = Detector(Board(**data["board"]))
            self.frame = data["camera"]["frame_id"]
            calibration = data["camera"].get("calibration_file")
            if calibration:
                self.expected = Camera.from_yaml(Path(path).parent / Path(calibration).expanduser())
            self.metric = True
        else:
            self.detector = Detector(Board(0.07, 0.20, 0.70))
            self.metric = False
        self.enabled = rospy.get_param("~standalone", False)
        self.frames = deque(maxlen=1)
        self.last = rospy.Time()
        self.target = rospy.Publisher("/precision/target", LandingTarget, queue_size=1)
        self.ready = rospy.Publisher("/precision/camera_ready", Bool, queue_size=1)
        self.debug = rospy.Publisher("/precision/debug_image", Image, queue_size=1)
        self.phase = "STANDALONE" if self.enabled else "IDLE"
        if not self.enabled:
            self.stage = rospy.Subscriber("/precision/phase", String, self.on_phase, queue_size=1)
            self.switch = rospy.Subscriber("/precision/enable_vision", Bool,
                                           self.enable, queue_size=1)
        image = message_filters.Subscriber("/usb_cam/image_raw", Image, queue_size=1,
                                           buff_size=16 * 1024 * 1024)
        info = message_filters.Subscriber("/usb_cam/camera_info", CameraInfo, queue_size=4)
        self.sync = message_filters.TimeSynchronizer([image, info], queue_size=5)
        self.sync.registerCallback(lambda im, ci: self.frames.append((im, ci)))

    def on_phase(self, msg):
        self.phase = msg.data

    def preview(self, image, pixels, camera, result, outlines):
        if not self.debug.get_num_connections():
            return
        # Diagnostics run only after target publication. Never annotate the control input.
        try:
            bgr = annotate(pixels, image.encoding, camera, self.phase, result, outlines)
            self.debug.publish(Image(header=image.header, height=image.height, width=image.width,
                                     encoding="bgr8", step=image.width*3, data=bgr.tobytes()))
        except (cv2.error, ValueError, TypeError, rospy.ROSException) as exc:
            rospy.logwarn_throttle(2, "Preview unavailable: %s", exc)

    def enable(self, msg):
        if self.enabled != msg.data:
            self.frames.clear()
            self.enabled = msg.data
            rospy.loginfo("Landing detector enabled=%s", self.enabled)

    def process(self, image, info):
        header = image.header
        if header.stamp <= self.last:
            return
        self.last = header.stamp
        if (header.frame_id != self.frame or info.header.frame_id != self.frame
                or (image.width, image.height) != (info.width, info.height)
                or not -0.05 <= (rospy.Time.now() - header.stamp).to_sec() <= 0.4):
            self.ready.publish(False)
            if self.enabled:
                self.target.publish(message(header, Detection("frame_or_stamp_mismatch")))
            return
        try:
            camera = Camera.from_info(info) if self.metric and info.K[0] else None
            if self.expected is not None:
                if (camera is None or (camera.width, camera.height) !=
                        (self.expected.width, self.expected.height)
                        or not np.allclose(camera.k, self.expected.k)
                        or camera.d.shape != self.expected.d.shape
                        or not np.allclose(camera.d, self.expected.d)):
                    raise ValueError("CameraInfo does not match selected vehicle")
            pixels = view_pixels(image)
            self.ready.publish(camera is not None)
            result, outlines = None, {}
            if self.enabled:
                result = self.detector.detect(mono(pixels, image.encoding), camera,
                                              allow_satellite=True, outlines=outlines)
                if self.enabled:
                    self.target.publish(message(header, result))
            self.preview(image, pixels, camera, result, outlines)
        except (ValueError, TypeError, cv2.error) as exc:
            self.ready.publish(False)
            if self.enabled:
                self.target.publish(message(header, Detection("invalid_camera")))
            rospy.logwarn_throttle(2, "Rejected camera data: %s", exc)

    def run(self):
        while not rospy.is_shutdown():
            if self.frames:
                try:
                    image, info = self.frames.pop()
                except IndexError:
                    continue
                self.process(image, info)
            else:
                time.sleep(0.005)


if __name__ == "__main__":
    rospy.init_node("precision_vision")
    cv2.setNumThreads(1)
    Vision().run()
