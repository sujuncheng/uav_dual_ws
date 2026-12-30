#!/usr/bin/env python3
"""Process the newest synchronized image on mission request or continuously on the bench."""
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
from precision_vision.profile import base_camera, inspection_profile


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


def message(header, result, outlines=None):
    msg = LandingTarget(header=header, ids=list(result.ids), reason=result.reason)
    msg.detected = result.pixel is not None
    msg.metric_valid = result.camera_m is not None
    if msg.metric_valid and outlines:
        msg.corners_px = np.vstack([outlines[k] for k in result.ids]).reshape(-1).tolist()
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
        image_topic, info_topic = "/usb_cam/image_raw", "/usb_cam/camera_info"
        self.frame = "camera_optical_frame"
        self.standalone = rospy.get_param("~standalone", False)
        vehicle = rospy.get_param("~base_vehicle", "")
        if self.standalone and vehicle:
            board, camera = inspection_profile(vehicle, path)
            self.detector = Detector(board)
            image_topic, info_topic = camera["image_topic"], camera["info_topic"]
            self.frame = camera["frame_id"]
            self.expected = camera.get("intrinsics")
            self.metric = self.expected is not None
        elif path:
            data = load_yaml(path)
            self.detector = Detector(Board(**data["board"]))
            if vehicle:
                if set(data) != {"board"}:
                    raise ValueError("实机 vehicle.yaml 只允许 board，请核对底座档案和迁移状态")
                camera = base_camera(vehicle)
                image_topic, info_topic = camera["image_topic"], camera["info_topic"]
                self.expected = camera["intrinsics"]
                rospy.set_param("~camera_digest", camera["digest"])
            elif data.get("environment") == "sim":
                camera = data["camera"]
                calibration = Path(camera["calibration_file"]).expanduser()
                self.expected = Camera.from_yaml(Path(path).parent / calibration)
            else:
                raise ValueError("实机视觉需要指定 base_vehicle，仿真需要完整的 sim 配置")
            self.frame = camera["frame_id"]
            self.metric = True
        else:
            self.detector = Detector(Board(0.07, 0.20, 0.70))
            self.metric = False
        self.enabled = self.standalone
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
        image = message_filters.Subscriber(image_topic, Image, queue_size=1,
                                           buff_size=16 * 1024 * 1024)
        info = message_filters.Subscriber(info_topic, CameraInfo, queue_size=4)
        self.sync = message_filters.TimeSynchronizer([image, info], queue_size=5)
        self.sync.registerCallback(lambda im, ci: self.frames.append((im, ci)))
        if self.standalone:
            self.last_input = time.monotonic()
            rospy.loginfo("持续识别 %s + %s  frame=%s  %s", image_topic, info_topic, self.frame,
                          "像素及相机系 XYZ" if self.metric else "仅像素")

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

    def report(self, header, result, outlines=None):
        self.target.publish(message(header, result, outlines))
        if self.standalone:
            detail = "id=%s" % (result.ids,)
            if result.delta is not None:
                detail += "  du=%+.1f dv=%+.1f px" % result.delta
            if result.camera_m is not None:
                detail += "  camera XYZ=(%+.3f, %+.3f, %.3f) m" % result.camera_m
            rospy.loginfo_throttle(1., "[ArUco] %s  %s", result.reason, detail)

    def process(self, image, info):
        header = image.header
        if header.stamp <= self.last:
            return
        self.last = header.stamp
        if self.standalone:
            self.last_input = time.monotonic()
        if (header.frame_id != self.frame or info.header.frame_id != self.frame
                or (image.width, image.height) != (info.width, info.height)
                or not -0.05 <= (rospy.Time.now() - header.stamp).to_sec() <= 0.4):
            self.ready.publish(False)
            if self.enabled:
                self.report(header, Detection("frame_or_stamp_mismatch"))
            return
        try:
            camera = Camera.from_info(info) if self.metric and info.K[0] else None
            if self.expected is not None and not self.expected.matches(camera):
                raise ValueError("CameraInfo does not match selected vehicle")
            pixels = view_pixels(image)
            self.ready.publish(camera is not None)
            result, outlines = None, {}
            if self.enabled:
                result = self.detector.detect(mono(pixels, image.encoding), camera,
                                              allow_satellite=camera is not None, outlines=outlines)
                if self.enabled:
                    self.report(header, result, outlines)
            self.preview(image, pixels, camera, result, outlines)
        except (ValueError, TypeError, cv2.error) as exc:
            self.ready.publish(False)
            if self.enabled:
                self.report(header, Detection("invalid_camera"))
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
                if self.standalone and time.monotonic() - self.last_input > 4.:
                    rospy.logwarn_throttle(5., "未收到新的同步帧，请检查相机、原图和 CameraInfo 的话题与时间戳")
                time.sleep(0.005)


if __name__ == "__main__":
    rospy.init_node("precision_vision")
    cv2.setNumThreads(1)
    Vision().run()
