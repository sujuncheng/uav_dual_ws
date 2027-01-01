import copy
import math
from pathlib import Path
import tempfile
import unittest

import rospkg
import yaml

from dual_mission.plan import load_plan, segment_distance, stages
from precision_vision.model import load_yaml

ROOT = Path(__file__).resolve().parents[1]
MISSION = ROOT/"src/dual_mission/config/mission.yaml"
PACKAGES = rospkg.RosPack()
PRECISION = Path(PACKAGES.get_path("precision_bringup"))
CTRL = Path(PACKAGES.get_path("uav_ctrl"))/"config/uav_ctrl.yaml"


def plan(cfg=None):
    if cfg is None:
        return load_plan(MISSION, PRECISION, CTRL)
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp)/"mission.yaml"
        path.write_text(yaml.safe_dump(cfg))
        return load_plan(path, PRECISION, CTRL)


class TestRoute(unittest.TestCase):
    def test_configured_landing_is_opt_in_and_uses_airframe_xy(self):
        cfg = load_yaml(MISSION)
        self.assertIs(cfg.pop("vision_enabled"), True)
        self.assertIs(plan(cfg)[0]["vision_enabled"], True)
        for value in ("false", 0, None):
            with self.assertRaisesRegex(ValueError, "vision_enabled"):
                plan(dict(cfg, vision_enabled=value))
        cfg["uav1"]["target"][3] = 90
        cfg["vision_enabled"] = False
        for returning in (True, False):
            _, routes, _ = plan(dict(cfg, return_after_delivery=returning))
            for route in routes.values():
                self.assertEqual(route.outbound[-1], route.target)
                self.assertEqual(route.inbound[-1][:2], (0., 0.))
        cfg["uav1"]["origin_xy_m"][1] = .1
        plan(cfg)
        with self.assertRaisesRegex(ValueError, "visual landing areas"):
            plan(dict(cfg, vision_enabled=True))
        cfg["uav1"]["origin_xy_m"][1] = -.1
        with self.assertRaisesRegex(ValueError, "固定点间距"):
            plan(cfg)

    def test_optional_return_and_legacy_default(self):
        cfg = load_yaml(MISSION)
        self.assertIs(cfg.pop("return_after_delivery"), True)
        self.assertIs(plan(cfg)[0]["return_after_delivery"], True)
        cfg["return_after_delivery"] = False
        settings, routes, _ = plan(cfg)
        for route in routes.values():
            steps = stages(route, return_after_delivery=settings["return_after_delivery"])
            self.assertEqual(steps[-5:], ["ACQUIRE_TARGET", "LAND_TARGET", "RELEASE", "CLOSE", "COMPLETE"])
            self.assertNotIn("RESTART", steps)
        for value in ("false", 0, None):
            with self.assertRaisesRegex(ValueError, "return_after_delivery"):
                plan(dict(cfg, return_after_delivery=value))

    def test_sim_arrival_defaults_and_explicit_tuning(self):
        cfg = load_yaml(MISSION)
        limits = cfg.pop("waypoint_arrival")
        for kind in ("takeoff", "transit", "transit_hold", "approach"):
            self.assertEqual(limits[kind], dict(distance_m=.09, speed_mps=.10))
        self.assertEqual(plan(cfg)[0]["waypoint_arrival"], limits)
        cfg["waypoint_arrival"] = dict(transit=dict(distance_m=.14), transit_hold=dict(distance_m=.18))
        tuned = plan(cfg)[0]["waypoint_arrival"]
        self.assertEqual(tuned["transit"], dict(distance_m=.14, speed_mps=.10))
        self.assertEqual(tuned["transit_hold"], dict(distance_m=.18, speed_mps=.10))
        self.assertEqual(tuned["approach"], limits["approach"])
        del cfg["waypoint_arrival"]["transit_hold"]
        self.assertEqual(plan(cfg)[0]["waypoint_arrival"]["transit_hold"], tuned["transit"])

    def test_vertical_then_exact_reverse(self):
        _, routes, _ = plan()
        for route in routes.values():
            self.assertEqual(route.outbound[0][:2], (0., 0.))
            self.assertEqual(route.inbound, tuple(reversed(route.outbound)))
            self.assertEqual(route.outbound[-1], route.inbound[0])
            self.assertEqual(stages(route).count("RELEASE"), 1)
            i = stages(route).index("ACQUIRE_TARGET")
            self.assertEqual(stages(route)[i-1:i+4], ["OUT_4", "ACQUIRE_TARGET", "LAND_TARGET",
                                                       "RELEASE", "CLOSE"])
            self.assertEqual(stages(route)[-4:], ["BACK_1", "ACQUIRE", "VISUAL_LAND", "COMPLETE"])

    def test_rotated_outlet_compensated_once(self):
        cfg = load_yaml(MISSION)
        cfg["uav1"]["target"][3] = 90
        route = plan(cfg)[1]["uav1"]
        x, y = route.outbound[-1][:2]
        dx, dy = route.vehicle["servo"]["position_flu_m"][:2]
        self.assertAlmostEqual(x-dy, cfg["uav1"]["target"][0])
        self.assertAlmostEqual(y+dx, cfg["uav1"]["target"][1])
        self.assertEqual(route.inbound[0], route.outbound[-1])

    def test_reject_bad_numbers_and_out_of_fence(self):
        for key, value in [("hold_s", True), ("open_s", 0), ("relaunch_delay_s", -1),
                           ("ground_xy_m", math.nan), ("min_separation_m", math.inf)]:
            with self.subTest(key=key):
                cfg = load_yaml(MISSION)
                cfg[key] = value
                with self.assertRaises(ValueError):
                    plan(cfg)
        for target in ([11., 0., 1., 0.], [0, 0, 0., 0], [0., 0., 1.2], [0, False, 1., 0.]):
            cfg = load_yaml(MISSION)
            cfg["uav2"]["target"] = target
            with self.assertRaises(ValueError):
                plan(cfg)

    def test_independent_actuators(self):
        cfg = load_yaml(MISSION)
        cfg["uav2"]["servo"].update(channel=2, idle_deg=[50, 60, 90], open_deg=10,
                                    position_flu_m=[.05, 0., -.10])
        cfg["uav2"]["camera_position_flu_m"][0] = .09
        _, routes, _ = plan(cfg)
        from precision_mission.config import servo_angles
        self.assertEqual(servo_angles(routes["uav2"].vehicle["servo"], True), [50, 60, 10])
        self.assertEqual(servo_angles(routes["uav1"].vehicle["servo"], True), [0, 90, 90])
        self.assertAlmostEqual(routes["uav2"].outbound[-1][0], 2.65)
        self.assertEqual(routes["uav2"].vehicle["camera"]["position_flu_m"][0], .09)
        self.assertNotIn("simulation", routes["uav2"].vehicle)

    def test_reject_bad_actuator_and_unusable_optics(self):
        for key, value in [("channel", 3), ("closed_deg", 0), ("open_deg", -1),
                           ("idle_deg", [0, 1]), ("ack_timeout_s", False)]:
            cfg = load_yaml(MISSION)
            cfg["uav2"]["servo"][key] = value
            with self.assertRaises(ValueError):
                plan(cfg)
        cfg = load_yaml(MISSION)
        cfg["uav1"]["camera_position_flu_m"] = [.65, 0, 0]
        with self.assertRaisesRegex(ValueError, "FOV"):
            plan(cfg)

    def test_mismatched_lengths(self):
        cfg = load_yaml(MISSION)
        cfg["uav2"]["waypoints"].pop()
        with self.assertRaisesRegex(ValueError, "same number"):
            plan(cfg)

    def test_crossed_and_too_close(self):
        cfg = load_yaml(MISSION)
        for i, n in enumerate(("uav1", "uav2")):
            cfg[n]["waypoints"][1] = [1., -3.+6.*i, 1., 0]
        with self.assertRaisesRegex(ValueError, "leg 1"):
            plan(cfg)
        cfg = load_yaml(MISSION)
        cfg["uav2"]["origin_xy_m"] = [0., 0.]
        with self.assertRaisesRegex(ValueError, "landing areas"):
            plan(cfg)

    def test_one_way_start_needs_takeoff_clearance_but_no_visual_reserve(self):
        cfg = load_yaml(MISSION)
        for name, sign in (("uav1", 1), ("uav2", -1)):
            cfg[name]["origin_xy_m"] = [0., sign*.75]
            cfg[name]["waypoints"] = [[0., 0., 1.3, 0.]]
            cfg[name]["target"] = [2., sign*1., 1.3, 0.]
        with self.assertRaisesRegex(ValueError, "返航起点.*1.500 m < 2.900 m"):
            plan(cfg)
        cfg["return_after_delivery"] = False
        plan(cfg)
        cfg["uav2"]["origin_xy_m"][1] = -.74
        with self.assertRaisesRegex(ValueError, "单程起点.*1.490 m < 1.500 m"):
            plan(cfg)
        cfg["uav2"]["origin_xy_m"][1] = -.75
        cfg["uav2"]["target"][1] = 0.
        with self.assertRaisesRegex(ValueError, "投放点.*2.500 m < 2.900 m"):
            plan(cfg)

    def test_target_approach_is_checked_in_its_own_map_area(self):
        cfg = load_yaml(MISSION)
        cfg["uav1"]["target"][0] = 9.7
        with self.assertRaisesRegex(ValueError, "Target visual approach outside"):
            plan(cfg)
        cfg = load_yaml(MISSION)
        cfg["uav2"]["target"] = [2.4, .70, 1.3, 0.]
        with self.assertRaisesRegex(ValueError, "target visual landing areas"):
            plan(cfg)
        cfg = load_yaml(MISSION)
        cfg["uav2"]["servo"]["position_flu_m"][0] = .75
        with self.assertRaisesRegex(ValueError, "outside target landing area"):
            plan(cfg)

    def test_waiting_and_degenerate_legs(self):
        self.assertEqual(segment_distance((0, 0), (2, 0), (0, 1), (0, 2)), 1.)
        self.assertEqual(segment_distance((1, 1), (1, 1), (0, 0), (2, 0)), 1.)
        self.assertEqual(segment_distance((0, 0), (2, 0), (1, 0), (3, 0)), 0.)
        self.assertEqual(segment_distance((0, 0), (1, 1), (1, 0), (0, 1)), 0.)
        self.assertAlmostEqual(segment_distance((0, 0), (0, 0), (1, 1), (1, 1)), math.sqrt(2))

    def test_plan_cannot_hide_extra_fields(self):
        for path in ("uav1", None):
            cfg = copy.deepcopy(load_yaml(MISSION))
            dest = cfg[path] if path else cfg
            dest["targte"] = [1, 2]
            with self.assertRaisesRegex(ValueError, "unexpected"):
                plan(cfg)
