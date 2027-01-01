import math
import os
from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET

from scripts.scene import prepare, stage_pad, validate_mount
from dual_mission.config_paths import sim_templates
from test_plan import CTRL, PRECISION
from bench_profile import read, save

PX4 = Path(os.environ.get("PX4_ROOT", Path.home()/"PX4-Autopilot"))
MODELS = PX4/"Tools/simulation/gazebo-classic/sitl_gazebo-classic/models"


@unittest.skipUnless(MODELS.is_dir(), "PX4 Gazebo Classic models unavailable")
class TestField(unittest.TestCase):
    def test_flat_world_rejects_a_lower_target_in_the_simulation_profile(self):
        with tempfile.TemporaryDirectory() as tmp:
            run = Path(tmp)
            sources = sim_templates(CTRL)
            params = read(sources["precision.yaml"])
            params["landing"]["target_pad_z_m"] = -.25
            sources["precision.yaml"] = run/"sim_precision.yaml"
            save(sources["precision.yaml"], params)
            with self.assertRaisesRegex(ValueError, "Flat Gazebo world"):
                prepare(run, MODELS, sources, PRECISION)

    def test_iris_line_of_sight(self):
        for offset in ([.108, .0, -.01], [.108, .006, -.012], [.0, .0, -.08]):
            validate_mount(MODELS, "uav1", {"position_flu_m": offset}, 1.3)
        # This mount gave a black frame in Gazebo even though the theoretical FOV was adequate.
        with self.assertRaisesRegex(ValueError, "uav2.*Iris"):
            validate_mount(MODELS, "uav2", {"position_flu_m": [.088, .006, -.012]}, 1.3)

    def test_local_size_and_intrinsics_drive_rendering_and_vehicle_files(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            sources = sim_templates(CTRL)
            model = read(sources["sim.yaml"])
            model["camera"]["fps"] = 12
            model["board"].update(outer_size_m=.77, marker_size_m=.077, pitch_m=.22)
            camera = read(sources["sim_camera.yaml"])
            camera.update(image_width=960, image_height=540)
            camera["camera_matrix"]["data"] = [520., 0., 480.5, 0., 520., 270.5, 0., 0., 1.]
            camera["projection_matrix"]["data"] = [520., 0., 480.5, 0., 0., 520., 270.5, 0., 0., 0., 1., 0.]
            for key, params in (("sim.yaml", model), ("sim_camera.yaml", camera)):
                sources[key] = folder/key
                save(sources[key], params)
            run = folder/"archived"
            run.mkdir()
            prepare(run, MODELS, sources, PRECISION)
            sdf = ET.parse(run/"models/precision_landing_pad/model.sdf")
            self.assertEqual(sdf.findtext(".//mesh/scale"), "0.77 0.77 1")
            for name in ("uav1", "uav2"):
                sim = ET.parse(run/"models"/("depth_camera_"+name)/"depth_camera.sdf")
                self.assertEqual(sim.findtext(".//camera/image/width"), "960")
                self.assertEqual(sim.findtext(".//camera/image/height"), "540")
                self.assertAlmostEqual(float(sim.findtext(".//horizontal_fov")), 2*math.atan(960/1040))
                self.assertEqual(sim.findtext(".//sensor/update_rate"), "12")
                unit = read(run/(name+".yaml"))
                self.assertEqual(unit["board"], model["board"])
                self.assertEqual(read(run/unit["camera"]["calibration_file"]), camera)
            with self.assertRaisesRegex(ValueError, "比例"):
                stage_pad(run, PRECISION, dict(model["board"], marker_size_m=.07))

    def test_two_airframes_and_only_expected_boards(self):
        with tempfile.TemporaryDirectory() as tmp:
            run = Path(tmp)
            prepare(run, MODELS, sim_templates(CTRL), PRECISION)
            world = ET.parse(run/"dual.world").find("world")
            self.assertEqual(len(world.findall("include[name]")), 4)
            mission = read(run/"mission.yaml")
            for index in range(2):
                name = "uav%d" % (index+1)
                self.assertIsNotNone(world.find("include[name='%s_home']" % name))
                target = world.find("include[name='%s_target']" % name)
                self.assertEqual(target.findtext("uri"), "model://precision_landing_pad")
                xy = [v+o for v, o in zip(mission[name]["target"], mission[name]["origin_xy_m"])]
                pose = list(map(float, target.findtext("pose").split()))
                self.assertEqual(pose[:2], xy)
                self.assertAlmostEqual(pose[-1], math.radians(mission[name]["target"][3]))
                model = world.find("model[@name='%s']" % name)
                for kind in ("depth_camera", "iris"):
                    self.assertIsNotNone(model.find("include[uri='model://%s_%s']" % (kind, name)))
                iris = ET.parse(run/"models"/("iris_"+name)/"iris.sdf")
                camera = ET.parse(run/"models"/("depth_camera_"+name)/"depth_camera.sdf")
                self.assertEqual(iris.findtext(".//mavlink_tcp_port"), str(4560+index))
                self.assertEqual(camera.findtext(".//robotNamespace"), "/"+name)
                self.assertEqual(camera.findtext(".//frameName"), name+"/camera_optical_frame")
