import os
from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET

from scripts.scene import prepare, validate_mount
from test_plan import CTRL, MISSION, PRECISION

PX4 = Path(os.environ.get("PX4_ROOT", Path.home()/"PX4-Autopilot"))
MODELS = PX4/"Tools/simulation/gazebo-classic/sitl_gazebo-classic/models"


@unittest.skipUnless(MODELS.is_dir(), "PX4 Gazebo Classic models unavailable")
class TestField(unittest.TestCase):
    def test_iris_line_of_sight(self):
        for offset in ([.108, .0, -.01], [.108, .006, -.012], [.0, .0, -.08]):
            validate_mount(MODELS, "uav1", {"position_flu_m": offset}, 1.3)
        # This mount gave a black frame in Gazebo even though the theoretical FOV was adequate.
        with self.assertRaisesRegex(ValueError, "uav2.*Iris"):
            validate_mount(MODELS, "uav2", {"position_flu_m": [.088, .006, -.012]}, 1.3)

    def test_two_airframes_and_only_expected_boards(self):
        with tempfile.TemporaryDirectory() as tmp:
            run = Path(tmp)
            prepare(run, MODELS, MISSION, MISSION.with_name("simulation.yaml"), PRECISION, CTRL)
            world = ET.parse(run/"dual.world").find("world")
            self.assertEqual(len(world.findall("include[name]")), 2)
            for index in range(2):
                name = "uav%d" % (index+1)
                self.assertIsNotNone(world.find("include[name='%s_home']" % name))
                self.assertIsNotNone(world.find("model[@name='%s_target']" % name))
                model = world.find("model[@name='%s']" % name)
                for kind in ("depth_camera", "iris"):
                    self.assertIsNotNone(model.find("include[uri='model://%s_%s']" % (kind, name)))
                iris = ET.parse(run/"models"/("iris_"+name)/"iris.sdf")
                camera = ET.parse(run/"models"/("depth_camera_"+name)/"depth_camera.sdf")
                self.assertEqual(iris.findtext(".//mavlink_tcp_port"), str(4560+index))
                self.assertEqual(camera.findtext(".//robotNamespace"), "/"+name)
                self.assertEqual(camera.findtext(".//frameName"), name+"/camera_optical_frame")
