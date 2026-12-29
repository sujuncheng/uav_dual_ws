"""Exercise a fresh checkout and an existing field profile without touching operator files."""
from contextlib import redirect_stdout
import io
from pathlib import Path
import shutil
import subprocess
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import yaml

from dual_mission import config_paths as paths
from dual_mission.plan import load_run
from precision_vision.model import load_yaml
from scripts.scene import snapshot
from test_plan import CTRL, ROOT


class LocalConfig(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)/"new machine"
        self.local = self.root/"config/local"
        self.site = self.local/"physical"
        self.legacy = self.root/"vehicles/field"
        # Only the script, resolver and tracked templates. No build/devel, ROS or hardware.
        for source in (ROOT/"init_local_config.sh", Path(paths.__file__), paths.DUAL, paths.PRECISION):
            target = self.root/source.relative_to(ROOT)
            target.parent.mkdir(parents=True, exist_ok=True)
            if source.is_dir():
                shutil.copytree(source, target)
            else:
                shutil.copyfile(source, target)
        base = Path(tmp.name)/"custom base"
        ctl = base/"src/uav_ctrl/config/uav_ctrl.yaml"
        ctl.parent.mkdir(parents=True)
        shutil.copyfile(CTRL, ctl)
        self.env = dict(PATH="/usr/bin:/bin", HOME=tmp.name, UAV_BASE_WS=str(base))
        patcher = patch.multiple(paths, LOCAL=self.local, LEGACY=self.legacy)
        patcher.start()
        self.addCleanup(patcher.stop)

    def invoke(self, *args, ok=True):
        result = subprocess.run(["bash", str(self.root/"init_local_config.sh"), *args],
                                cwd=self.root.parent, text=True, env=self.env, timeout=10,
                                capture_output=True)
        self.assertEqual(result.returncode == 0, ok, result.stdout+result.stderr)
        return result.stdout+result.stderr

    def test_no_build_show_is_read_only_and_setup_is_idempotent(self):
        report = self.invoke("--show")
        self.assertIn("src/dual_mission/config/mission.yaml", report)
        self.assertIn("待初始化", report)
        self.assertFalse((self.root/"config").exists())
        self.assertFalse((self.root/"logs").exists())
        self.invoke()
        self.assertEqual(len(list(self.local.rglob("*.yaml"))), 13)
        self.assertFalse(self.site.is_symlink())
        self.assertIs(load_yaml(self.site/"team.yaml")["physical_verified"], False)
        self.assertIn("[0.0, 0.0, 1.3, 0]", (self.site/"mission.yaml").read_text())
        real = load_yaml(self.site/"mission.yaml")
        self.assertNotIn("servo", real["uav1"])
        self.assertNotIn("camera_position_flu_m", real["uav2"])
        self.assertEqual(real["startup_timeout_s"], 180)
        self.assertIn("servo", load_yaml(self.local/"mission.yaml")["uav1"])
        for name in paths.AIRCRAFT:
            self.assertNotIn("camera", load_yaml(self.site/name/"vehicle.yaml"))
            self.assertEqual((self.site/name/"control.yaml").read_bytes(), CTRL.read_bytes())
        self.assertIn(str(self.site/"team.yaml"), self.invoke("--show"))
        file = self.local/"mission.yaml"
        file.write_text("# local edits\n")
        (self.site/"notes.md").write_text("measurements")
        (self.local/"sim_camera.yaml").unlink()
        (self.site/"uav2/vehicle.yaml").unlink()
        originals = {p: (p.read_bytes(), p.stat().st_mtime_ns, p.stat().st_ino)
                     for p in self.local.rglob("*") if p.is_file()}
        self.assertEqual(self.invoke().count("[创建]"), 2)
        for p, metadata in originals.items():
            self.assertEqual(metadata, (p.read_bytes(), p.stat().st_mtime_ns, p.stat().st_ino))
        self.assertEqual(self.invoke().count("[保留]"), 13)

    def test_adopt_regular_site_and_preserve_legacy_path(self):
        self.invoke()
        self.legacy.parent.mkdir()
        self.site.rename(self.legacy)
        file = self.legacy/"uav1/control.yaml"
        file.write_text("measured: 0.11\n")
        previous = file.stat()
        self.assertEqual(paths.physical_folder(), self.legacy)
        self.assertIn("[迁移]", self.invoke())
        self.assertEqual(paths.physical_folder(), self.site)
        self.assertTrue(self.legacy.samefile(self.site))
        self.assertFalse(self.site.is_symlink())
        adopted = self.site/"uav1/control.yaml"
        self.assertEqual(adopted.read_text(), "measured: 0.11\n")
        self.assertEqual(adopted.stat().st_ino, previous.st_ino)
        self.assertNotIn("[迁移]", self.invoke())

    def test_legacy_site_with_external_relative_paths_stays_in_place(self):
        self.invoke()
        self.legacy.parent.mkdir()
        self.site.rename(self.legacy)
        team = load_yaml(self.legacy/"team.yaml")
        team["uav1"]["base_vehicle"] = "../other/airframe"
        (self.legacy/"team.yaml").write_text(yaml.safe_dump(team))
        self.invoke()
        self.assertFalse(self.site.exists())
        self.assertEqual(paths.physical_folder(), self.legacy)
        self.assertFalse(self.legacy.is_symlink())

    def test_malformed_legacy_vehicle_is_reported_before_migration(self):
        self.invoke()
        self.legacy.parent.mkdir()
        self.site.rename(self.legacy)
        file = self.legacy/"team.yaml"
        for settings in ("uav1: null\n", "uav1: {base_vehicle: ''}\n"):
            file.write_text(settings)
            for args in (("--show",), ()):
                output = self.invoke(*args, ok=False)
                self.assertIn("team.yaml", output)
                self.assertIn("uav1", output)
                self.assertNotIn("Traceback", output)
                self.assertFalse(self.site.exists())
                self.assertFalse(self.legacy.is_symlink())
                self.assertEqual(file.read_text(), settings)

    def test_local_site_wins_as_a_unit_without_borrowing_legacy_files(self):
        self.invoke()
        self.legacy.parent.mkdir()
        shutil.copytree(self.site, self.legacy)
        (self.legacy/"uav1/control.yaml").write_text("old_field: true\n")
        (self.site/"uav1/control.yaml").unlink()
        self.assertEqual(paths.physical_folder(), self.site)
        self.assertIn("待初始化 "+str(self.site/"uav1/control.yaml"), self.invoke("--show"))
        self.invoke()
        self.assertEqual((self.site/"uav1/control.yaml").read_bytes(), CTRL.read_bytes())
        self.assertEqual((self.legacy/"uav1/control.yaml").read_text(), "old_field: true\n")

    def test_incomplete_verified_site_does_not_acquire_new_defaults(self):
        self.invoke()
        team = self.site/"team.yaml"
        team.write_text("physical_verified: true\n")
        missing = self.site/"uav1/control.yaml"
        missing.unlink()
        self.assertIn("physical_verified", self.invoke(ok=False))
        self.assertFalse(missing.exists())
        self.assertEqual(team.read_text(), "physical_verified: true\n")

    def test_missing_base_is_actionable(self):
        self.env["UAV_BASE_WS"] += "_missing"
        self.assertIn("UAV_BASE_WS", self.invoke(ok=False))
        self.assertFalse(self.site.exists())

    def test_explicit_local_and_fallback_do_not_mix_fields(self):
        self.invoke()
        override = self.root/"other.yaml"
        override.write_text("bad: []\n")
        local = self.local/"mission.yaml"
        self.assertEqual(paths.sim_sources()["mission.yaml"], local)
        self.assertEqual(paths.sim_sources(override)["mission.yaml"], override)
        self.assertEqual(paths.sim_sources(simulation=override)["simulation.yaml"], override)
        local.unlink()
        self.assertEqual(paths.sim_sources()["mission.yaml"], paths.DUAL/"mission.yaml")
        local.symlink_to("missing.yaml")
        with self.assertRaises(ValueError):
            paths.sim_sources()
        self.assertEqual(paths.sim_sources(override)["mission.yaml"], override)
        self.assertIn("不可用", self.invoke(ok=False))
        self.assertTrue(local.is_symlink())
        local.unlink()
        local.mkdir()
        with self.assertRaises(ValueError):
            paths.sim_sources()

    def test_snapshot_is_self_contained_and_rejects_damaged_input(self):
        self.invoke()
        sim = self.local/"sim.yaml"
        cam = self.local/"sim_camera.yaml"
        custom = self.local/"lens.yaml"
        cam.rename(custom)
        cfg = load_yaml(sim)
        cfg["camera"].update(calibration_file="lens.yaml", fps=18)
        sim.write_text(yaml.safe_dump(cfg))
        self.assertIn(str(custom), self.invoke("--show"))
        landing = self.local/"precision.yaml"
        precision = load_yaml(landing)
        precision["landing"]["handoff_height_m"] = .46
        landing.write_text(yaml.safe_dump(precision))
        run = self.root/"run"
        run.mkdir()
        with redirect_stdout(io.StringIO()):
            snapshot(run, paths.sim_sources(), "wait-start")
        self.assertIs(load_yaml(run/"simulation.yaml")["sim_auto_start"], False)
        self.assertIs(load_yaml(self.local/"simulation.yaml")["sim_auto_start"], True)
        before = load_run(run)
        for file in self.local.glob("*.yaml"):
            file.write_text("broken: [\n")
        cfg, routes, landing = load_run(run)
        self.assertEqual(cfg, before[0])
        self.assertEqual(landing["handoff_height_m"], .46)
        for route in routes.values():
            self.assertEqual(route.vehicle["camera"]["fps"], 18)
            self.assertEqual(Path(route.vehicle["camera"]["calibration_file"]), run/"config/sim_camera.yaml")
        other = self.root/"second"
        other.mkdir()
        with self.assertRaises(yaml.YAMLError):
            snapshot(other, paths.sim_sources())
        (run/"config/precision.yaml").unlink()
        with self.assertRaises(FileNotFoundError):
            load_run(run)

    def test_local_fence_cannot_be_bypassed_by_loading_base_again(self):
        self.invoke()
        file = self.local/"control.yaml"
        ctrl = load_yaml(file)
        ctrl["geofence"]["x_max"] = 1.
        file.write_text(yaml.safe_dump(ctrl))
        run = self.root/"run"
        run.mkdir()
        with redirect_stdout(io.StringIO()):
            snapshot(run, paths.sim_sources())
        with self.assertRaisesRegex(ValueError, "outside controller fence"):
            load_run(run)
