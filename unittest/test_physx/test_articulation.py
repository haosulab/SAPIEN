import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np
import sapien
from common import pose_equal, rand_pose


class TestArticulation(unittest.TestCase):
    def test_drive(self):
        scene = sapien.Scene()
        loader = scene.create_urdf_loader()
        robot = loader.load(str(Path(".") / "assets" / "movo_simple.urdf"))

        q = [
            -0.3283431,
            0.39793425,
            -0.81116733,
            0.14926876,
            -0.67020133,
            -0.17215485,
            -0.6565735,
            0.84940983,
            0.40675576,
            0.73837611,
            -0.93073463,
            -0.7414073,
            0.71490287,
        ]
        for j, v in zip(robot.get_active_joints(), q):
            j.set_drive_velocity_target(v)
        self.assertTrue(
            np.allclose(
                [j.get_drive_velocity_target()[0] for j in robot.get_active_joints()], q
            )
        )

        for j, v in zip(robot.get_active_joints(), q):
            j.set_drive_target(v)
        self.assertTrue(
            np.allclose([j.get_drive_target()[0] for j in robot.get_active_joints()], q)
        )

        for j, v in zip(robot.get_active_joints(), q):
            props = (
                float(np.random.rand()),
                float(np.random.rand()),
                float(np.random.rand()),
                np.random.choice(["force", "acceleration"]),
            )
            j.set_drive_properties(*props)
            for a, b in zip(
                [j.stiffness, j.damping, j.force_limit, j.drive_mode], props
            ):
                self.assertAlmostEqual(a, b)

    def test_urdf_loader(self):
        scene = sapien.Scene()
        loader = scene.create_urdf_loader()
        robot = loader.load(str(Path(".") / "assets" / "movo_simple.urdf"))

        q = [0.1, 0.1, 0.1, 0.2, 0.2, 0.2, 0.2, 0.2, 0.2, 0.2, 0.3, 0.4, 0.5]
        robot.set_qpos(q)
        self.assertTrue(np.allclose(robot.get_qpos(), q))

        q = [0.1, 0.1, 0.1, 0.2, 0.2, 0.2, 0.2, 0.2, 0.2, 0.2, 0.3, 0.4, 0.5]
        robot.set_qvel(q)
        self.assertTrue(np.allclose(robot.get_qvel(), q))

        q = [0.1, 0.1, 0.1, 0.2, 0.2, 0.2, 0.2, 0.2, 0.2, 0.2, 0.3, 0.4, 0.5]
        robot.set_qf(q)
        self.assertTrue(np.allclose(robot.get_qf(), q))

    def test_urdf_loader_utf8(self):
        scene = sapien.Scene()
        loader = scene.create_urdf_loader()
        assets = Path(__file__).resolve().parent.parent / "assets"

        with tempfile.TemporaryDirectory() as tmpdir:
            tmpdir = Path(tmpdir)
            urdf_path = tmpdir / "movo_utf8.urdf"
            srdf_path = tmpdir / "movo_utf8.srdf"

            urdf = (assets / "movo_simple.urdf").read_text(encoding="utf-8")
            urdf_path.write_text(
                urdf.replace(
                    "<robot",
                    "<!-- UTF-8 注释: 非 ASCII 字符 -->\n<robot",
                    1,
                ),
                encoding="utf-8",
            )
            srdf_path.write_text(
                '<?xml version="1.0"?>\n'
                "<!-- UTF-8 注释: 非 ASCII 字符 -->\n"
                '<robot name="movo">\n'
                '  <disable_collisions link1="base_link" '
                'link2="base_chassis_link" reason="Default"/>\n'
                "</robot>\n",
                encoding="utf-8",
            )

            articulation_builders, _, _ = loader.parse(
                str(urdf_path), str(srdf_path)
            )
            self.assertEqual(len(articulation_builders), 1)
            self.assertEqual(
                loader.ignore_pairs,
                [{"base_link", "base_chassis_link"}],
            )

            # Force a non-UTF-8 default encoding so this test fails before the
            # fix even when the test runner itself uses UTF-8.
            env = os.environ.copy()
            env["PYTHONUTF8"] = "0"
            env["PYTHONCOERCECLOCALE"] = "0"
            env["LC_ALL"] = "C"
            env["LANG"] = "C"
            env["PYTHONIOENCODING"] = "utf-8"
            child_code = (
                "import sys\n"
                "import sapien\n"
                "urdf_path, srdf_path = sys.argv[1:3]\n"
                "scene = sapien.Scene()\n"
                "loader = scene.create_urdf_loader()\n"
                "builders, _, _ = loader.parse(urdf_path, srdf_path)\n"
                "assert len(builders) == 1\n"
                "assert loader.ignore_pairs == "
                "[{'base_link', 'base_chassis_link'}], loader.ignore_pairs\n"
            )
            result = subprocess.run(
                [
                    sys.executable,
                    "-c",
                    child_code,
                    str(urdf_path),
                    str(srdf_path),
                ],
                cwd=Path(__file__).resolve().parent.parent,
                env=env,
                capture_output=True,
                text=True,
                encoding="utf-8",
                errors="replace",
            )
            self.assertEqual(
                result.returncode,
                0,
                f"non-UTF-8 child failed:\nstdout:\n{result.stdout}\n"
                f"stderr:\n{result.stderr}",
            )

    def test_kinematics_dynamics(self):
        scene = sapien.Scene()
        loader = scene.create_urdf_loader()
        robot = loader.load(str(Path(".") / "assets" / "movo_simple.urdf"))

        q = [0.1, 0.1, 0.1, 0.2, 0.2, 0.2, 0.2, 0.2, 0.2, 0.2, 0.3, 0.4, 0.5]
        robot.set_qpos(q)

        model = robot.create_pinocchio_model()
        model.compute_forward_kinematics(q)
        for i, l in enumerate(robot.links):
            self.assertTrue(
                pose_equal(l.pose, model.get_link_pose(i), rtol=1e-5, atol=1e-5)
            )

        self.assertTrue(
            np.allclose(
                model.compute_inverse_dynamics(q, np.zeros_like(q), np.zeros_like(q)),
                robot.compute_passive_force(True, True),
                rtol=1e-5,
                atol=1e-5,
            )
        )

    def test_joint(self):
        scene = sapien.Scene()
        loader = scene.create_urdf_loader()
        robot = loader.load(str(Path(".") / "assets" / "movo_simple.urdf"))

        q = [
            -0.3283431,
            0.39793425,
            -0.81116733,
            0.14926876,
            -0.67020133,
            -0.17215485,
            -0.6565735,
            0.84940983,
            0.40675576,
            0.73837611,
            -0.93073463,
            -0.7414073,
            0.71490287,
        ]
        for j in robot.active_joints:
            j.armature = [10]
            self.assertAlmostEqual(j.armature[0], 10)

        for j in robot.joints:
            self.assertTrue(
                pose_equal(j.global_pose, j.child_link.entity_pose * j.pose_in_child)
            )
