import tempfile
import unittest
from pathlib import Path

import sapien


class TestURDFMimicScaling(unittest.TestCase):
    def check_mimic_scaling(self, follower_type, reference_type):
        inertial = (
            '<inertial><mass value="1"/>'
            '<inertia ixx="0.05" iyy="0.05" izz="0.05" '
            'ixy="0" ixz="0" iyz="0"/></inertial>'
        )
        for scale in (0.5, 1.0, 2.0):
            for multiplier, offset in ((2.0, 0.1), (-0.5, -0.2), (1.0, 0.0)):
                with self.subTest(scale=scale, multiplier=multiplier, offset=offset):
                    robot_description = f"""<robot name="scaled_mimic">
                        <link name="base">{inertial}</link>
                        <link name="reference_link">{inertial}</link>
                        <link name="follower_link">{inertial}</link>
                        <joint name="reference" type="{reference_type}">
                            <parent link="base"/>
                            <child link="reference_link"/>
                            <axis xyz="1 0 0"/>
                            <limit lower="-2" upper="2" effort="100" velocity="10"/>
                        </joint>
                        <joint name="follower" type="{follower_type}">
                            <parent link="base"/>
                            <child link="follower_link"/>
                            <axis xyz="1 0 0"/>
                            <limit lower="-2" upper="2" effort="100" velocity="10"/>
                            <mimic joint="reference" multiplier="{multiplier}" offset="{offset}"/>
                        </joint>
                    </robot>"""
                    scene = sapien.Scene([sapien.physx.PhysxCpuSystem()])
                    scene.set_timestep(1 / 240)
                    loader = scene.create_urdf_loader()
                    loader.scale = scale
                    with tempfile.TemporaryDirectory() as directory:
                        filename = Path(directory) / "robot.urdf"
                        filename.write_text(robot_description)
                        articulation = loader.load(str(filename))

                    reference_scale = scale if reference_type == "prismatic" else 1.0
                    follower_scale = scale if follower_type == "prismatic" else 1.0
                    reference = articulation.find_joint_by_name("reference")
                    reference.set_drive_properties(1000, 300)
                    reference.set_drive_target(0.15 * reference_scale)
                    for step in range(720):
                        scene.step()

                    positions = dict(
                        zip(
                            [joint.name for joint in articulation.active_joints],
                            articulation.get_qpos(),
                        )
                    )
                    self.assertAlmostEqual(
                        positions["reference"] / reference_scale, 0.15, delta=0.02
                    )
                    self.assertAlmostEqual(
                        positions["follower"] / follower_scale,
                        multiplier * positions["reference"] / reference_scale + offset,
                        delta=1e-4,
                    )

    def test_prismatic_mimics_prismatic(self):
        self.check_mimic_scaling("prismatic", "prismatic")

    def test_prismatic_mimics_revolute(self):
        self.check_mimic_scaling("prismatic", "revolute")

    def test_revolute_mimics_prismatic(self):
        self.check_mimic_scaling("revolute", "prismatic")

    def test_revolute_mimics_revolute(self):
        self.check_mimic_scaling("revolute", "revolute")

    def test_prismatic_mimics_continuous(self):
        self.check_mimic_scaling("prismatic", "continuous")

    def test_continuous_mimics_prismatic(self):
        self.check_mimic_scaling("continuous", "prismatic")


if __name__ == "__main__":
    unittest.main()
