# SPDX-License-Identifier: Apache-2.0

"""Unit tests for the Yourdfpy loader."""

import os
import tempfile
import types
import unittest
from unittest.mock import patch

import trimesh

from robot_descriptions._descriptions import DESCRIPTIONS
from robot_descriptions.loaders.yourdfpy import load_robot_description


class TestYourdfpy(unittest.TestCase):
    """Check that all URDF descriptions are loaded properly in yourdfpy."""

    @patch("robot_descriptions.loaders.yourdfpy.yourdfpy.URDF.load")
    @patch("robot_descriptions.loaders.yourdfpy.get_package_dirs")
    @patch("robot_descriptions.loaders.yourdfpy.get_urdf_path")
    @patch("robot_descriptions.loaders.yourdfpy.import_module")
    def test_forwards_xacro_args(
        self,
        import_module_mock,
        get_urdf_path_mock,
        get_package_dirs_mock,
        _urdf_load_mock,
    ):
        """Check that Xacro arguments are forwarded."""
        module = types.SimpleNamespace(
            URDF_PATH="/tmp/test.urdf",
            PACKAGE_PATH="/tmp/pkg",
        )
        import_module_mock.return_value = module
        get_urdf_path_mock.return_value = module.URDF_PATH
        get_package_dirs_mock.return_value = [module.PACKAGE_PATH]

        load_robot_description(
            "test_description", xacro_args={"hand": "false"}
        )

        get_urdf_path_mock.assert_called_once_with(
            module, xacro_args={"hand": "false"}
        )

    @patch("robot_descriptions.loaders.yourdfpy.import_module")
    def test_finds_meshes(self, import_module_mock):
        """Check that meshes are found for all kinds of mesh filenames."""
        with tempfile.TemporaryDirectory() as repository_path:
            package_path = os.path.join(repository_path, "test_robot")
            urdf_path = os.path.join(package_path, "urdf", "test.urdf")
            os.makedirs(os.path.dirname(urdf_path))
            for i, mesh_dir in enumerate(
                ("test_robot/meshes", "test_robot/assets", "test_hand/meshes")
            ):
                os.makedirs(os.path.join(repository_path, mesh_dir))
                trimesh.creation.box(extents=[i + 1.0] * 3).export(
                    os.path.join(repository_path, mesh_dir, "link.stl")
                )
            import_module_mock.return_value = types.SimpleNamespace(
                REPOSITORY_PATH=repository_path,
                PACKAGE_PATH=package_path,
                URDF_PATH=urdf_path,
            )

            for filename, expected_size in (
                ("meshes/link.stl", 1.0),
                ("../meshes/link.stl", 1.0),
                ("package://test_robot/meshes/link.stl", 1.0),
                ("package://assets/link.stl", 2.0),
                ("package://test_hand/meshes/link.stl", 3.0),
            ):
                with self.subTest(filename=filename):
                    with open(urdf_path, "w", encoding="utf-8") as urdf_file:
                        urdf_file.write(
                            "<robot name='test'><link name='base'>"
                            "<visual><geometry>"
                            f"<mesh filename='{filename}'/>"
                            "</geometry></visual></link></robot>"
                        )
                    robot = load_robot_description("test_description")
                    self.assertEqual(len(robot.scene.geometry), 1)
                    self.assertAlmostEqual(
                        robot.scene.extents[0], expected_size
                    )

    @staticmethod
    def get_test_for_description(description: str):
        """Get test function for a given description.

        Args:
            description: Name of the description.

        Returns:
            Test function for that description.
        """

        def test(self):
            load_robot_description(description)

        return test


for name, description in DESCRIPTIONS.items():
    if description.has_urdf:
        setattr(
            TestYourdfpy,
            f"test_{name}",
            TestYourdfpy.get_test_for_description(name),
        )
