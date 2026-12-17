# SPDX-License-Identifier: Apache-2.0

"""Unit tests for the viser visualizer."""

import types
import unittest
from unittest.mock import patch
from xml.etree import ElementTree

import numpy as np
import viser
from viser.extras import ViserUrdf

from robot_descriptions._descriptions import DESCRIPTIONS
from robot_descriptions.loaders import viser as viser_loader
from robot_descriptions.loaders.viser import (
    load_robot_description,
    show_robot_description,
)

UPKIE_DESCRIPTION_COMMIT = "98502d5b175c3d6b60b3cf475b7eeef9fd290c43"

SRDF = """<?xml version="1.0"?>
<robot name="test_robot">
  <group name="arm">
    <chain base_link="base" tip_link="tool"/>
  </group>
  <group name="gripper">
    <link name="finger"/>
    <joint name="finger_joint"/>
  </group>
  <group_state name="home" group="arm">
    <joint name="joint1" value="0.5"/>
  </group_state>
  <end_effector name="hand" parent_link="tool" group="gripper"/>
  <virtual_joint name="world_joint" type="fixed"
                 parent_frame="world" child_link="base"/>
  <disable_collisions link1="base" link2="link1" reason="Adjacent"/>
  <disable_collisions link1="link1" link2="link2" reason="Adjacent"/>
  <disable_collisions link1="base" link2="tool" reason="Never"/>
  <link_sphere_approximation link="link1">
    <sphere center="0 0 0.1" radius="0.05"/>
    <sphere center="0 0" radius="0.05"/>
    <sphere center="0 0 0.2" radius="0"/>
    <sphere center="a b c" radius="0.05"/>
  </link_sphere_approximation>
  <link_sphere_approximation link="">
    <sphere center="0 0 0" radius="0.1"/>
  </link_sphere_approximation>
</robot>
"""


class _NonBlockingEvent:
    """Stand-in for ``threading.Event`` whose ``wait`` returns immediately."""

    def wait(self, timeout=None) -> bool:
        return True


class TestViser(unittest.TestCase):
    """Check the viser visualizer."""

    def setUp(self):
        """Parse the test SRDF."""
        self.srdf_root = ElementTree.fromstring(SRDF)

    def test_srdf_summary(self):
        """Check that the summary counts SRDF elements and skips zeros."""
        summary = viser_loader._srdf_summary(self.srdf_root)
        self.assertIn("2 groups", summary)
        self.assertIn("3 disabled pairs", summary)
        self.assertNotIn("passive joint", summary)

    def test_group_details(self):
        """Check that group details list only non-empty sections."""
        arm, gripper = self.srdf_root.findall("group")
        arm_details = viser_loader._group_details(arm)
        self.assertEqual(arm_details, "Chains:\n- `base -> tool`")
        details = viser_loader._group_details(
            gripper, self.srdf_root.findall("end_effector")
        )
        self.assertIn("Joints:\n- `finger_joint`", details)
        self.assertIn("Links:\n- `finger`", details)
        self.assertIn("End effectors:\n- `hand (on tool)`", details)
        self.assertNotIn("Subgroups", details)

    def test_group_details_empty(self):
        """Check the placeholder for a group without contents."""
        group = ElementTree.fromstring("<group name='empty'/>")
        self.assertEqual(viser_loader._group_details(group), "_Empty group_")

    def test_group_controls(self):
        """Check that group state controls follow the selected group."""
        server = viser.ViserServer(port=8765, verbose=False)
        try:
            group, state, apply = viser_loader._add_group_controls(
                server, self.srdf_root, ("joint1",), [], lambda _: None
            )
            self.assertEqual(state.options, ("home",))
            self.assertFalse(state.disabled or apply.disabled)
            group.value = "gripper"
            self.assertTrue(state.disabled and apply.disabled)
            group.value = "arm"
            self.assertFalse(state.disabled or apply.disabled)
        finally:
            server.stop()

    def test_state_configuration(self):
        """Check that a group state sets only the joints it names."""
        home = self.srdf_root.find("group_state")
        config = viser_loader._state_configuration(
            home, ("joint0", "joint1"), np.array([0.2, 0.0])
        )
        np.testing.assert_allclose(config, [0.2, 0.5])

    def test_disabled_collision_details(self):
        """Check that disabled collision pairs are grouped by reason."""
        details = viser_loader._disabled_collision_details(self.srdf_root)
        lines = details.splitlines()
        self.assertEqual(lines[0], "Adjacent")
        self.assertIn("- `base` - `link1`", lines)
        self.assertIn("- `link1` - `link2`", lines)
        self.assertIn("Never", lines)
        self.assertIn("- `base` - `tool`", lines)

    def test_disabled_collision_details_empty(self):
        """Check the placeholder when no collisions are disabled."""
        root = ElementTree.fromstring("<robot name='empty'/>")
        self.assertEqual(
            viser_loader._disabled_collision_details(root), "_None_"
        )

    def test_parse_link_sphere_approximations_skips_invalid(self):
        """Check that only valid collision spheres are parsed."""
        spheres = viser_loader._parse_link_sphere_approximations(
            self.srdf_root
        )
        self.assertEqual(len(spheres), 1)
        link_name, center, radius = spheres[0]
        self.assertEqual(link_name, "link1")
        np.testing.assert_allclose(center, [0.0, 0.0, 0.1])
        self.assertAlmostEqual(radius, 0.05)

    @patch("robot_descriptions.loaders.viser.import_module")
    def test_rejects_non_urdf_description(self, import_module_mock):
        """Check that descriptions without a URDF are rejected."""
        import_module_mock.return_value = types.SimpleNamespace(
            __name__="robot_descriptions.test_mj_description",
            MJCF_PATH="/tmp/test.xml",
        )
        with self.assertRaises(ValueError):
            show_robot_description("test_mj_description")
        with self.assertRaises(ValueError):
            load_robot_description("test_mj_description", server=None)

    @patch("robot_descriptions.loaders.viser.ViserUrdf")
    @patch("robot_descriptions.loaders.viser._load_yourdfpy")
    @patch("robot_descriptions.loaders.viser.import_module")
    def test_forwards_arguments(
        self, import_module_mock, load_yourdfpy_mock, viser_urdf_mock
    ):
        """Check that loader arguments reach yourdfpy and ViserUrdf."""
        import_module_mock.return_value = types.SimpleNamespace(
            URDF_PATH="/tmp/test.urdf",
            PACKAGE_PATH="/tmp/pkg",
        )
        server = object()

        robot = load_robot_description(
            "test_description",
            server,
            commit="abc123",
            xacro_args={"hand": "false"},
            root_node_name="/my_robot",
        )

        load_yourdfpy_mock.assert_called_once_with(
            "test_description",
            commit="abc123",
            xacro_args={"hand": "false"},
            load_meshes=True,
            build_scene_graph=True,
            load_collision_meshes=False,
            build_collision_scene_graph=False,
        )
        viser_urdf_mock.assert_called_once_with(
            server,
            urdf_or_path=load_yourdfpy_mock.return_value,
            load_meshes=True,
            load_collision_meshes=False,
            root_node_name="/my_robot",
        )
        self.assertIs(robot, viser_urdf_mock.return_value)

    def test_load_robot_description(self):
        """Load a description at a given commit into a viser server."""
        server = viser.ViserServer(port=8765, verbose=False)
        try:
            robot = load_robot_description(
                "upkie_description",
                server,
                commit=UPKIE_DESCRIPTION_COMMIT,
            )
            self.assertIsInstance(robot, ViserUrdf)
            nb_joints = len(robot.get_actuated_joint_names())
            self.assertGreater(nb_joints, 0)
            robot.update_cfg(np.zeros(nb_joints))
        finally:
            server.stop()

    @staticmethod
    def get_test_for_description(description: str):
        """Get test function for a given description.

        Args:
            description: Name of the description.

        Returns:
            Test function that builds the full viser scene and GUI for that
            description, then stops the server.
        """

        def test(self):
            servers = []

            class RecordingServer(viser.ViserServer):
                def __init__(self, *args, **kwargs):
                    super().__init__(*args, **kwargs)
                    servers.append(self)

            with (
                patch.object(viser, "ViserServer", RecordingServer),
                patch.object(
                    viser_loader,
                    "threading",
                    types.SimpleNamespace(Event=_NonBlockingEvent),
                ),
            ):
                try:
                    show_robot_description(description, port=8765)
                finally:
                    for server in servers:
                        server.stop()
            self.assertEqual(len(servers), 1)

        return test


for name, description in DESCRIPTIONS.items():
    if description.has_urdf and description.has_srdf:
        setattr(
            TestViser,
            f"test_{name}",
            TestViser.get_test_for_description(name),
        )
