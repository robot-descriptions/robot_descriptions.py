# SPDX-License-Identifier: Apache-2.0

"""Test fixture to check all robot descriptions."""

import os
import sys
import unittest
from importlib import import_module  # type: ignore

import git

from robot_descriptions._descriptions import DESCRIPTIONS
from robot_descriptions._xacro import get_srdf_path, get_urdf_path


class TestDescriptions(unittest.TestCase):
    """Test fixture for all robot descriptions."""

    def test_descriptions_are_sorted(self):
        """Check that the DESCRIPTIONS dictionary keys are sorted."""
        self.assertEqual(list(DESCRIPTIONS), sorted(DESCRIPTIONS))

    def test_all_descriptions(self):
        """Check all robot-description submodules."""
        for name, desc in DESCRIPTIONS.items():
            description = import_module(f"robot_descriptions.{name}")
            self.assertTrue(
                os.path.exists(description.REPOSITORY_PATH),
                f"Path {description.REPOSITORY_PATH} "
                f"does not exist in {description}",
            )
            self.assertTrue(
                os.path.exists(description.PACKAGE_PATH),
                f"Path {description.PACKAGE_PATH} "
                f"does not exist in {description}",
            )
            if desc.has_mjcf:
                self.assertTrue(hasattr(description, "MJCF_PATH"))
                self.assertTrue(
                    os.path.exists(description.MJCF_PATH),
                    f"MJCF path {description.MJCF_PATH} does not exist "
                    f"in {description}",
                )
            if desc.has_urdf:
                self.assertTrue(
                    hasattr(description, "URDF_PATH")
                    or hasattr(description, "XACRO_PATH")
                )
                urdf_path = get_urdf_path(description)
                self.assertTrue(
                    os.path.exists(urdf_path),
                    f"URDF path {urdf_path} does not exist in {description}",
                )
            if desc.has_srdf:
                self.assertTrue(
                    hasattr(description, "SRDF_PATH")
                    or hasattr(description, "SRDF_XACRO_PATH")
                )
                srdf_path = get_srdf_path(description)
                self.assertTrue(
                    os.path.exists(srdf_path),
                    f"SRDF path {srdf_path} does not exist in {description}",
                )

            # Description-specific paths, such as URDF_PATH_LEFT
            for attr, path in vars(description).items():
                if attr.startswith(("MJCF_PATH_", "SRDF_PATH_", "URDF_PATH_")):
                    self.assertTrue(
                        os.path.exists(path),
                        f"{attr} {path} does not exist in {description}",
                    )

            if desc.license_file is not None:
                license_path = os.path.join(
                    description.REPOSITORY_PATH, desc.license_file
                )
                self.assertTrue(
                    os.path.exists(license_path),
                    f"License path {license_path} does not exist "
                    f"in {description}",
                )

    def test_invalid_description_commit(self):
        """Check raised exception on non-existent git repository commit."""
        invalid_commit = "foobar"
        os.environ["ROBOT_DESCRIPTION_COMMIT"] = invalid_commit
        self.assertEqual(os.getenv("ROBOT_DESCRIPTION_COMMIT"), invalid_commit)
        description_name = "robot_descriptions.sigmaban_description"
        with self.assertRaises(git.exc.GitCommandError):
            if description_name in sys.modules:
                del sys.modules[description_name]
            import_module(description_name)
