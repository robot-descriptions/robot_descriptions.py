# SPDX-License-Identifier: Apache-2.0

import unittest

from robot_descriptions._descriptions import DESCRIPTIONS
from robot_descriptions.loaders.mujoco import load_robot_description


class TestMuJoCo(unittest.TestCase):
    """Check that all MJCF descriptions load properly in MuJoCo."""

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


# The Oli MJCF has commas in two quat attributes, which MuJoCo rejects
BROKEN_UPSTREAM = {"oli_mj_description"}

for name, description in DESCRIPTIONS.items():
    if description.has_mjcf:
        test = TestMuJoCo.get_test_for_description(name)
        if name in BROKEN_UPSTREAM:
            test = unittest.expectedFailure(test)
        setattr(TestMuJoCo, f"test_{name}", test)
