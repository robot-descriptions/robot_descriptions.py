# SPDX-License-Identifier: Apache-2.0

"""UFACTORY Lite 6 MJCF description."""

from os import getenv as _getenv
from os import path as _path

from ._cache import clone_to_cache as _clone_to_cache

REPOSITORY_PATH: str = _clone_to_cache(
    "mujoco_menagerie",
    commit=_getenv("ROBOT_DESCRIPTION_COMMIT", None),
)

PACKAGE_PATH: str = _path.join(REPOSITORY_PATH, "ufactory_lite6")

MJCF_PATH: str = _path.join(PACKAGE_PATH, "lite6.xml")

# Description-specific paths

MJCF_PATH_GRIPPER_NARROW: str = _path.join(
    PACKAGE_PATH, "lite6_gripper_narrow.xml"
)

MJCF_PATH_GRIPPER_WIDE: str = _path.join(
    PACKAGE_PATH, "lite6_gripper_wide.xml"
)
