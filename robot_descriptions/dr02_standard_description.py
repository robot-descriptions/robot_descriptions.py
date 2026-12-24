# SPDX-License-Identifier: Apache-2.0

"""DR02 Standard description."""

from os import getenv as _getenv
from os import path as _path

from ._cache import clone_to_cache as _clone_to_cache

REPOSITORY_PATH: str = _clone_to_cache(
    "deep_robotics_model",
    commit=_getenv("ROBOT_DESCRIPTION_COMMIT", None),
)

PACKAGE_PATH: str = _path.join(REPOSITORY_PATH, "DR02", "urdf", "standard")

URDF_PATH: str = _path.join(PACKAGE_PATH, "DR02-std.urdf")
