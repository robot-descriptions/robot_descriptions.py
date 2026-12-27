# SPDX-License-Identifier: Apache-2.0

"""Barkour v0 MJCF description."""

from os import getenv as _getenv
from os import path as _path

from ._cache import clone_to_cache as _clone_to_cache

REPOSITORY_PATH: str = _clone_to_cache(
    "mujoco_menagerie",
    commit=_getenv("ROBOT_DESCRIPTION_COMMIT", None),
)

PACKAGE_PATH: str = _path.join(REPOSITORY_PATH, "google_barkour_v0")

MJCF_PATH: str = _path.join(PACKAGE_PATH, "barkour_v0.xml")
