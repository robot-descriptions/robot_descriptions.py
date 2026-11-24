# SPDX-License-Identifier: Apache-2.0

"""Poppy Humanoid description."""

from os import getenv as _getenv
from os import path as _path

from ._cache import clone_to_cache as _clone_to_cache

REPOSITORY_PATH: str = _clone_to_cache(
    "poppy-humanoid",
    commit=_getenv("ROBOT_DESCRIPTION_COMMIT", None),
)

# Meshes are referenced as "package://meshes/...", so we point PACKAGE_PATH
# to the meshes directory for loaders that strip the package name (yourdfpy).
# Loaders that resolve package names use its parent directory instead.
PACKAGE_PATH: str = _path.join(REPOSITORY_PATH, "hardware", "URDF", "meshes")

URDF_PATH: str = _path.join(
    REPOSITORY_PATH, "hardware", "URDF", "robots", "Poppy_Humanoid.URDF"
)
