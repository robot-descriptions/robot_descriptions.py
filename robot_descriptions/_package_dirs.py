# SPDX-License-Identifier: Apache-2.0

import os.path
from typing import List

from ._xacro import get_urdf_path


def get_package_dirs(module, urdf_path: str | None = None) -> List[str]:
    """Get package directories for a given module.

    Args:
        module: Robot description module.
        urdf_path: Already resolved URDF, including any Xacro overrides.

    Returns:
        Package directories.
    """
    package_dirs = [
        module.PACKAGE_PATH,
        module.REPOSITORY_PATH,
        os.path.dirname(module.PACKAGE_PATH),
        os.path.dirname(module.REPOSITORY_PATH),
    ]
    if urdf_path is None and (
        hasattr(module, "URDF_PATH") or hasattr(module, "XACRO_PATH")
    ):
        urdf_path = get_urdf_path(module)
    if urdf_path is not None:
        package_dirs.append(os.path.dirname(urdf_path))
    return package_dirs
