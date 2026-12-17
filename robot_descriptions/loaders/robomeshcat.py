# SPDX-License-Identifier: Apache-2.0

"""Load a robot description in `RoboMeshCat`_.

.. _RoboMeshCat: https://github.com/petrikvladimir/RoboMeshCat
"""

from typing import Optional

import robomeshcat

from .._import import import_description
from .._xacro import get_urdf_path
from .pinocchio import get_package_dirs


def load_robot_description(
    description_name: str,
    commit: Optional[str] = None,
    xacro_args: Optional[dict[str, str]] = None,
) -> robomeshcat.Robot:
    """Load a robot description in RoboMeshCat.

    Args:
        description_name: Name of the robot description.
        commit: If specified, check out that commit from the cloned robot
            description repository.
        xacro_args: Optional Xacro arguments overriding the module defaults
            when loading a Xacro-backed description.

    Returns:
        Robot model for RoboMeshCat.
    """
    module = import_description(description_name, commit)
    if not hasattr(module, "URDF_PATH") and not hasattr(module, "XACRO_PATH"):
        raise ValueError(f"{description_name} is not a URDF/Xacro description")
    urdf_path = get_urdf_path(module, xacro_args=xacro_args)
    robot = robomeshcat.Robot(
        urdf_path=urdf_path,
        mesh_folder_path=get_package_dirs(module),
    )
    return robot
