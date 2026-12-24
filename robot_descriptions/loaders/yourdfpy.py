# SPDX-License-Identifier: Apache-2.0

"""Load a robot description in yourdfpy."""

import os
from functools import partial
from importlib import import_module  # type: ignore
from typing import List, Optional

try:
    import yourdfpy
except ModuleNotFoundError as e:
    raise ModuleNotFoundError(
        "This feature requires 'yourdfpy', "
        "which can be installed by `pip install yourdfpy`"
    ) from e

from .._package_dirs import get_package_dirs
from .._xacro import get_urdf_path


def _find_mesh(fname: str, package_dirs: List[str]) -> str:
    """Find the file that a mesh filename in a URDF refers to.

    Args:
        fname: Mesh filename, either a `package://` URI or a path.
        package_dirs: Package directories, starting with the package path.

    Returns:
        Path to the mesh file, or `fname` if it is not found.
    """
    relative_path = fname.removeprefix("package://")
    for package_dir in package_dirs:
        path = os.path.join(package_dir, relative_path)
        if os.path.isfile(path):
            return path
    return yourdfpy.filename_handler_magic(fname, dir=package_dirs[0])


def load_robot_description(
    description_name: str,
    commit: Optional[str] = None,
    xacro_args: Optional[dict[str, str]] = None,
    **kwargs,
) -> yourdfpy.URDF:
    """Load a robot description in yourdfpy.

    Args:
        description_name: Name of the robot description.
        commit: If specified, check out that commit from the cloned robot
            description repository.
        xacro_args: Optional Xacro arguments overriding the module defaults
            when loading a Xacro-backed description.
        kwargs: arguments passed to yourdfpy.URDF.load function, including:
            build_scene_graph: Whether to build a scene graph from visual
                elements.
            build_collision_scene_graph: Whether to build a scene graph from
                collision elements.
            load_meshes: Whether to load the meshes for the visual elements.
            load_collision_meshes: Whether to load the meshes for the collision
                elements.

    Returns:
        Robot model for yourdfpy.
    """
    if commit is not None:  # technical debt, see #31
        os.environ["ROBOT_DESCRIPTION_COMMIT"] = commit
    module = import_module(f"robot_descriptions.{description_name}")
    if commit is not None:
        os.environ.pop("ROBOT_DESCRIPTION_COMMIT", None)
    if not hasattr(module, "URDF_PATH") and not hasattr(module, "XACRO_PATH"):
        raise ValueError(f"{description_name} is not a URDF/Xacro description")
    urdf_path = get_urdf_path(module, xacro_args=xacro_args)

    kwargs.setdefault(
        "filename_handler",
        partial(_find_mesh, package_dirs=get_package_dirs(module)),
    )
    return yourdfpy.URDF.load(urdf_path, **kwargs)
