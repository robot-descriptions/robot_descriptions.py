# SPDX-License-Identifier: Apache-2.0

"""Import robot description modules, optionally at a given commit."""

from importlib import import_module
from importlib.util import find_spec, module_from_spec
from types import ModuleType
from typing import Optional

from ._cache import description_commit


def import_description(
    description_name: str, commit: Optional[str] = None
) -> ModuleType:
    """Import a robot description module.

    Args:
        description_name: Name of the robot description.
        commit: If specified, check out that commit from the cloned robot
            description repository. It takes precedence over the
            ``ROBOT_DESCRIPTION_COMMIT`` environment variable.

    Returns:
        Robot description module.

    Notes:
        Without a commit, this is a regular import. With a commit, the
        module is executed into a new module object that is not added to
        ``sys.modules``, so that it neither reuses a module imported earlier
        at another commit nor affects later imports. The commit is scoped to
        the current thread or asyncio task, and the process environment is
        left untouched, so concurrent loads at different commits are safe.
    """
    module_name = f"robot_descriptions.{description_name}"
    if commit is None:
        return import_module(module_name)
    spec = find_spec(module_name)
    if spec is None or spec.loader is None:
        raise ModuleNotFoundError(
            f"No module named '{module_name}'", name=module_name
        )
    module = module_from_spec(spec)
    with description_commit(commit):
        spec.loader.exec_module(module)
    return module
