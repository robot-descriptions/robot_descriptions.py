# SPDX-License-Identifier: Apache-2.0

"""Git utility functions to clone model repositories."""

import os
import shutil
from contextlib import contextmanager
from contextvars import ContextVar
from typing import Iterator, Optional, Union

import tqdm
from git import (
    GitCommandError,
    InvalidGitRepositoryError,
    NoSuchPathError,
    RemoteProgress,
    Repo,
)

from ._repositories import REPOSITORIES

_DESCRIPTION_COMMIT: ContextVar[Optional[str]] = ContextVar(
    "robot_description_commit", default=None
)


@contextmanager
def description_commit(commit: Optional[str]) -> Iterator[None]:
    """Check out a given commit in robot descriptions cloned in this context.

    The commit only applies to the current thread or asyncio task, so that
    concurrent loads at different commits do not interfere with each other.

    Args:
        commit: Commit to check out in calls to :func:`clone_to_cache` made
            within the context, taking precedence over their ``commit``
            argument. If ``None``, those calls are left unchanged.
    """
    token = _DESCRIPTION_COMMIT.set(commit)
    try:
        yield
    finally:
        _DESCRIPTION_COMMIT.reset(token)


class CloneProgressBar(RemoteProgress):
    """Progress bar when cloning."""

    def __init__(self):
        """Initialize progress bar."""
        super().__init__()
        self.progress = tqdm.tqdm()

    def update(
        self,
        op_code: int,
        cur_count: Union[str, float],
        max_count: Union[str, float, None] = None,
        message: str = "",
    ) -> None:
        """Update progress bar.

        Args:
            op_code: Integer that can be compared against Operation IDs and
                stage IDs.
            cur_count: Current item count.
            max_count: Maximum item count, or `None` if there is none.
            message: Unused here.
        """
        self.progress.total = max_count
        self.progress.n = cur_count
        self.progress.refresh()


def _is_hexsha(revision: str) -> bool:
    """Return whether a revision is a full 40-character hex SHA.

    Args:
        revision: String representing a git object (commit, tag object,
         tree, blob).
    """
    if len(revision) == 40:
        try:
            int(revision, 16)
            return True
        except ValueError:
            pass
    return False


def _tag_refspec_for_revision(revision: str) -> str:
    """Return a tag fetch refspec that materializes a local tag name.

    Args:
        revision: String revision which is presumed to be a tag name.
    """
    return f"refs/tags/{revision}:refs/tags/{revision}"


def _is_missing_remote_ref(error: GitCommandError) -> bool:
    """Return whether git fetch failed because a remote ref does not exist."""
    return "couldn't find remote ref" in str(error)


def _fetch_revision_shallow(
    remote,
    revision: str,
    progress: Optional[RemoteProgress] = None,
) -> None:
    """Fetch a revision with depth 1.

    Args:
        remote: Handle to a remote git repository.
        revision: String representing a git object (commit, tag name,
        tree, blob).
        progress: Optional callback for fetch progress updates.
    """
    fetch_kwargs: dict[str, Union[int, RemoteProgress]] = {"depth": 1}
    if progress is not None:
        fetch_kwargs["progress"] = progress

    if _is_hexsha(revision):
        remote.fetch(revision, **fetch_kwargs)
        return

    tag_refspec = _tag_refspec_for_revision(revision)
    # Try fetching as a tag refspec first so a tag name is materialized
    # locally and can be checked out by name.
    try:
        remote.fetch(tag_refspec, **fetch_kwargs)
    except GitCommandError as error:
        if _is_missing_remote_ref(error):
            # If that specific tag ref is missing remotely, it probably wasn't
            # a tag! Or maybe the tag got deleted. Try fetching the revision
            # directly (e.g., branch or other rev).
            remote.fetch(revision, **fetch_kwargs)
            return
        # Could've been a network failure or other problem. Reraise
        raise


def _is_head_at_revision(repo: Repo, revision: str) -> bool:
    """Return whether HEAD already resolves to the requested revision.

    Args:
        repo: Handle to a working copy of the git repository.
        revision: String representing a git object (commit, tag name,
        tree, blob)
    """
    try:
        requested = repo.git.rev_parse(revision).strip()
        head = repo.git.rev_parse("HEAD").strip()
    except GitCommandError:
        return False
    return requested == head


def clone_to_directory(
    repo_url: str,
    target_dir: str,
    commit: Optional[str] = None,
) -> Repo:
    """Clone a git repository to a designated directory.

    Args:
        repo_url: URL to the git repository to clone.
        target_dir: Directory to clone the repository to.
        commit: Optional commit to check out after cloning.

    Returns:
        Cloned git repository.
    """
    clone = None
    if os.path.exists(target_dir):
        try:
            clone = Repo(target_dir)
        except InvalidGitRepositoryError:
            print(f"Repository at {target_dir} is invalid, recreating it...")
            shutil.rmtree(target_dir)
            clone = None

    if clone is None:
        print(f"Cloning {repo_url}...")
        progress_bar = CloneProgressBar()
        if commit is not None:
            os.makedirs(target_dir, exist_ok=True)
            clone = Repo.init(target_dir)
            origin = clone.create_remote("origin", repo_url)
            _fetch_revision_shallow(origin, commit, progress=progress_bar)
        else:
            clone = Repo.clone_from(
                repo_url,
                target_dir,
                progress=progress_bar.update,
            )

    if commit is not None and not _is_head_at_revision(clone, commit):
        try:
            clone.git.checkout(commit)
        except GitCommandError:
            print(
                f"Commit {commit} not found, "
                "let's fetch origin and try again..."
            )
            _fetch_revision_shallow(clone.remote("origin"), commit)
            clone.git.checkout(commit)
            print(f"Found commit {commit} successfully!")

    return clone


def clone_to_cache(description_name: str, commit: Optional[str] = None) -> str:
    """Get a local working directory cloned from a remote git repository.

    Args:
        description_name: Name of the robot description to clone.
        commit: If provided, checkout that specific commit of the description.

    Returns:
        Path to the resulting local working directory.

    Notes:
        By default, robot descriptions are cached to
        `~/.cache/robot_descriptions`. This behavior can be overriden by
        setting the `ROBOT_DESCRIPTIONS_CACHE` environment variable to an
        alternative path.

        Within a :func:`description_commit` context, the commit of that
        context takes precedence over the ``commit`` argument.
    """
    try:
        repository = REPOSITORIES[description_name]
    except KeyError as exn:
        raise ImportError(f"Unknown description: {description_name}") from exn

    scoped_commit = _DESCRIPTION_COMMIT.get()
    if scoped_commit is not None:
        commit = scoped_commit

    cache_dir = os.path.expanduser(
        os.environ.get(
            "ROBOT_DESCRIPTIONS_CACHE",
            "~/.cache/robot_descriptions",
        )
    )

    cache_path = repository.cache_path
    if commit is not None:
        # Requirement: the last directory in the cache path is named after the
        # package, so that package:// URIs work in frameworks that resolve
        # them via directories. A cache path may have sub-directories, e.g.
        # "tron1_robot_description/robot_description", in which case the last
        # one is the package name.
        package_dir = os.path.basename(cache_path)
        cache_path = f"{cache_path}-{commit}/{package_dir}"
    target_dir = os.path.join(cache_dir, cache_path)
    clone = clone_to_directory(
        repository.url,
        target_dir,
        commit=repository.commit if commit is None else commit,
    )
    return str(clone.working_dir)


def get_head_sha(path: str) -> Optional[str]:
    """Return the HEAD commit SHA of the git repo at ``path``, or ``None``.

    Args:
        path: Path to a git working directory.

    Returns:
         HEAD commit SHA of the git repository, or ``None`` when ``path`` is
         not inside a git repo or has no commits.
    """
    try:
        return Repo(path, search_parent_directories=True).head.commit.hexsha
    except (InvalidGitRepositoryError, NoSuchPathError, ValueError):
        return None


def clear_cache() -> None:
    """Clears the local cache where robot descriptions are stored."""
    cache_dir = os.path.expanduser(
        os.environ.get(
            "ROBOT_DESCRIPTIONS_CACHE",
            "~/.cache/robot_descriptions",
        )
    )
    shutil.rmtree(cache_dir, ignore_errors=True)
