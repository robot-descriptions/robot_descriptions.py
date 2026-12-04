# SPDX-License-Identifier: Apache-2.0

import os
import sys
import tempfile
import threading
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from robot_descriptions._cache import clone_to_cache, description_commit
from robot_descriptions._import import import_description

MODULE_NAME = "robot_descriptions.upkie_description"


def fake_clone_to_directory(repo_url, target_dir, commit=None):
    """Stand-in for clone_to_directory that never touches the network."""
    return SimpleNamespace(working_dir=target_dir)


class TestImportDescription(unittest.TestCase):
    def setUp(self):
        self.cache_dir = tempfile.TemporaryDirectory()
        patches = [
            patch(
                "robot_descriptions._cache.clone_to_directory",
                side_effect=fake_clone_to_directory,
            ),
            patch.dict(
                os.environ, {"ROBOT_DESCRIPTIONS_CACHE": self.cache_dir.name}
            ),
            patch.dict(sys.modules),
        ]
        for p in patches:
            p.start()
            self.addCleanup(p.stop)
        self.addCleanup(self.cache_dir.cleanup)
        os.environ.pop("ROBOT_DESCRIPTION_COMMIT", None)
        sys.modules.pop(MODULE_NAME, None)

    def test_import_without_commit(self):
        module = import_description("upkie_description")
        self.assertIs(module, sys.modules[MODULE_NAME])
        self.assertTrue(module.REPOSITORY_PATH.endswith("upkie_description"))

    def test_import_at_commit(self):
        module = import_description("upkie_description", commit="abc")
        self.assertIn("upkie_description-abc", module.REPOSITORY_PATH)
        self.assertNotIn("ROBOT_DESCRIPTION_COMMIT", os.environ)
        self.assertNotIn(MODULE_NAME, sys.modules)

    def test_commit_after_regular_import(self):
        """A commit applies even if the module was imported before."""
        import_description("upkie_description")
        module = import_description("upkie_description", commit="abc")
        self.assertIn("upkie_description-abc", module.REPOSITORY_PATH)
        default = import_description("upkie_description")
        self.assertNotIn("-abc", default.REPOSITORY_PATH)

    def test_commit_overrides_environment_variable(self):
        os.environ["ROBOT_DESCRIPTION_COMMIT"] = "from_env"
        module = import_description("upkie_description", commit="abc")
        self.assertIn("upkie_description-abc", module.REPOSITORY_PATH)
        self.assertEqual(os.environ["ROBOT_DESCRIPTION_COMMIT"], "from_env")

    def test_environment_variable_without_commit(self):
        os.environ["ROBOT_DESCRIPTION_COMMIT"] = "from_env"
        module = import_description("upkie_description")
        self.assertIn("upkie_description-from_env", module.REPOSITORY_PATH)

    def test_unknown_description(self):
        with self.assertRaises(ModuleNotFoundError):
            import_description("no_such_description", commit="abc")

    def test_commit_reset_after_error(self):
        with self.assertRaises(RuntimeError):
            with description_commit("abc"):
                raise RuntimeError
        path = clone_to_cache("upkie_description")
        self.assertNotIn("-abc", path)

    def test_concurrent_imports_at_different_commits(self):
        """Threads loading the same description at different commits."""
        commits = ["commit_a", "commit_b", "commit_c", "commit_d"]
        barrier = threading.Barrier(len(commits))

        def clone_after_barrier(repo_url, target_dir, commit=None):
            # Every thread is inside its import before any of them clones.
            barrier.wait(timeout=10.0)
            return fake_clone_to_directory(repo_url, target_dir, commit)

        paths = {}

        def load(commit):
            module = import_description("upkie_description", commit=commit)
            paths[commit] = module.REPOSITORY_PATH

        with patch(
            "robot_descriptions._cache.clone_to_directory",
            side_effect=clone_after_barrier,
        ):
            threads = [
                threading.Thread(target=load, args=(commit,))
                for commit in commits
            ]
            for thread in threads:
                thread.start()
            for thread in threads:
                thread.join()

        self.assertEqual(set(paths), set(commits))
        for commit, path in paths.items():
            self.assertIn(f"upkie_description-{commit}", path)
        self.assertNotIn("ROBOT_DESCRIPTION_COMMIT", os.environ)


if __name__ == "__main__":
    unittest.main()
