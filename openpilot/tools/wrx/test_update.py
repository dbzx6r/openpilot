import os
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from openpilot.tools.wrx.check_update import PIN, check_update, git, pin


def commit(repo, name):
  (repo / "version").write_text(name)
  git(repo, "add", ".")
  git(repo, "commit", "-qm", name)
  return git(repo, "rev-parse", "HEAD")


def launcher_mode(repo):
  # Run only the launcher's pin selection, substituting a probe for both build calls.
  launcher = (Path(__file__).resolve().parents[3] / "launch_chffrplus.sh").read_text()
  selection = launcher.split("    local wrx_panda\n", 1)[1].split("\n  fi\n", 1)[0]
  probe = 'DIR="$1"\nprobe() { printf "%s" "${WRX_MADS_BUILD:-0}"; }\n'
  return subprocess.check_output(["bash", "-c", probe + selection.replace("./build.py", "probe"), "test", repo], cwd=repo, text=True)


class TestWrxUpdate(unittest.TestCase):
  def setUp(self):
    tmp = Path(self.enterContext(tempfile.TemporaryDirectory(prefix="wrx-update-"))).resolve()
    self.enterContext(patch.dict(os.environ, {"HOME": str(tmp), "PATH": os.environ["PATH"],
                                             "GIT_CONFIG_NOSYSTEM": "1", "GIT_ALLOW_PROTOCOL": "file"}, clear=True))
    self.live, self.staged = tmp / "openpilot", tmp / "finalized"
    git(tmp, "config", "--global", "user.name", "WRX tests")
    git(tmp, "config", "--global", "user.email", "wrx@example.invalid")
    git(tmp, "init", "-qb", "wrx-mads", str(self.live))
    (self.live / ".gitignore").write_text(".overlay_*\n")
    for module in ("panda", "opendbc_repo"):
      git(tmp, "init", "-q", module)
      commit(tmp / module, module)
      git(self.live, "submodule", "add", "-q", str(tmp / module), module)
    self.original = commit(self.live, "installed")
    git(self.live, "config", "--local", PIN, git(self.live, "rev-parse", "HEAD:panda"))
    shutil.copytree(self.live, self.staged)
    panda = commit(self.staged / "panda", "new panda")
    dbc = commit(self.staged / "opendbc_repo", "new opendbc")
    self.reviewed = (commit(self.staged, "finalized"), panda, dbc)
    (self.live / ".overlay_init").touch()
    (self.staged / ".overlay_consistent").touch()

  def configs(self):
    return [(p.stat().st_mtime_ns, p.read_bytes()) for p in (self.live / ".git/config", self.staged / ".git/config")]

  def reject(self, message):
    before = self.configs()
    with self.assertRaisesRegex(ValueError, message):
      check_update(self.live, self.staged, self.reviewed, stage_pin=True)
    self.assertEqual(self.configs(), before)

  def test_carry_pin_only_on_request(self):
    before = self.configs()
    self.assertEqual(launcher_mode(self.live), "1")
    self.assertEqual(launcher_mode(self.staged), "0")
    with self.assertRaisesRegex(ValueError, "previous Panda"):
      check_update(self.live, self.staged, self.reviewed)
    self.assertEqual(self.configs(), before)
    check_update(self.live, self.staged, self.reviewed, stage_pin=True)
    self.assertEqual(pin(self.staged), self.reviewed[1])
    self.assertEqual(launcher_mode(self.staged), "1")
    self.assertEqual(self.configs()[0], before[0])
    after = self.configs()
    for write in (False, True):
      check_update(self.live, self.staged, self.reviewed, stage_pin=write)
      self.assertEqual(self.configs(), after)
    # The launcher skips the swap if any live Git metadata is newer than this marker.
    metadata = self.live / ".git"
    newest = max(p.stat().st_mtime_ns for p in (metadata, *metadata.rglob("*")))
    self.assertLessEqual(newest, (self.live / ".overlay_init").stat().st_mtime_ns)

  def test_missing_duplicate_or_unexpected_pin(self):
    for repo in (self.staged, self.live):
      with self.subTest(repo=repo):
        old = pin(repo)
        git(repo, "config", "--local", "--add", PIN, old)
        self.reject("multiple")
        git(repo, "config", "--local", "--replace-all", PIN, self.original)
        self.reject("Unexpected pin|no matching")
        git(repo, "config", "--local", "--unset-all", PIN)
        before = self.configs()
        with self.assertRaisesRegex(ValueError, "No local WRX pin"):
          check_update(self.live, self.staged, self.reviewed, stage_pin=True)
        self.assertEqual(self.configs(), before)
        git(repo, "config", "--local", PIN, old)

  def test_wrong_reviewed_revisions(self):
    host, panda, dbc = self.reviewed
    for expected in ((self.original, panda, dbc), (host, pin(self.live), dbc), (host, panda, git(self.live, "rev-parse", "HEAD:opendbc_repo"))):
      with self.subTest(expected=expected):
        self.reviewed = expected
        self.reject("reviewed")

  def test_dirty_and_wrong_submodules(self):
    for module in ("panda", "opendbc_repo"):
      with self.subTest(module=module):
        sub = self.staged / module
        (sub / "untracked").touch()
        self.reject("Dirty .*" + module)
        (sub / "untracked").unlink()
        git(sub, "checkout", "-q", "--detach", "HEAD^")
        self.reject("Revision mismatch .*" + module)
        git(sub, "checkout", "-q", git(self.staged, "rev-parse", "HEAD:" + module))

  def test_overlay_markers_and_previous_update(self):
    for marker in (self.live / ".overlay_init", self.staged / ".overlay_consistent"):
      marker.unlink()
      self.reject("directories")
      marker.touch()
    (self.staged.parent / "old_openpilot").mkdir()
    self.reject("Previous update")

  def test_prebuilt_and_branch(self):
    (self.staged / "prebuilt").touch()
    self.reject("Prebuilt")
    (self.staged / "prebuilt").unlink()
    git(self.staged, "branch", "-m", "wrx")
    self.reject("Wrong branch")

  def test_launch_would_skip_modified_checkout(self):
    os.utime(self.live / ".overlay_init", (1, 1))
    self.reject("metadata changed")

  def test_shared_config(self):
    config = self.staged / ".git/config"
    config.unlink()
    config.hardlink_to(self.live / ".git/config")
    self.reject("Shared checkout configuration")
