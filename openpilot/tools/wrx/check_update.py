"""Check a finalized WRX development update before the launcher swaps directories."""
import argparse
import fcntl
import re
import subprocess
from pathlib import Path

PIN = "wrx.madsPandaRevision"


def git(root: Path, *args: str) -> str:
  return subprocess.check_output(["git", "--no-optional-locks", "-C", str(root), *args], text=True).removesuffix("\n")


def require(ok: bool, message: str) -> None:
  if not ok:
    raise ValueError(message)


def checkout(root: Path) -> tuple[str, str, str]:
  require(root.resolve() == root and (root / ".git").is_dir(), f"Expected standalone checkout at {root}")
  require(Path(git(root, "rev-parse", "--absolute-git-dir")).resolve() == root / ".git", f"Shared git directory at {root}")
  require(git(root, "branch", "--show-current") == "wrx-mads", f"Wrong branch at {root}")
  require(not (root / "prebuilt").exists(), f"Prebuilt skips the local build at {root}")
  modules = ("panda", "opendbc_repo")
  for module in modules:
    sub = root / module
    require(Path(git(sub, "rev-parse", "--show-toplevel")).resolve() == sub, f"Missing {sub}")
    require(git(root, "rev-parse", f"HEAD:{module}") == git(sub, "rev-parse", "HEAD"), f"Revision mismatch at {sub}")
    require(not git(sub, "status", "--porcelain", "--ignore-submodules=none"), f"Dirty {sub}")
  require(not git(root, "status", "--porcelain", "--ignore-submodules=none"), f"Dirty {root}")
  return git(root, "rev-parse", "HEAD"), git(root, "rev-parse", "HEAD:panda"), git(root, "rev-parse", "HEAD:opendbc_repo")


def pin(root: Path) -> str:
  try:
    value = git(root, "config", "--local", "--get-all", PIN)
  except subprocess.CalledProcessError as e:
    if e.returncode != 1:
      raise
    raise ValueError(f"No local WRX pin at {root}") from e
  require(bool(re.fullmatch("[0-9a-f]{40}", value)), f"Invalid or multiple WRX pins at {root}")
  return value


def check_update(live: Path, staged: Path, expected: tuple[str, str, str], *, stage_pin: bool = False) -> None:
  require(live != staged and (live / ".overlay_init").is_file() and (staged / ".overlay_consistent").is_file(),
          "Expected installed and finalized update directories")
  require(not (staged.parent / "old_openpilot").exists(), "Previous update still present")
  _, original, _ = checkout(live)
  require(pin(live) == original, "Installed checkout has no matching local WRX development build")
  require(checkout(staged) == expected, "Finalized host, Panda or opendbc differs from the reviewed revisions")
  target = expected[1]
  current = pin(staged)
  # Match the launcher's overlay gate. Even an exact source match will
  # be skipped if the installed repository changed after staging began.
  changed = subprocess.check_output(["find", live / ".git", "-newer", live / ".overlay_init", "-print", "-quit"])
  require(not changed, "Installed Git metadata changed since staging began")
  if current == target:
    return
  require(current == original, "Unexpected pin in finalized update")
  require(stage_pin, f"Finalized pin {current} still selects the previous Panda. Launcher would build without WRX MADS.")
  # Only an existing local opt-in may be carried to the reviewed revision.
  # Changing the live .git would also invalidate the launcher's overlay check.
  config = staged / ".git/config"
  require(config.resolve() == config and not config.samefile(live / ".git/config"), "Shared checkout configuration")
  git(staged, "config", "--local", "--replace-all", PIN, target, f"^{original}$")
  require(pin(staged) == target and pin(live) == original, "Pin verification failed")


def main() -> None:
  parser = argparse.ArgumentParser(description=__doc__)
  for name in ("host", "panda", "opendbc"):
    parser.add_argument(name, help=f"Reviewed full {name} commit ID")
  parser.add_argument("--stage-pin", action="store_true", help="Carry an existing development selection into this finalized update only")
  args = parser.parse_args()
  paths = Path("/data/openpilot"), Path("/data/safe_staging/finalized")
  revisions = args.host, args.panda, args.opendbc
  try:
    if args.stage_pin:
      # Do not race updated while it can replace the finalized directory.
      with Path("/tmp/safe_staging_overlay.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        check_update(*paths, revisions, stage_pin=True)
    else:
      check_update(*paths, revisions)
  except (OSError, ValueError, subprocess.CalledProcessError) as e:
    parser.error(str(e))
  print("WRX development build selection matches the reviewed source revisions.")


if __name__ == "__main__":
  main()
