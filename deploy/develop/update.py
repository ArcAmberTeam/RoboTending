#!/usr/bin/env python3
"""Synchronize the station's desktop to the latest verified develop deployment."""

import json
import os
from pathlib import Path
import re
import subprocess
import sys
from tempfile import TemporaryDirectory
from urllib.request import Request, urlopen


REPOSITORY = "ArcAmberTeam/RoboTending"
ORIGIN = f"https://github.com/{REPOSITORY}.git"
DEPLOYMENTS = f"https://api.github.com/repos/{REPOSITORY}/deployments?environment=development&task=deploy-desktop&per_page=1"


def git(directory, *args):
    env = {**os.environ, "GIT_TERMINAL_PROMPT": "0"}
    result = subprocess.run(["git", "-c", "core.hooksPath=/dev/null", *args], cwd=directory,
                            env=env, check=True, stdout=subprocess.PIPE, text=True)
    return result.stdout.strip()


def verified_sha():
    request = Request(DEPLOYMENTS, headers={"Accept": "application/vnd.github+json",
                                           "User-Agent": "RoboTending-desktop"})
    with urlopen(request, timeout=20) as response:
        records = json.load(response)
    if not records:
        return None
    deployment = records[0]
    sha = deployment["sha"]
    if (deployment["creator"]["login"] != "github-actions[bot]" or
            deployment["task"] != "deploy-desktop" or deployment["environment"] != "development" or
            not re.fullmatch("[a-f0-9]{40}", sha) or deployment["ref"] not in (sha, "develop")):
        raise ValueError("Unexpected deployment publisher, target or revision")
    return sha


def desktop():
    try:
        path = Path(subprocess.check_output(["xdg-user-dir", "DESKTOP"], text=True).strip())
    except (FileNotFoundError, subprocess.CalledProcessError):
        path = Path.home() / "Desktop"
    return path if path.is_absolute() and path != Path.home() else Path.home() / "Desktop"


def synchronize(target, sha, origin=ORIGIN):
    target = Path(target)
    if target.is_symlink():
        raise ValueError(f"Destination is a symbolic link: {target}")
    if not target.exists() or (target.is_dir() and not any(target.iterdir())):
        target.parent.mkdir(parents=True, exist_ok=True)
        with TemporaryDirectory(prefix=".robotending-", dir=target.parent) as temporary:
            staged = Path(temporary) / "checkout"
            git(temporary, "clone", "--quiet", "--single-branch", "--branch", "develop", "--", origin, str(staged))
            if git(staged, "rev-parse", "HEAD") != sha:
                return False
            # POSIX rename replaces only an empty directory; a concurrent user's files are preserved.
            staged.rename(target)
        return True
    if not (target / ".git").exists() or Path(git(target, "rev-parse", "--show-toplevel")).resolve() != target.resolve():
        raise ValueError(f"Destination already contains other files: {target}")
    if git(target, "remote", "get-url", "origin") != origin or git(target, "branch", "--show-current") != "develop":
        raise ValueError("The destination must be a develop checkout from the configured repository")
    if git(target, "status", "--porcelain", "--untracked-files=no"):
        raise ValueError("The desktop checkout has tracked local changes")
    if git(target, "rev-parse", "HEAD") == sha:
        return True
    git(target, "fetch", "--quiet", "--no-tags", "origin", "refs/heads/develop")
    if git(target, "rev-parse", "FETCH_HEAD") != sha:
        return False
    git(target, "merge-base", "--is-ancestor", "HEAD", sha)
    git(target, "merge", "--ff-only", "--no-overwrite-ignore", sha)
    return True


def main():
    sha = verified_sha()
    if sha:
        target = desktop() / "RoboTending"
        if synchronize(target, sha):
            print(f"Verified {sha} at {target}")
        else:
            print("Waiting for a deployment matching the current develop revision")


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, subprocess.CalledProcessError) as error:
        sys.exit(str(error))
