#!/usr/bin/env python3
"""Install the signed ROS runtime published for the protected develop branch."""

import hashlib
import json
from pathlib import Path
import re
import subprocess
import sys
from tempfile import TemporaryDirectory
import time
from urllib.error import HTTPError
from urllib.request import Request, urlopen

API = "https://api.github.com/repos/ArcAmberTeam/RoboTending"
PACKAGE = "robotending-runtime"
ASSET = PACKAGE + "_amd64.deb"
KEY = Path(__file__).with_name("signing-key.pem")


def request(path, accept="application/vnd.github+json"):
    headers = {"Accept": accept, "User-Agent": "RoboTending-station"}
    return urlopen(Request(API + path, headers=headers), timeout=60)


def metadata(path):
    with request(path) as result:
        return json.load(result)


def branch_head():
    sha = metadata("/git/ref/heads/develop")["object"]["sha"]
    if not re.fullmatch(r"[0-9a-f]{40}", sha):
        raise ValueError("Invalid develop commit")
    return sha


def assets_for(sha):
    try:
        release = metadata("/releases/tags/develop-" + sha)
    except HTTPError as error:
        if error.code == 404:
            return None
        raise
    if release["draft"] or release["tag_name"] != "develop-" + sha:
        raise ValueError("Unexpected release")
    assets = {entry["name"]: entry for entry in release["assets"]}
    return [assets[ASSET], assets[ASSET + ".sig"]]


def download(asset, target, size_limit):
    size = asset["size"]
    if not 0 < size <= size_limit:
        raise ValueError("Invalid asset size")
    # A fresh URL avoids stale cached redirects to expired release-asset links.
    path = "/releases/assets/%d?download=%d" % (int(asset["id"]), time.time())
    digest = hashlib.sha256()
    count = 0
    with request(path, "application/octet-stream") as stream, target.open("xb") as out:
        while chunk := stream.read(256 * 1024):
            count += len(chunk)
            if count > size:
                raise ValueError("Oversized release asset")
            digest.update(chunk)
            out.write(chunk)
    if count != size or "sha256:" + digest.hexdigest() != asset["digest"]:
        raise ValueError("Release asset digest or size mismatch")


def installed():
    result = subprocess.run(["dpkg-query", "-W", "-f",
                             "${Status}\t${Version}\t${X-Robotending-Commit}", PACKAGE],
                            capture_output=True, text=True)
    fields = result.stdout.split("\t")
    if result.returncode == 0 and len(fields) == 3 and fields[0] == "install ok installed":
        return fields[1], fields[2]
    return None


def verify(package, signature, sha):
    subprocess.run(["openssl", "dgst", "-sha256", "-verify", KEY,
                    "-signature", signature, package], check=True)
    def field(name):
        return subprocess.check_output(["dpkg-deb", "-f", package, name], text=True).strip()
    if (field("Package"), field("Architecture"), field("X-Robotending-Commit")) != (PACKAGE, "amd64", sha):
        raise ValueError("Signed package does not match the expected package, platform and commit")
    version = field("Version")
    if not re.fullmatch(r"0~develop\.[0-9]+\+g" + sha[:12], version):
        raise ValueError("Unexpected Debian version")
    return version


def main():
    sha = branch_head()
    current = installed()
    if current and current[1] == sha:
        return
    assets = assets_for(sha)
    if assets is None:
        print("Waiting for the signed package for " + sha)
        return
    with TemporaryDirectory(prefix="robotending-deploy-") as directory:
        package = Path(directory) / ASSET
        signature = Path(directory) / (ASSET + ".sig")
        download(assets[0], package, 512 * 1024 * 1024)
        download(assets[1], signature, 64 * 1024)
        version = verify(package, signature, sha)
        if current:
            subprocess.run(["dpkg", "--compare-versions", version, "gt", current[0]], check=True)
        if branch_head() != sha:
            print("A newer develop commit is being built")
            return
        Path(directory).chmod(0o755)  # Allow APT's _apt user to read the verified package.
        package.chmod(0o644)
        subprocess.run(["apt-get", "-y", "--no-remove", "--no-install-recommends",
                        "-o", "DPkg::Lock::Timeout=120", "install", str(package)], check=True)
        if installed() != (version, sha):
            raise RuntimeError("Installed package does not match the signed release")
        print("Installed %s %s (%s)" % (PACKAGE, version, sha), flush=True)


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, KeyError, RuntimeError, subprocess.CalledProcessError) as error:
        sys.exit(str(error))
