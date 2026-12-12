# =============================================================================
# PROJECT CHRONO - http://projectchrono.org
#
# Copyright (c) 2026 projectchrono.org
# All rights reserved.
#
# Use of this source code is governed by a BSD-style license that can be found
# in the LICENSE file at the top level of the distribution and at
# http://projectchrono.org/license-chrono.txt.
#
# =============================================================================
# Authors: Radu Serban
# =============================================================================
#
# Version, commit hash and anaconda.org label of the PyChrono conda package
# built from the current commit (HEAD).
#
# A commit with a release tag (X.Y.Z) gives a release package, label 'release',
# version X.Y.Z. A commit with a pre-release tag (X.Y.Z-<word>.<n>) gives a
# pre-release package, label 'prerelease', version X.Y.Z<word><n> (conda does
# not allow '-' in a version). Any other commit gives a development package,
# version <CMake version>.dev<commit count>, with the short commit hash in its
# build string, label 'main' on the main branch and the last component of the
# branch name on any other branch.
#
# The output is a list of KEY=VALUE lines, loaded into environment variables
# by the deploy jobs in contrib/.gitlab-ci.yml:
#   PYCHRONO_VERSION   package version (read by meta.yaml)
#   PYCHRONO_GIT_HASH  short commit hash, development packages only (read by meta.yaml)
#   PYCHRONO_LABEL     anaconda.org label of the uploaded package
#
# bash:        export $(python contrib/packaging-python/conda/version_info.py)
# PowerShell:  python contrib\packaging-python\conda\version_info.py | ForEach-Object { $k, $v = $_ -split '=', 2; Set-Item "env:$k" $v }
#
# =============================================================================

import os
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
TAG_RE = re.compile(r"^(\d+\.\d+\.\d+)(?:-([a-z]+)\.(\d+))?$")


def git(*args):
    return subprocess.run(["git", "-C", str(ROOT), *args], check=True, capture_output=True, text=True).stdout.strip()


def cmake_version():
    text = (ROOT / "CMakeLists.txt").read_text()
    parts = [re.search(rf"set\(CHRONO_VERSION_{p} (\d+)\)", text).group(1) for p in ("MAJOR", "MINOR", "PATCH")]
    return ".".join(parts)


def main():
    cmake = cmake_version()
    tags = [t for t in git("tag", "--points-at", "HEAD").split() if TAG_RE.match(t)]
    if len(tags) > 1:
        sys.exit(f"HEAD has several version tags: {' '.join(tags)}")

    info = {}
    if tags:
        base, word, num = TAG_RE.match(tags[0]).groups()
        if base != cmake:
            sys.exit(f"Tag {tags[0]} does not match the version in CMakeLists.txt ({cmake})")
        if word:
            info["PYCHRONO_VERSION"] = f"{base}{word}{num}"
            info["PYCHRONO_LABEL"] = "prerelease"
        else:
            info["PYCHRONO_VERSION"] = base
            info["PYCHRONO_LABEL"] = "release"
    else:
        if git("rev-parse", "--is-shallow-repository") == "true":
            sys.exit("Shallow clone: the commit count needs the full history (git fetch --unshallow)")
        branch = os.environ.get("CI_COMMIT_BRANCH") or git("branch", "--show-current")
        if not branch:
            sys.exit("Detached HEAD: set CI_COMMIT_BRANCH to the branch being built")
        info["PYCHRONO_VERSION"] = f"{cmake}.dev{git('rev-list', '--count', 'HEAD')}"
        info["PYCHRONO_GIT_HASH"] = git("rev-parse", "--short=10", "HEAD")
        info["PYCHRONO_LABEL"] = "main" if branch == "main" else branch.rsplit("/", 1)[-1]

    for key, value in info.items():
        print(f"{key}={value}")


if __name__ == "__main__":
    main()
