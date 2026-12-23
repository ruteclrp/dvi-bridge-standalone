#!/usr/bin/env python3
"""Commit Marketplace card assets, then create and atomically push a new release tag."""

import argparse
import re
import shutil
import subprocess
import tempfile
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
COAUTHOR = "Co-authored-by: Copilot <223556219+Copilot@users.noreply.github.com>"


def validate_version(version: str) -> None:
    if not re.fullmatch(r"v[0-9][A-Za-z0-9._-]*", version):
        raise ValueError(f"Invalid release version: {version!r}; expected a version starting with v")


def git(root: Path, *arguments: str) -> str:
    return subprocess.run(
        ["git", "-C", str(root), *arguments], check=True, text=True,
        stdout=subprocess.PIPE,
    ).stdout.strip()


def copy_card(root: Path, destination: Path, version: str) -> None:
    destination.mkdir()
    source = root / "src/dvi-card"
    shutil.copy2(source / "dvi-heatpump-card.js", destination)
    shutil.copytree(
        source / "dvi", destination / "dvi",
        ignore=shutil.ignore_patterns(".DS_Store", "__pycache__"),
    )
    (destination / "VERSION").write_text(version + "\n")


def check_card(version: str, root: Path = ROOT) -> None:
    validate_version(version)
    with tempfile.TemporaryDirectory(prefix="dvi-card-check-") as directory:
        expected = Path(directory) / "dist"
        copy_card(root, expected, version)
        actual = root / "dist"
        expected_files = {path.relative_to(expected) for path in expected.rglob("*") if path.is_file()}
        actual_files = {path.relative_to(actual) for path in actual.rglob("*") if path.is_file()}
        differences = expected_files ^ actual_files
        differences.update(
            name for name in expected_files & actual_files
            if (expected / name).read_bytes() != (actual / name).read_bytes()
        )
        if differences:
            names = ", ".join(str(name) for name in sorted(differences)[:10])
            raise RuntimeError(
                f"Tagged Marketplace assets do not match {version} and its source: {names}. "
                "Use Actions > Build & Release DVI Packages > Run workflow with a new version."
            )


def prepare_release(version: str, root: Path = ROOT) -> str:
    validate_version(version)
    git(root, "check-ref-format", f"refs/tags/{version}")
    if git(root, "tag", "--list", version):
        raise ValueError(f"Tag {version} already exists; use a new version, do not move a released tag")
    if git(root, "status", "--porcelain"):
        raise RuntimeError("Commit all source changes before preparing a release")
    branch = git(root, "branch", "--show-current")
    if not branch:
        raise RuntimeError("Release preparation must run on a branch, not a detached tag")

    distribution = root / "dist"
    if distribution.exists():
        shutil.rmtree(distribution)
    copy_card(root, distribution, version)
    check_card(version, root)
    git(root, "add", "--force", "--all", "--", "dist")
    if git(root, "diff", "--cached", "--name-only"):
        git(root, "commit", "-m", f"Build Marketplace card for {version}", "-m", COAUTHOR)
    git(root, "tag", version)
    git(root, "push", "--atomic", "origin", f"HEAD:refs/heads/{branch}", f"refs/tags/{version}")
    return git(root, "rev-parse", "HEAD")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("version")
    parser.add_argument("--check", action="store_true", help="Only check the tagged card; do not modify Git")
    arguments = parser.parse_args()
    if arguments.check:
        check_card(arguments.version)
        print(f"Marketplace assets match {arguments.version} and its source")
    else:
        commit = prepare_release(arguments.version)
        print(f"Prepared {arguments.version} at {commit}")


if __name__ == "__main__":
    main()
