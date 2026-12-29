#!/usr/bin/python3
# SPDX-License-Identifier: Zlib
#
# Lumiere GPU
# Copyright (C) 2026 Awe Morris
#
# Mechanical synchronization and verification of the mirrored zedBSD GPU
# sources under zed/.  Reads only from git objects in the upstream repository
# and checks local files against zed/FILES and zed/MANIFEST.

import argparse
import hashlib
import os
import posixpath
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
ZED_DIR = ROOT / "zed"
FILES_PATH = ZED_DIR / "FILES"
MANIFEST_PATH = ZED_DIR / "MANIFEST"
KAPI_DIR = ROOT / "kapi"
COMPAT_DIR = ROOT / "compat"
KAPI_CHECK_SCRIPT = ROOT / "tests" / "kapi-check" / "run.sh"

COMMENT_RE = re.compile(r"/\*.*?\*/|//[^\n]*", re.S)
INCLUDE_RE = re.compile(r'^\s*#\s*include(?:_next)?\s*([<"])([^>"]+)[>"]', re.M)
HEX40_RE = re.compile(r"^[0-9a-f]{40}$")
HEX64_RE = re.compile(r"^[0-9a-f]{64}$")


def sha256_bytes(data):
    """Returns the lowercase hexadecimal SHA-256 digest of data."""
    return hashlib.sha256(data).hexdigest()


def sha256_file(path):
    """Returns the lowercase hexadecimal SHA-256 digest of a file."""
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        while True:
            chunk = stream.read(65536)
            if not chunk:
                break
            digest.update(chunk)
    return digest.hexdigest()


def read_file_list():
    """Reads and validates the list of mirrored paths from zed/FILES."""
    if not FILES_PATH.is_file():
        raise RuntimeError("missing %s" % FILES_PATH)

    paths = []
    seen = set()
    for lineno, raw in enumerate(FILES_PATH.read_text(encoding="utf-8").splitlines(), 1):
        entry = raw.strip()
        if not entry or entry.startswith("#"):
            continue
        norm = posixpath.normpath(entry)
        if norm != entry or entry.startswith("/") or entry.startswith(".."):
            raise RuntimeError("FILES:%d invalid path: %s" % (lineno, entry))
        if entry in seen:
            raise RuntimeError("FILES:%d duplicate path: %s" % (lineno, entry))
        seen.add(entry)
        paths.append(entry)
    return paths


def read_manifest():
    """Reads zed/MANIFEST and returns (commit_sha, dict[path -> sha256])."""
    if not MANIFEST_PATH.is_file():
        raise RuntimeError("missing %s" % MANIFEST_PATH)

    lines = MANIFEST_PATH.read_text(encoding="utf-8").splitlines()
    if not lines:
        raise RuntimeError("MANIFEST is empty")

    header = lines[0].split()
    if len(header) != 2 or header[0] != "zedBSD" or not HEX40_RE.match(header[1]):
        raise RuntimeError("MANIFEST:1 invalid header: %s" % lines[0])
    commit = header[1]

    entries = {}
    prev_path = None
    for lineno, line in enumerate(lines[1:], 2):
        if "  " not in line:
            raise RuntimeError("MANIFEST:%d malformed line" % lineno)
        digest, path = line.split("  ", 1)
        if not HEX64_RE.match(digest):
            raise RuntimeError("MANIFEST:%d invalid sha256 for %s" % (lineno, path))
        if path in entries:
            raise RuntimeError("MANIFEST:%d duplicate path: %s" % (lineno, path))
        if prev_path is not None and path < prev_path:
            raise RuntimeError("MANIFEST:%d paths are not sorted: %s" % (lineno, path))
        prev_path = path
        entries[path] = digest
    return commit, entries


def allowed_kbuild_outputs(file_list):
    """Returns relative paths of Kbuild build artifacts for mirrored .c files."""
    allowed = set()
    for rel in file_list:
        if not rel.endswith(".c"):
            continue
        directory = posixpath.dirname(rel)
        base = posixpath.basename(rel)[:-2]
        candidates = (
            base + ".o",
            "." + base + ".o.cmd",
            "." + base + ".o.d",
            base + ".o.symversions",
            "." + base + ".o.symversions",
        )
        for name in candidates:
            if directory:
                allowed.add(posixpath.join(directory, name))
            else:
                allowed.add(name)
    return allowed


def scan_zed_files(file_list):
    """Lists all files currently under zed/, ignoring FILES, MANIFEST, and Kbuild outputs."""
    ignore = {"FILES", "MANIFEST"} | allowed_kbuild_outputs(file_list)
    found = set()
    if not ZED_DIR.is_dir():
        return found
    for dirpath, _dirnames, filenames in os.walk(ZED_DIR):
        for filename in filenames:
            full = Path(dirpath) / filename
            rel = full.relative_to(ZED_DIR).as_posix()
            if rel in ignore:
                continue
            found.add(rel)
    return found


def git_rev_parse(repo_dir, rev):
    """Resolves a revision in repo_dir to a 40-character commit SHA."""
    proc = subprocess.run(
        ["git", "-C", str(repo_dir), "rev-parse", "--verify", rev + "^{commit}"],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    if proc.returncode != 0:
        raise RuntimeError("git rev-parse failed for %s: %s" % (rev, proc.stderr.strip()))
    sha = proc.stdout.strip()
    if not HEX40_RE.match(sha):
        raise RuntimeError("unexpected commit SHA: %s" % sha)
    return sha


def git_show_bytes(repo_dir, commit, rel_path):
    """Reads raw bytes of commit:rel_path from git objects in repo_dir."""
    proc = subprocess.run(
        ["git", "-C", str(repo_dir), "show", "%s:%s" % (commit, rel_path)],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
    )
    if proc.returncode != 0:
        err = proc.stderr.decode("utf-8", errors="replace").strip()
        raise RuntimeError("git show %s:%s failed: %s" % (commit, rel_path, err))
    return proc.stdout


def cmd_sync(repo_dir, commit_arg):
    """Copies every path in zed/FILES from git objects and writes zed/MANIFEST."""
    file_list = sorted(read_file_list())
    commit = git_rev_parse(repo_dir, commit_arg)

    manifest_lines = ["zedBSD %s" % commit]
    for rel in file_list:
        data = git_show_bytes(repo_dir, commit, rel)
        dest = ZED_DIR / rel
        dest.parent.mkdir(parents=True, exist_ok=True)
        dest.write_bytes(data)
        manifest_lines.append("%s  %s" % (sha256_bytes(data), rel))

    MANIFEST_PATH.write_text("\n".join(manifest_lines) + "\n", encoding="utf-8")

    expected = set(file_list)
    actual = scan_zed_files(file_list)
    extras = sorted(actual - expected)
    if extras:
        for extra in extras:
            print("extra file in zed/: %s" % extra, file=sys.stderr)
        return 1

    print("synced %d files from zedBSD %s" % (len(file_list), commit))
    return 0


def cmd_check(repo_dir):
    """Verifies zed/ against FILES, MANIFEST, and optionally the upstream git commit."""
    file_list = read_file_list()
    expected = set(file_list)
    commit, manifest = read_manifest()
    manifest_keys = set(manifest.keys())

    problems = []
    for path in sorted(expected - manifest_keys):
        problems.append("missing from MANIFEST: %s" % path)
    for path in sorted(manifest_keys - expected):
        problems.append("extra in MANIFEST: %s" % path)

    actual = scan_zed_files(file_list)
    for path in sorted(expected - actual):
        problems.append("missing from zed/: %s" % path)
    for path in sorted(actual - expected):
        problems.append("extra in zed/: %s" % path)

    for path in sorted(expected & manifest_keys & actual):
        local_digest = sha256_file(ZED_DIR / path)
        if local_digest != manifest[path]:
            problems.append("sha256 mismatch: %s" % path)

    if repo_dir is not None:
        resolved = git_rev_parse(repo_dir, commit)
        if resolved != commit:
            problems.append("commit mismatch: %s != %s" % (resolved, commit))
        for path in sorted(expected & manifest_keys):
            try:
                upstream = git_show_bytes(repo_dir, commit, path)
            except RuntimeError as exc:
                problems.append(str(exc))
                continue
            upstream_digest = sha256_bytes(upstream)
            if upstream_digest != manifest[path]:
                problems.append("upstream mismatch at %s: %s" % (commit, path))

    if problems:
        for line in problems:
            print(line, file=sys.stderr)
        return 1

    if repo_dir is not None:
        if not KAPI_CHECK_SCRIPT.is_file():
            print("missing kapi-check script: %s" % KAPI_CHECK_SCRIPT, file=sys.stderr)
            return 1
        proc = subprocess.run(
            ["/bin/sh", str(KAPI_CHECK_SCRIPT), str(repo_dir), commit],
        )
        if proc.returncode != 0:
            return proc.returncode

    return 0


def resolve_include(src_rel, kind, inc, file_set):
    """Checks whether an include from src_rel resolves in kapi/, compat/, or zed/."""
    if kind == '"':
        rel_dir = posixpath.dirname(src_rel)
        candidate = posixpath.normpath(posixpath.join(rel_dir, inc))
        if candidate in file_set and (ZED_DIR / candidate).is_file():
            return True

    if (KAPI_DIR / inc).is_file():
        return True
    if (COMPAT_DIR / inc).is_file():
        return True

    for prefix in ("include", "src", ""):
        candidate = posixpath.normpath(posixpath.join(prefix, inc)) if prefix else posixpath.normpath(inc)
        if candidate in file_set and (ZED_DIR / candidate).is_file():
            return True

    return False


def cmd_deps():
    """Checks that every #include in zed/FILES resolves in kapi/, compat/, or zed/."""
    file_list = read_file_list()
    file_set = set(file_list)
    missing = []

    for rel in sorted(file_list):
        full = ZED_DIR / rel
        if not full.is_file():
            missing.append("missing file: %s" % rel)
            continue
        if not rel.endswith((".c", ".h", ".inc")):
            continue
        text = full.read_text(encoding="utf-8", errors="replace")
        stripped = COMMENT_RE.sub("", text)
        for kind, inc in INCLUDE_RE.findall(stripped):
            if not resolve_include(rel, kind, inc, file_set):
                missing.append("%s: missing include %s%s%s" % (
                    rel, kind, inc, ">" if kind == "<" else '"'))

    if missing:
        for line in missing:
            print(line, file=sys.stderr)
        return 1

    return 0


def cmd_behind(repo_dir):
    """Lists mirrored files that differ from upstream main (always exits 0)."""
    file_list = sorted(read_file_list())
    _commit, manifest = read_manifest()
    main_sha = git_rev_parse(repo_dir, "main")

    for path in file_list:
        try:
            upstream = git_show_bytes(repo_dir, main_sha, path)
        except RuntimeError:
            print("removed in main: %s" % path)
            continue
        if sha256_bytes(upstream) != manifest.get(path):
            print(path)
    return 0


def main():
    parser = argparse.ArgumentParser(
        description="Synchronize and verify mirrored zedBSD GPU sources."
    )
    parser.add_argument("--from", dest="repo_dir", help="Path to upstream zedBSD git repository")
    parser.add_argument("--commit", help="Upstream commit SHA to sync from")
    parser.add_argument("--check", action="store_true", help="Verify zed/ against FILES and MANIFEST")
    parser.add_argument("--deps", action="store_true", help="Verify #include closure of zed/FILES")
    parser.add_argument("--behind", action="store_true", help="List mirrored files differing from upstream main")
    args = parser.parse_args()

    modes = sum(bool(x) for x in (args.commit is not None, args.check, args.deps, args.behind))
    if modes != 1:
        parser.error("specify exactly one of --commit, --check, --deps, or --behind")

    try:
        if args.commit is not None:
            if not args.repo_dir:
                parser.error("--commit requires --from DIR")
            return cmd_sync(Path(args.repo_dir), args.commit)
        if args.check:
            repo = Path(args.repo_dir) if args.repo_dir else None
            return cmd_check(repo)
        if args.deps:
            return cmd_deps()
        if args.behind:
            if not args.repo_dir:
                parser.error("--behind requires --from DIR")
            return cmd_behind(Path(args.repo_dir))
    except RuntimeError as exc:
        print("zed-sync: %s" % exc, file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
