#!/usr/bin/python3
# SPDX-License-Identifier: Zlib
#
# Lumiere GPU
# Copyright (C) 2026 Awe Morris
#
# Mechanical synchronization and verification of the mirrored zedBSD GPU
# sources under zed/, including strict patch application from patches/.
# Reads only from git objects in the upstream repository and checks local
# files against zed/FILES, zed/MANIFEST, and patches/.

import argparse
import hashlib
import os
import posixpath
import re
import signal
import stat
import subprocess
import sys
from pathlib import Path

DEFAULT_ROOT = Path(__file__).resolve().parent.parent

COMMENT_RE = re.compile(r"/\*.*?\*/|//[^\n]*", re.S)
INCLUDE_RE = re.compile(r'^\s*#\s*include(?:_next)?\s*([<"])([^>"]+)[>"]', re.M)
HEX40_RE = re.compile(r"^[0-9a-f]{40}$")
HEX64_RE = re.compile(r"^[0-9a-f]{64}$")
PATCH_NAME_RE = re.compile(r"^([0-9]{4})-([a-z0-9][a-z0-9-]*)\.patch$")
INDEX_LINE_RE = re.compile(r"^index [0-9a-f]+\.\.[0-9a-f]+(?: [0-7]{6})?$")
HUNK_RE = re.compile(r"^@@ -(\d+)(?:,(\d+))? \+(\d+)(?:,(\d+))? @@")

GIT_STRIP_ENV_KEYS = ("GIT_DIR", "GIT_WORK_TREE", "GIT_INDEX_FILE")


class SyncPaths:
    """Resolved paths for a vendor-driver mirror tree."""

    def __init__(self, root, tmp_base=None):
        self.root = Path(root).resolve()
        self.zed_dir = self.root / "zed"
        self.files_path = self.zed_dir / "FILES"
        self.manifest_path = self.zed_dir / "MANIFEST"
        self.patches_dir = self.root / "patches"
        self.kapi_dir = self.root / "kapi"
        self.compat_dir = self.root / "compat"
        self.kapi_check_script = self.root / "tests" / "kapi-check" / "run.sh"
        self.mmap_test_script = self.root / "tests" / "mmap-admission" / "run.sh"
        if tmp_base is not None:
            self.tmp_base = Path(tmp_base).resolve()
        elif self.root == DEFAULT_ROOT.resolve():
            self.tmp_base = (self.root.parent.parent / "build" / "tmp").resolve()
        else:
            self.tmp_base = (self.root.parent / "tmp").resolve()


class ManifestData:
    """Parsed representation of zed/MANIFEST."""

    def __init__(self, commit, files, upstream, patches):
        self.commit = commit
        self.files = files
        self.upstream = upstream
        self.patches = patches


class PendingWrite:
    """One file staged in the temporary directory for atomic replacement."""

    def __init__(self, rel, dest, new_bytes, existed, old_bytes, stage_path,
                 backup_path, trash_path):
        self.rel = rel
        self.dest = dest
        self.new_bytes = new_bytes
        self.existed = existed
        self.old_bytes = old_bytes
        self.stage_path = stage_path
        self.backup_path = backup_path
        self.trash_path = trash_path


class SyncInterrupted(BaseException):
    """Raised when SIGINT or SIGTERM interrupts atomic mirror replacement."""

    def __init__(self, signum):
        super().__init__("interrupted by signal %d" % signum)
        self.signum = signum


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


def create_temp_dir(paths, prefix):
    """Creates a fresh temporary directory under paths.tmp_base without removing anything."""
    paths.tmp_base.mkdir(parents=True, exist_ok=True)
    pid = os.getpid()
    for seq in range(0, 10000):
        name = "%s-%d" % (prefix, pid) if seq == 0 else "%s-%d-%d" % (prefix, pid, seq)
        candidate = paths.tmp_base / name
        try:
            candidate.mkdir(parents=False, exist_ok=False)
            return candidate.resolve()
        except FileExistsError:
            continue
    raise RuntimeError("failed to create unique temporary directory under %s" % paths.tmp_base)


def read_file_list(paths):
    """Reads and validates the list of mirrored paths from zed/FILES."""
    if not paths.files_path.is_file():
        raise RuntimeError("missing %s" % paths.files_path)

    result = []
    seen = set()
    for lineno, raw in enumerate(paths.files_path.read_text(encoding="utf-8").splitlines(), 1):
        entry = raw.strip()
        if not entry or entry.startswith("#"):
            continue
        norm = posixpath.normpath(entry)
        if norm != entry or entry.startswith("/") or entry.startswith(".."):
            raise RuntimeError("FILES:%d invalid path: %s" % (lineno, entry))
        if entry in seen:
            raise RuntimeError("FILES:%d duplicate path: %s" % (lineno, entry))
        seen.add(entry)
        result.append(entry)
    return result


def list_patches(paths):
    """Lists and validates all patch files in patches/, sorted by 4-digit number."""
    if not paths.patches_dir.exists():
        return []
    if not paths.patches_dir.is_dir() or paths.patches_dir.is_symlink():
        raise RuntimeError("patches path is not a directory: %s" % paths.patches_dir)

    found = []
    seen_nums = {}
    for entry in sorted(paths.patches_dir.iterdir(), key=lambda p: p.name):
        name = entry.name
        if entry.is_symlink() or not entry.is_file():
            raise RuntimeError("invalid non-file entry in patches/: %s" % name)
        match = PATCH_NAME_RE.match(name)
        if not match:
            raise RuntimeError("invalid patch filename in patches/: %s" % name)
        num = match.group(1)
        if num in seen_nums:
            raise RuntimeError(
                "duplicate patch number %s in patches/: %s and %s"
                % (num, seen_nums[num], name)
            )
        seen_nums[num] = name
        found.append((num, name, entry))

    found.sort(key=lambda item: (item[0], item[1]))
    return found


def read_manifest(paths):
    """Reads zed/MANIFEST and returns a ManifestData instance."""
    if not paths.manifest_path.is_file():
        raise RuntimeError("missing %s" % paths.manifest_path)

    lines = paths.manifest_path.read_text(encoding="utf-8").splitlines()
    if not lines:
        raise RuntimeError("MANIFEST is empty")

    header = lines[0].split()
    if len(header) != 2 or header[0] != "zedBSD" or not HEX40_RE.match(header[1]):
        raise RuntimeError("MANIFEST:1 invalid header: %s" % lines[0])
    commit = header[1]

    files = {}
    upstream = {}
    patches = []
    seen_patch_keys = set()
    seen_patch_nums = set()
    section = 0  # 0: main files, 1: upstream, 2: patch
    prev_file = None
    prev_upstream = None
    prev_patch_num = None

    for lineno, line in enumerate(lines[1:], 2):
        if line.startswith("upstream "):
            if section > 1:
                raise RuntimeError("MANIFEST:%d upstream entry after patch section" % lineno)
            section = 1
            rest = line[len("upstream "):]
            if "  " not in rest:
                raise RuntimeError("MANIFEST:%d malformed upstream line" % lineno)
            digest, path = rest.split("  ", 1)
            if not HEX64_RE.match(digest):
                raise RuntimeError("MANIFEST:%d invalid upstream sha256 for %s" % (lineno, path))
            if path in upstream:
                raise RuntimeError("MANIFEST:%d duplicate upstream path: %s" % (lineno, path))
            if prev_upstream is not None and path < prev_upstream:
                raise RuntimeError("MANIFEST:%d upstream paths are not sorted: %s" % (lineno, path))
            prev_upstream = path
            upstream[path] = digest
            continue

        if line.startswith("patch "):
            section = 2
            rest = line[len("patch "):]
            if "  " not in rest:
                raise RuntimeError("MANIFEST:%d malformed patch line" % lineno)
            digest, rel = rest.split("  ", 1)
            if not HEX64_RE.match(digest):
                raise RuntimeError("MANIFEST:%d invalid patch sha256 for %s" % (lineno, rel))
            if not rel.startswith("patches/"):
                raise RuntimeError("MANIFEST:%d invalid patch path: %s" % (lineno, rel))
            name = rel[len("patches/"):]
            match = PATCH_NAME_RE.match(name)
            if not match:
                raise RuntimeError("MANIFEST:%d invalid patch filename: %s" % (lineno, rel))
            num = match.group(1)
            if rel in seen_patch_keys or num in seen_patch_nums:
                raise RuntimeError("MANIFEST:%d duplicate patch entry: %s" % (lineno, rel))
            if prev_patch_num is not None and num < prev_patch_num:
                raise RuntimeError("MANIFEST:%d patch entries are not sorted: %s" % (lineno, rel))
            prev_patch_num = num
            seen_patch_keys.add(rel)
            seen_patch_nums.add(num)
            patches.append((rel, digest))
            continue

        if section != 0:
            raise RuntimeError("MANIFEST:%d file entry after upstream/patch section" % lineno)
        if "  " not in line:
            raise RuntimeError("MANIFEST:%d malformed line" % lineno)
        digest, path = line.split("  ", 1)
        if not HEX64_RE.match(digest):
            raise RuntimeError("MANIFEST:%d invalid sha256 for %s" % (lineno, path))
        if path in files:
            raise RuntimeError("MANIFEST:%d duplicate path: %s" % (lineno, path))
        if prev_file is not None and path < prev_file:
            raise RuntimeError("MANIFEST:%d paths are not sorted: %s" % (lineno, path))
        prev_file = path
        files[path] = digest

    return ManifestData(commit, files, upstream, patches)


def parse_diff_git_header(line, patch_label, lineno):
    """Parses 'diff --git a/<p> b/<p>' and rejects renames or malformed paths."""
    rest = line[len("diff --git "):]
    if len(rest) < 5 or (len(rest) - 1) % 2 != 0:
        raise RuntimeError(
            "%s:%d invalid or renaming diff --git header: %s" % (patch_label, lineno, line)
        )
    half = (len(rest) - 5) // 2
    left = rest[:2 + half]
    sep = rest[2 + half:3 + half]
    right = rest[3 + half:]
    if not left.startswith("a/") or sep != " " or not right.startswith("b/"):
        raise RuntimeError(
            "%s:%d invalid or renaming diff --git header: %s" % (patch_label, lineno, line)
        )
    path_a = left[2:]
    path_b = right[2:]
    if path_a != path_b:
        raise RuntimeError(
            "%s:%d rename patch is not allowed: %s -> %s" % (patch_label, lineno, path_a, path_b)
        )
    if not path_a or path_a.startswith('"') or "\t" in path_a:
        raise RuntimeError("%s:%d unsupported path in diff header: %s" % (patch_label, lineno, path_a))
    norm = posixpath.normpath(path_a)
    if norm != path_a or path_a.startswith("/") or path_a.startswith(".."):
        raise RuntimeError("%s:%d invalid path in diff header: %s" % (patch_label, lineno, path_a))
    return path_a


def parse_and_validate_patch(patch_path, file_set):
    """Validates a patch file's structure and returns the set of target paths."""
    patch_label = "patches/%s" % patch_path.name
    raw_bytes = patch_path.read_bytes()
    if not raw_bytes:
        raise RuntimeError("%s: empty patch file" % patch_label)

    lines = raw_bytes.decode("latin-1").splitlines()
    target_paths = []
    seen_targets = set()

    current_path = None
    seen_old_header = False
    seen_new_header = False
    seen_hunk = False
    in_hunk = False
    old_rem = 0
    new_rem = 0

    def finish_section(end_lineno):
        if current_path is None:
            return
        if in_hunk and (old_rem != 0 or new_rem != 0):
            raise RuntimeError(
                "%s:%d truncated hunk for %s" % (patch_label, end_lineno, current_path)
            )
        if not seen_old_header or not seen_new_header or not seen_hunk:
            raise RuntimeError(
                "%s:%d diff section for %s has no text hunks"
                % (patch_label, end_lineno, current_path)
            )

    for lineno, line in enumerate(lines, 1):
        if current_path is None:
            if line.startswith("diff --git "):
                path = parse_diff_git_header(line, patch_label, lineno)
                if path not in file_set:
                    raise RuntimeError(
                        "%s:%d target path is not in zed/FILES: %s" % (patch_label, lineno, path)
                    )
                if path in seen_targets:
                    raise RuntimeError(
                        "%s:%d duplicate diff section for %s" % (patch_label, lineno, path)
                    )
                seen_targets.add(path)
                target_paths.append(path)
                current_path = path
                seen_old_header = False
                seen_new_header = False
                seen_hunk = False
                in_hunk = False
                old_rem = 0
                new_rem = 0
                continue
            if line.startswith("--- ") or line.startswith("+++ ") or line.startswith("@@ "):
                raise RuntimeError(
                    "%s:%d diff header outside 'diff --git' section" % (patch_label, lineno)
                )
            continue

        if in_hunk:
            if line.startswith(" "):
                if old_rem <= 0 or new_rem <= 0:
                    raise RuntimeError("%s:%d malformed hunk context line" % (patch_label, lineno))
                old_rem -= 1
                new_rem -= 1
            elif line.startswith("-"):
                if old_rem <= 0:
                    raise RuntimeError("%s:%d malformed hunk deletion line" % (patch_label, lineno))
                old_rem -= 1
            elif line.startswith("+"):
                if new_rem <= 0:
                    raise RuntimeError("%s:%d malformed hunk addition line" % (patch_label, lineno))
                new_rem -= 1
            elif line.startswith("\\"):
                pass
            elif line == "":
                # Empty context line in some diffs corresponds to a blank line.
                if old_rem <= 0 or new_rem <= 0:
                    raise RuntimeError("%s:%d unexpected blank line in hunk" % (patch_label, lineno))
                old_rem -= 1
                new_rem -= 1
            else:
                raise RuntimeError(
                    "%s:%d unexpected line inside hunk for %s" % (patch_label, lineno, current_path)
                )
            if old_rem == 0 and new_rem == 0:
                in_hunk = False
            continue

        if line.startswith("diff --git "):
            finish_section(lineno)
            path = parse_diff_git_header(line, patch_label, lineno)
            if path not in file_set:
                raise RuntimeError(
                    "%s:%d target path is not in zed/FILES: %s" % (patch_label, lineno, path)
                )
            if path in seen_targets:
                raise RuntimeError(
                    "%s:%d duplicate diff section for %s" % (patch_label, lineno, path)
                )
            seen_targets.add(path)
            target_paths.append(path)
            current_path = path
            seen_old_header = False
            seen_new_header = False
            seen_hunk = False
            in_hunk = False
            old_rem = 0
            new_rem = 0
            continue

        if not seen_hunk:
            if INDEX_LINE_RE.match(line):
                continue
            if line == ("--- a/" + current_path):
                if seen_old_header:
                    raise RuntimeError("%s:%d duplicate --- header" % (patch_label, lineno))
                seen_old_header = True
                continue
            if line == ("+++ b/" + current_path):
                if seen_new_header:
                    raise RuntimeError("%s:%d duplicate +++ header" % (patch_label, lineno))
                seen_new_header = True
                continue
            match = HUNK_RE.match(line)
            if match:
                if not seen_old_header or not seen_new_header:
                    raise RuntimeError(
                        "%s:%d hunk before ---/+++ headers for %s"
                        % (patch_label, lineno, current_path)
                    )
                old_rem = int(match.group(2)) if match.group(2) is not None else 1
                new_rem = int(match.group(4)) if match.group(4) is not None else 1
                seen_hunk = True
                in_hunk = (old_rem > 0 or new_rem > 0)
                continue
            raise RuntimeError(
                "%s:%d disallowed diff header (%s) for %s"
                % (patch_label, lineno, line, current_path)
            )

        # After a completed hunk in the current section.
        if line.startswith("\\"):
            continue
        match = HUNK_RE.match(line)
        if match:
            old_rem = int(match.group(2)) if match.group(2) is not None else 1
            new_rem = int(match.group(4)) if match.group(4) is not None else 1
            in_hunk = (old_rem > 0 or new_rem > 0)
            continue
        raise RuntimeError(
            "%s:%d unexpected line after hunk for %s: %s"
            % (patch_label, lineno, current_path, line)
        )

    finish_section(len(lines))

    if not target_paths:
        raise RuntimeError("%s: patch contains no 'diff --git' hunks" % patch_label)

    return set(target_paths)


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


def scan_zed_files(paths, file_list):
    """Lists all files currently under zed/, ignoring FILES, MANIFEST, and Kbuild outputs."""
    ignore = {"FILES", "MANIFEST"} | allowed_kbuild_outputs(file_list)
    found = set()
    if not paths.zed_dir.is_dir():
        return found
    for dirpath, _dirnames, filenames in os.walk(paths.zed_dir):
        for filename in filenames:
            full = Path(dirpath) / filename
            rel = full.relative_to(paths.zed_dir).as_posix()
            if rel in ignore:
                continue
            found.add(rel)
    return found


def scan_tree_files(tree_dir):
    """Lists all regular files and symlinks under a temporary working tree."""
    found = set()
    for dirpath, _dirnames, filenames in os.walk(tree_dir):
        for filename in filenames:
            full = Path(dirpath) / filename
            rel = full.relative_to(tree_dir).as_posix()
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


def build_git_apply_env(work_dir):
    """Builds a sanitized environment for running git apply inside work_dir."""
    env = dict(os.environ)
    for key in GIT_STRIP_ENV_KEYS:
        env.pop(key, None)
    env["LC_ALL"] = "C"
    env["GIT_CEILING_DIRECTORIES"] = os.path.realpath(str(work_dir.parent))
    return env


def run_git_apply(work_dir, patch_path, reverse=False):
    """Runs git apply (forward or reverse) inside work_dir with strict config."""
    cmd = [
        "git",
        "-c", "apply.whitespace=nowarn",
        "-c", "apply.ignoreWhitespace=no",
        "-c", "core.autocrlf=false",
        "apply",
    ]
    if reverse:
        cmd.append("-R")
    cmd.extend(["--verbose", os.path.realpath(str(patch_path))])

    proc = subprocess.run(
        cmd,
        cwd=os.path.realpath(str(work_dir)),
        env=build_git_apply_env(work_dir),
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        errors="replace",
    )
    return proc


def write_tree_files(tree_dir, file_list, content_map):
    """Writes every file in file_list into tree_dir from content_map."""
    for rel in file_list:
        dest = tree_dir / rel
        dest.parent.mkdir(parents=True, exist_ok=True)
        dest.write_bytes(content_map[rel])


def apply_patches_in_temp(tmp_dir, file_list, upstream_bytes, patches):
    """Applies patches sequentially in tmp_dir and verifies every content invariant."""
    file_set = set(file_list)
    work_dir = tmp_dir / "work"
    work_dir.mkdir(parents=True, exist_ok=False)
    write_tree_files(work_dir, file_list, upstream_bytes)

    current_bytes = dict(upstream_bytes)
    current_sha = {rel: sha256_bytes(upstream_bytes[rel]) for rel in file_list}
    initial_modes = {
        rel: stat.S_IMODE(os.lstat(work_dir / rel).st_mode)
        for rel in file_list
    }
    all_target_paths = set()

    for num, name, patch_path in patches:
        patch_label = "patches/%s" % name
        target_paths = parse_and_validate_patch(patch_path, file_set)

        before_bytes = dict(current_bytes)
        before_sha = dict(current_sha)

        proc = run_git_apply(work_dir, patch_path, reverse=False)
        combined = proc.stdout + "\n" + proc.stderr
        if "Skipped patch" in combined:
            raise RuntimeError("%s: git apply skipped patch:\n%s" % (patch_label, combined.strip()))
        if proc.returncode != 0:
            raise RuntimeError(
                "%s: git apply failed (rc=%d):\n%s" % (patch_label, proc.returncode, combined.strip())
            )

        after_tree_files = scan_tree_files(work_dir)
        if after_tree_files != file_set:
            added = sorted(after_tree_files - file_set)
            removed = sorted(file_set - after_tree_files)
            raise RuntimeError(
                "%s: patch changed file set (added=%s removed=%s)" % (patch_label, added, removed)
            )

        after_bytes = {}
        after_sha = {}
        for rel in file_list:
            full = work_dir / rel
            st = os.lstat(full)
            if stat.S_ISLNK(st.st_mode) or not stat.S_ISREG(st.st_mode):
                raise RuntimeError("%s: non-regular file after apply: %s" % (patch_label, rel))
            if stat.S_IMODE(st.st_mode) != initial_modes[rel]:
                raise RuntimeError("%s: patch changed file mode: %s" % (patch_label, rel))
            data = full.read_bytes()
            after_bytes[rel] = data
            after_sha[rel] = sha256_bytes(data)

        for rel in sorted(target_paths):
            if after_sha[rel] == before_sha[rel]:
                raise RuntimeError(
                    "%s: target file was unchanged after apply: %s" % (patch_label, rel)
                )
        for rel in file_list:
            if rel not in target_paths and after_sha[rel] != before_sha[rel]:
                raise RuntimeError(
                    "%s: undeclared file changed after apply: %s" % (patch_label, rel)
                )

        # Verify reverse application returns every file to exact pre-patch bytes.
        rev_dir = tmp_dir / ("rev-%s" % num)
        rev_dir.mkdir(parents=True, exist_ok=False)
        write_tree_files(rev_dir, file_list, after_bytes)
        rev_proc = run_git_apply(rev_dir, patch_path, reverse=True)
        rev_combined = rev_proc.stdout + "\n" + rev_proc.stderr
        if "Skipped patch" in rev_combined:
            raise RuntimeError(
                "%s: reverse git apply skipped patch:\n%s" % (patch_label, rev_combined.strip())
            )
        if rev_proc.returncode != 0:
            raise RuntimeError(
                "%s: reverse git apply failed (rc=%d):\n%s"
                % (patch_label, rev_proc.returncode, rev_combined.strip())
            )
        rev_tree_files = scan_tree_files(rev_dir)
        if rev_tree_files != file_set:
            raise RuntimeError("%s: reverse git apply changed file set" % patch_label)
        for rel in file_list:
            if (rev_dir / rel).read_bytes() != before_bytes[rel]:
                raise RuntimeError(
                    "%s: reverse git apply did not restore exact bytes: %s" % (patch_label, rel)
                )

        current_bytes = after_bytes
        current_sha = after_sha
        all_target_paths |= target_paths

    upstream_sha = {rel: sha256_bytes(upstream_bytes[rel]) for rel in file_list}
    for rel in sorted(all_target_paths):
        if current_sha[rel] == upstream_sha[rel]:
            raise RuntimeError(
                "patched file matches upstream after all patches (net no-op): %s" % rel
            )

    return current_bytes, current_sha, upstream_sha, sorted(all_target_paths)


def build_manifest_bytes(commit, file_list, final_sha, upstream_sha, patched_paths, patches):
    """Builds the canonical MANIFEST byte content."""
    lines = ["zedBSD %s" % commit]
    for rel in sorted(file_list):
        lines.append("%s  %s" % (final_sha[rel], rel))
    for rel in sorted(patched_paths):
        lines.append("upstream %s  %s" % (upstream_sha[rel], rel))
    for _num, name, patch_path in patches:
        lines.append("patch %s  patches/%s" % (sha256_file(patch_path), name))
    return ("\n".join(lines) + "\n").encode("utf-8")


def verify_local(paths):
    """Checks zed/, zed/FILES, zed/MANIFEST, and patches/ without upstream access."""
    file_list = read_file_list(paths)
    expected = set(file_list)
    manifest = read_manifest(paths)
    manifest_keys = set(manifest.files.keys())

    problems = []
    for path in sorted(expected - manifest_keys):
        problems.append("missing from MANIFEST: %s" % path)
    for path in sorted(manifest_keys - expected):
        problems.append("extra in MANIFEST: %s" % path)

    actual = scan_zed_files(paths, file_list)
    for path in sorted(expected - actual):
        problems.append("missing from zed/: %s" % path)
    for path in sorted(actual - expected):
        problems.append("extra in zed/: %s" % path)

    for path in sorted(expected & manifest_keys & actual):
        local_digest = sha256_file(paths.zed_dir / path)
        if local_digest != manifest.files[path]:
            problems.append("sha256 mismatch: %s" % path)

    patches = list_patches(paths)
    actual_patch_map = {"patches/%s" % name: patch_path for _num, name, patch_path in patches}
    manifest_patch_map = dict(manifest.patches)

    missing_patch_files = False
    for rel in sorted(set(manifest_patch_map.keys()) - set(actual_patch_map.keys())):
        problems.append("missing patch file: %s" % rel)
        missing_patch_files = True
    for rel in sorted(set(actual_patch_map.keys()) - set(manifest_patch_map.keys())):
        problems.append("extra patch file not in MANIFEST: %s" % rel)

    expected_patched_paths = set()
    patch_parse_ok = True
    for _num, name, patch_path in patches:
        rel = "patches/%s" % name
        if rel in manifest_patch_map:
            digest = sha256_file(patch_path)
            if digest != manifest_patch_map[rel]:
                problems.append("patch sha256 mismatch: %s" % rel)
        try:
            expected_patched_paths |= parse_and_validate_patch(patch_path, expected)
        except RuntimeError as exc:
            problems.append(str(exc))
            patch_parse_ok = False

    if manifest.patches and not manifest.upstream:
        problems.append("MANIFEST has patch entries but no upstream entries")
    if manifest.upstream and not manifest.patches:
        problems.append("MANIFEST has upstream entries without patch entries")

    for path, up_digest in sorted(manifest.upstream.items()):
        if path not in manifest.files:
            problems.append("upstream entry missing from MANIFEST file list: %s" % path)
        elif up_digest == manifest.files[path]:
            problems.append("patch not applied (upstream digest equals mirrored file): %s" % path)

    if patch_parse_ok:
        for path in sorted(expected_patched_paths - set(manifest.upstream.keys())):
            problems.append("missing upstream entry in MANIFEST: %s" % path)
        if not missing_patch_files:
            for path in sorted(set(manifest.upstream.keys()) - expected_patched_paths):
                problems.append("unexpected upstream entry in MANIFEST: %s" % path)

    return file_list, manifest, patches, problems


def linux_mount_id(path):
    """Returns the Linux mount ID for path from /proc/self/mountinfo, or None."""
    mountinfo = Path("/proc/self/mountinfo")
    if not mountinfo.is_file():
        return None
    target = os.path.realpath(str(path))
    best_len = -1
    best_id = None
    try:
        lines = mountinfo.read_text(encoding="utf-8", errors="replace").splitlines()
    except OSError:
        return None
    for line in lines:
        parts = line.split(" ")
        if len(parts) < 5:
            continue
        mp = re.sub(r"\\([0-7]{3})", lambda m: chr(int(m.group(1), 8)), parts[4])
        if mp == "/":
            matched = target.startswith("/")
        else:
            matched = (target == mp or target.startswith(mp + "/"))
        if matched and len(mp) >= best_len:
            best_len = len(mp)
            best_id = parts[0]
    return best_id


def resolve_stage_base(paths, tmp_dir):
    """Verifies tmp_dir shares st_dev and mount with zed/, falling back across bind mounts."""
    zed_stat = os.stat(paths.zed_dir)
    tmp_stat = os.stat(tmp_dir)
    if tmp_stat.st_dev != zed_stat.st_dev:
        raise RuntimeError(
            "temporary directory %s is on a different filesystem from %s"
            % (tmp_dir, paths.zed_dir)
        )

    zed_mnt = linux_mount_id(paths.zed_dir)
    tmp_mnt = linux_mount_id(tmp_dir)
    if zed_mnt is None or tmp_mnt is None or tmp_mnt == zed_mnt:
        return tmp_dir, False

    # Same st_dev but distinct bind mount (e.g. build/tmp bind-mounted separately):
    # use a sibling staging directory under tmp_dir's grandparent if on zed/'s mount.
    zed_real = Path(os.path.realpath(str(paths.zed_dir)))
    candidate_parent = Path(os.path.realpath(str(tmp_dir.parent.parent)))
    if (
        candidate_parent.is_dir()
        and candidate_parent != zed_real
        and zed_real not in candidate_parent.parents
        and os.stat(candidate_parent).st_dev == zed_stat.st_dev
        and linux_mount_id(candidate_parent) == zed_mnt
    ):
        for seq in range(0, 10000):
            name = (
                "%s-stage" % tmp_dir.name
                if seq == 0
                else "%s-stage-%d" % (tmp_dir.name, seq)
            )
            stage_base = candidate_parent / name
            try:
                stage_base.mkdir(parents=False, exist_ok=False)
                return stage_base.resolve(), True
            except FileExistsError:
                continue

    raise RuntimeError(
        "temporary directory %s is on a different mount from %s (cross-mount rename unsupported)"
        % (tmp_dir, paths.zed_dir)
    )


def stage_and_replace(paths, tmp_dir, file_list, final_bytes, manifest_bytes):
    """Atomically replaces only changed files in zed/ from same-mount staging, with rollback."""
    changes = []
    targets = [(rel, paths.zed_dir / rel, final_bytes[rel]) for rel in sorted(file_list)]
    targets.append(("MANIFEST", paths.manifest_path, manifest_bytes))

    for rel, dest, new_bytes in targets:
        if dest.is_symlink():
            raise RuntimeError("refusing to replace symlink in zed/: %s" % rel)
        existed = dest.exists()
        old_bytes = None
        if existed:
            if not dest.is_file():
                raise RuntimeError("destination in zed/ is not a regular file: %s" % rel)
            old_bytes = dest.read_bytes()
            if old_bytes == new_bytes:
                continue
        changes.append((rel, dest, new_bytes, existed, old_bytes))

    if not changes:
        return 0

    stage_base, used_separate_stage = resolve_stage_base(paths, tmp_dir)
    if used_separate_stage:
        print("stage dir: %s" % stage_base)

    stage_dir = stage_base / "stage"
    backup_dir = stage_base / "backup"
    trash_dir = stage_base / "rolled-back"

    pending = []
    for rel, dest, new_bytes, existed, old_bytes in changes:
        stage_path = stage_dir / rel
        backup_path = backup_dir / rel
        trash_path = trash_dir / rel
        stage_path.parent.mkdir(parents=True, exist_ok=True)
        stage_path.write_bytes(new_bytes)
        if existed:
            backup_path.parent.mkdir(parents=True, exist_ok=True)
            backup_path.write_bytes(old_bytes)
        else:
            trash_path.parent.mkdir(parents=True, exist_ok=True)

        pending.append(
            PendingWrite(rel, dest, new_bytes, existed, old_bytes,
                         stage_path, backup_path, trash_path)
        )

    for item in pending:
        item.dest.parent.mkdir(parents=True, exist_ok=True)

    applied = []
    in_rollback = [False]
    received_signal = [None]

    def handle_signal(signum, _frame):
        received_signal[0] = signum
        if not in_rollback[0]:
            raise SyncInterrupted(signum)

    old_sigint = signal.getsignal(signal.SIGINT)
    old_sigterm = signal.getsignal(signal.SIGTERM)
    signal.signal(signal.SIGINT, handle_signal)
    signal.signal(signal.SIGTERM, handle_signal)

    try:
        for item in pending:
            if received_signal[0] is not None:
                raise SyncInterrupted(received_signal[0])
            applied.append(item)
            os.replace(str(item.stage_path), str(item.dest))
            if received_signal[0] is not None:
                raise SyncInterrupted(received_signal[0])
    except BaseException as exc:
        in_rollback[0] = True
        rollback_errors = []
        for item in reversed(applied):
            try:
                if item.existed:
                    os.replace(str(item.backup_path), str(item.dest))
                elif item.dest.exists():
                    os.replace(str(item.dest), str(item.trash_path))
            except OSError as rb_exc:
                rollback_errors.append("%s: %s" % (item.rel, rb_exc))
        if rollback_errors:
            raise RuntimeError(
                "sync aborted (%s); rollback errors: %s"
                % (exc, "; ".join(rollback_errors))
            )
        raise RuntimeError("sync aborted and rolled back: %s" % exc)
    finally:
        signal.signal(signal.SIGINT, old_sigint)
        signal.signal(signal.SIGTERM, old_sigterm)

    return len(pending)


def run_mmap_admission_test(paths, skip_tests):
    """Runs tests/mmap-admission/run.sh unless explicitly skipped on a non-default tree."""
    if skip_tests:
        print("zed-sync: skipped host tests (mmap-admission)")
        return 0
    if not paths.mmap_test_script.is_file():
        print("zed-sync: missing mmap-admission script: %s" % paths.mmap_test_script, file=sys.stderr)
        return 1
    proc = subprocess.run(["/bin/sh", str(paths.mmap_test_script)])
    return proc.returncode


def cmd_sync(paths, repo_dir, commit_arg, skip_tests):
    """Copies zed/FILES from git objects, applies patches/ in temp dir, and updates zed/."""
    file_list = sorted(read_file_list(paths))
    patches = list_patches(paths)
    commit = git_rev_parse(repo_dir, commit_arg)

    tmp_dir = create_temp_dir(paths, "zed-sync")
    try:
        if os.stat(tmp_dir).st_dev != os.stat(paths.zed_dir).st_dev:
            raise RuntimeError(
                "temporary directory %s is on a different filesystem from %s"
                % (tmp_dir, paths.zed_dir)
            )
        zed_mnt = linux_mount_id(paths.zed_dir)
        tmp_mnt = linux_mount_id(tmp_dir)
        if zed_mnt is not None and tmp_mnt is not None and tmp_mnt != zed_mnt:
            fallback_parent = Path(os.path.realpath(str(tmp_dir.parent.parent)))
            zed_real = Path(os.path.realpath(str(paths.zed_dir)))
            if not (
                fallback_parent.is_dir()
                and fallback_parent != zed_real
                and zed_real not in fallback_parent.parents
                and os.stat(fallback_parent).st_dev == os.stat(paths.zed_dir).st_dev
                and linux_mount_id(fallback_parent) == zed_mnt
            ):
                raise RuntimeError(
                    "temporary directory %s is on a different mount from %s"
                    % (tmp_dir, paths.zed_dir)
                )

        upstream_bytes = {}
        for rel in file_list:
            upstream_bytes[rel] = git_show_bytes(repo_dir, commit, rel)

        final_bytes, final_sha, upstream_sha, patched_paths = apply_patches_in_temp(
            tmp_dir, file_list, upstream_bytes, patches
        )
        manifest_bytes = build_manifest_bytes(
            commit, file_list, final_sha, upstream_sha, patched_paths, patches
        )

        replaced = stage_and_replace(paths, tmp_dir, file_list, final_bytes, manifest_bytes)

        _fl, _man, _pat, problems = verify_local(paths)
        if problems:
            for line in problems:
                print(line, file=sys.stderr)
            return 1

        test_rc = run_mmap_admission_test(paths, skip_tests)
        if test_rc != 0:
            print(
                "zed-sync: mmap-admission test failed (rc=%d); restore zed/ from git (e.g. git restore %s)"
                % (test_rc, paths.zed_dir),
                file=sys.stderr,
            )
            return 1

        print(
            "synced %d files (%d patches, %d updated) from zedBSD %s"
            % (len(file_list), len(patches), replaced, commit)
        )
        return 0
    finally:
        print("temp dir: %s" % tmp_dir)


def cmd_check(paths, repo_dir, skip_tests):
    """Verifies zed/ against FILES, MANIFEST, patches/, and optionally upstream git objects."""
    file_list, manifest, patches, problems = verify_local(paths)

    if problems:
        for line in problems:
            print(line, file=sys.stderr)
        return 1

    if repo_dir is None:
        return 0

    resolved = git_rev_parse(repo_dir, manifest.commit)
    if resolved != manifest.commit:
        print("commit mismatch: %s != %s" % (resolved, manifest.commit), file=sys.stderr)
        return 1

    upstream_bytes = {}
    for path in sorted(file_list):
        try:
            data = git_show_bytes(repo_dir, manifest.commit, path)
        except RuntimeError as exc:
            problems.append(str(exc))
            continue
        upstream_bytes[path] = data
        expected_upstream = manifest.upstream.get(path, manifest.files[path])
        if sha256_bytes(data) != expected_upstream:
            problems.append("upstream mismatch at %s: %s" % (manifest.commit, path))

    if problems:
        for line in problems:
            print(line, file=sys.stderr)
        return 1

    tmp_dir = create_temp_dir(paths, "zed-sync-check")
    try:
        reconstructed, _final_sha, _up_sha, _patched_paths = apply_patches_in_temp(
            tmp_dir, sorted(file_list), upstream_bytes, patches
        )
        for path in sorted(file_list):
            local_bytes = (paths.zed_dir / path).read_bytes()
            if local_bytes != reconstructed[path]:
                problems.append("mirror does not match re-applied patches: %s" % path)
    finally:
        print("temp dir: %s" % tmp_dir)

    if problems:
        for line in problems:
            print(line, file=sys.stderr)
        return 1

    if skip_tests:
        print("zed-sync: skipped host tests (kapi-check, mmap-admission)")
        return 0

    if not paths.kapi_check_script.is_file():
        print("missing kapi-check script: %s" % paths.kapi_check_script, file=sys.stderr)
        return 1
    kapi_proc = subprocess.run(
        ["/bin/sh", str(paths.kapi_check_script), str(repo_dir), manifest.commit],
    )
    if kapi_proc.returncode != 0:
        return kapi_proc.returncode

    mmap_rc = run_mmap_admission_test(paths, False)
    if mmap_rc != 0:
        return mmap_rc

    return 0


def resolve_include(paths, src_rel, kind, inc, file_set):
    """Checks whether an include from src_rel resolves in kapi/, compat/, or zed/."""
    if kind == '"':
        rel_dir = posixpath.dirname(src_rel)
        candidate = posixpath.normpath(posixpath.join(rel_dir, inc))
        if candidate in file_set and (paths.zed_dir / candidate).is_file():
            return True

    if (paths.kapi_dir / inc).is_file():
        return True
    if (paths.compat_dir / inc).is_file():
        return True

    for prefix in ("include", "src", ""):
        candidate = posixpath.normpath(posixpath.join(prefix, inc)) if prefix else posixpath.normpath(inc)
        if candidate in file_set and (paths.zed_dir / candidate).is_file():
            return True

    return False


def cmd_deps(paths):
    """Checks that every #include in zed/FILES resolves in kapi/, compat/, or zed/."""
    file_list = read_file_list(paths)
    file_set = set(file_list)
    missing = []

    for rel in sorted(file_list):
        full = paths.zed_dir / rel
        if not full.is_file():
            missing.append("missing file: %s" % rel)
            continue
        if not rel.endswith((".c", ".h", ".inc")):
            continue
        text = full.read_text(encoding="utf-8", errors="replace")
        stripped = COMMENT_RE.sub("", text)
        for kind, inc in INCLUDE_RE.findall(stripped):
            if not resolve_include(paths, rel, kind, inc, file_set):
                missing.append("%s: missing include %s%s%s" % (
                    rel, kind, inc, ">" if kind == "<" else '"'))

    if missing:
        for line in missing:
            print(line, file=sys.stderr)
        return 1

    return 0


def cmd_behind(paths, repo_dir):
    """Lists mirrored files whose pre-patch upstream content differs from upstream main."""
    file_list = sorted(read_file_list(paths))
    manifest = read_manifest(paths)
    main_sha = git_rev_parse(repo_dir, "main")

    for path in file_list:
        try:
            upstream = git_show_bytes(repo_dir, main_sha, path)
        except RuntimeError:
            print("removed in main: %s" % path)
            continue
        recorded_upstream = manifest.upstream.get(path, manifest.files.get(path))
        if sha256_bytes(upstream) != recorded_upstream:
            print(path)
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Synchronize and verify mirrored zedBSD GPU sources."
    )
    parser.add_argument("--from", dest="repo_dir", help="Path to upstream zedBSD git repository")
    parser.add_argument("--commit", help="Upstream commit SHA to sync from")
    parser.add_argument("--check", action="store_true", help="Verify zed/ against FILES, MANIFEST, and patches/")
    parser.add_argument("--deps", action="store_true", help="Verify #include closure of zed/FILES")
    parser.add_argument("--behind", action="store_true", help="List mirrored files differing from upstream main")
    parser.add_argument(
        "--root",
        default=os.environ.get("ZED_SYNC_ROOT"),
        help="Override vendor driver root directory (defaults to script parent)",
    )
    parser.add_argument(
        "--tmp-dir",
        dest="tmp_dir",
        default=os.environ.get("ZED_SYNC_TMPDIR"),
        help="Override base directory for temporary sync directories",
    )
    parser.add_argument(
        "--skip-tests",
        action="store_true",
        help="Skip host tests (allowed only when --root points outside the real driver tree)",
    )
    args = parser.parse_args(argv)

    modes = sum(bool(x) for x in (args.commit is not None, args.check, args.deps, args.behind))
    if modes != 1:
        parser.error("specify exactly one of --commit, --check, --deps, or --behind")

    root = Path(args.root).resolve() if args.root else DEFAULT_ROOT.resolve()
    paths = SyncPaths(root, args.tmp_dir)

    if args.skip_tests and paths.root == DEFAULT_ROOT.resolve():
        print("zed-sync: --skip-tests is not allowed on the real driver tree", file=sys.stderr)
        return 1

    try:
        if args.commit is not None:
            if not args.repo_dir:
                parser.error("--commit requires --from DIR")
            return cmd_sync(paths, Path(args.repo_dir), args.commit, args.skip_tests)
        if args.check:
            repo = Path(args.repo_dir) if args.repo_dir else None
            return cmd_check(paths, repo, args.skip_tests)
        if args.deps:
            return cmd_deps(paths)
        if args.behind:
            if not args.repo_dir:
                parser.error("--behind requires --from DIR")
            return cmd_behind(paths, Path(args.repo_dir))
    except RuntimeError as exc:
        print("zed-sync: %s" % exc, file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
