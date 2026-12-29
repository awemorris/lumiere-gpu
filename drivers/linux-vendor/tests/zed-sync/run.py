#!/usr/bin/python3
# SPDX-License-Identifier: Zlib
#
# Lumiere GPU
# Copyright (C) 2026 Awe Morris
#
# Self-contained host test suite for tools/zed-sync.py.
#
# Builds a small synthetic upstream git repository and synthetic mirror trees
# under the worktree's build/tmp/ directory (inside the repository checkout so
# the git-apply repository-discovery trap is active) and verifies patch
# application, rollback, crash recovery, manifest checks, and --behind.
# Never deletes files or directories.

import hashlib
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
VENDOR_DIR = HERE.parent.parent
REPO_TOP = VENDOR_DIR.parent.parent
ZED_SYNC_SCRIPT = VENDOR_DIR / "tools" / "zed-sync.py"
PYTHON = "/usr/bin/python3"


def sha256_bytes(data):
    """Returns lowercase hex SHA-256 of bytes."""
    return hashlib.sha256(data).hexdigest()


def run_cmd(cmd, cwd=None, env=None):
    """Runs a subprocess and captures stdout/stderr."""
    return subprocess.run(
        cmd,
        cwd=str(cwd) if cwd is not None else None,
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        errors="replace",
    )


def git_run(repo_dir, *args, env=None):
    """Runs git in repo_dir and raises AssertionError on failure."""
    full_env = dict(os.environ if env is None else env)
    full_env["LC_ALL"] = "C"
    for key in ("GIT_DIR", "GIT_WORK_TREE", "GIT_INDEX_FILE", "GIT_CEILING_DIRECTORIES"):
        full_env.pop(key, None)
    proc = run_cmd(["git", "-C", str(repo_dir)] + list(args), env=full_env)
    if proc.returncode != 0:
        raise AssertionError(
            "git %s failed (rc=%d): %s %s"
            % (" ".join(args), proc.returncode, proc.stdout, proc.stderr)
        )
    return proc.stdout


def git_commit_files(repo_dir, files_map, message, modes=None):
    """Writes files_map into repo_dir, stages them, commits, and returns 40-hex SHA."""
    modes = modes or {}
    for rel, content in files_map.items():
        path = repo_dir / rel
        path.parent.mkdir(parents=True, exist_ok=True)
        if isinstance(content, str):
            data = content.encode("utf-8")
        else:
            data = content
        path.write_bytes(data)
        if rel in modes:
            os.chmod(path, modes[rel])
        git_run(repo_dir, "add", rel)
    git_run(
        repo_dir,
        "-c", "user.name=Test Author",
        "-c", "user.email=test@example.invalid",
        "commit", "-m", message,
    )
    return git_run(repo_dir, "rev-parse", "HEAD").strip()


def snapshot_zed(zed_dir):
    """Returns a sorted dict[rel_path -> sha256] of every file under zed_dir."""
    snap = {}
    for dirpath, _dirnames, filenames in os.walk(zed_dir):
        for name in filenames:
            full = Path(dirpath) / name
            rel = full.relative_to(zed_dir).as_posix()
            snap[rel] = sha256_bytes(full.read_bytes())
    return dict(sorted(snap.items()))


def stat_zed(zed_dir):
    """Returns dict[rel_path -> (ino, mtime_ns, sha256)] for every file under zed_dir."""
    info = {}
    for dirpath, _dirnames, filenames in os.walk(zed_dir):
        for name in filenames:
            full = Path(dirpath) / name
            rel = full.relative_to(zed_dir).as_posix()
            st = os.stat(full)
            info[rel] = (st.st_ino, st.st_mtime_ns, sha256_bytes(full.read_bytes()))
    return dict(sorted(info.items()))


def copy_mirror_tree(src_root, dst_root, skip_patches=None):
    """Copies zed/ and patches/ from src_root to dst_root without removing anything."""
    skip_patches = set(skip_patches or ())
    for sub in ("zed", "patches"):
        src_sub = src_root / sub
        if not src_sub.is_dir():
            continue
        for dirpath, _dirnames, filenames in os.walk(src_sub):
            for name in filenames:
                src_file = Path(dirpath) / name
                rel = src_file.relative_to(src_sub)
                if sub == "patches" and name in skip_patches:
                    continue
                dst_file = dst_root / sub / rel
                dst_file.parent.mkdir(parents=True, exist_ok=True)
                dst_file.write_bytes(src_file.read_bytes())


def create_synthetic_root(base_dir, name, file_list, patches_map=None):
    """Creates a synthetic vendor root directory with zed/FILES and optional patches/."""
    root = base_dir / name
    zed_dir = root / "zed"
    zed_dir.mkdir(parents=True, exist_ok=False)
    (zed_dir / "FILES").write_text("\n".join(file_list) + "\n", encoding="utf-8")
    if patches_map is not None:
        patches_dir = root / "patches"
        patches_dir.mkdir(parents=True, exist_ok=False)
        for pname, pcontent in patches_map.items():
            data = pcontent.encode("utf-8") if isinstance(pcontent, str) else pcontent
            (patches_dir / pname).write_bytes(data)
    return root


def run_zed_sync(root, args, script=None, env=None, tmp_dir=None):
    """Runs zed-sync.py against a synthetic root."""
    script_path = script if script is not None else ZED_SYNC_SCRIPT
    cmd = [PYTHON, "-I", str(script_path), "--root", str(root)]
    if tmp_dir is not None:
        cmd.extend(["--tmp-dir", str(tmp_dir)])
    cmd.extend(args)
    return run_cmd(cmd, cwd=root, env=env)


def run_fault_child(root, upstream_dir, commit, fault_mode, fault_index, ready_file=None):
    """Spawns a child that wraps os.replace in zed-sync.py to inject exceptions or pauses."""
    wrapper = r"""
import importlib.util
import os
import sys
import time
from pathlib import Path

script_path = sys.argv[1]
zed_dir = Path(sys.argv[2]).resolve()
fault_mode = sys.argv[3]
fault_index = int(sys.argv[4])
ready_file = sys.argv[5]
sync_argv = sys.argv[6:]

spec = importlib.util.spec_from_file_location("zed_sync_mod", script_path)
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)

real_replace = mod.os.replace
counter = [0]

def wrapped_replace(src, dst):
    dst_path = Path(dst).resolve()
    in_zed = False
    try:
        dst_path.relative_to(zed_dir)
        in_zed = True
    except ValueError:
        in_zed = False

    if in_zed:
        counter[0] += 1
        idx = counter[0]
        if fault_mode == "exc" and idx == fault_index:
            raise OSError("injected replacement error at step %d" % idx)
        if fault_mode == "pause_before" and idx == fault_index:
            Path(ready_file).write_text("ready\n", encoding="utf-8")
            while True:
                time.sleep(0.05)
        result = real_replace(src, dst)
        if fault_mode == "pause_after" and idx == fault_index:
            Path(ready_file).write_text("ready\n", encoding="utf-8")
            while True:
                time.sleep(0.05)
        return result
    return real_replace(src, dst)

mod.os.replace = wrapped_replace
sys.exit(mod.main(sync_argv))
"""
    cmd = [
        PYTHON, "-I", "-c", wrapper,
        str(ZED_SYNC_SCRIPT),
        str(root / "zed"),
        fault_mode,
        str(fault_index),
        str(ready_file) if ready_file is not None else "",
        "--root", str(root),
        "--from", str(upstream_dir),
        "--commit", commit,
        "--skip-tests",
    ]
    return subprocess.Popen(
        cmd,
        cwd=str(root),
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )


def wait_for_file(path, timeout_s=10.0):
    """Waits until path exists on disk or raises AssertionError."""
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if path.is_file():
            return
        time.sleep(0.02)
    raise AssertionError("timed out waiting for %s" % path)


def build_upstream_repo(base_dir):
    """Creates a synthetic upstream git repository with 3 files and multiple commits."""
    repo = base_dir / "upstream"
    repo.mkdir(parents=True, exist_ok=False)
    git_run(repo, "init", "-b", "main")

    # Commit 1: base version of 3 mirrored files (plus 1 unmirrored file).
    files_v1 = {
        "src/alpha.c": (
            "/* alpha v1 */\n"
            "int alpha_mode(void)\n"
            "{\n"
            "\treturn 1;\n"
            "}\n"
            "int alpha_extra(void)\n"
            "{\n"
            "\treturn 10;\n"
            "}\n"
        ),
        "src/beta.c": (
            "/* beta v1 */\n"
            "int beta_value(void)\n"
            "{\n"
            "\treturn 20;\n"
            "}\n"
        ),
        "include/gamma.h": (
            "/* gamma v1 */\n"
            "#define GAMMA_CONST 100\n"
        ),
        "src/untracked.c": "int untracked(void) { return 0; }\n",
    }
    c1 = git_commit_files(repo, files_v1, "v1 base")

    # Branch for generating patch 1 (changes alpha_mode return 1 -> 2).
    git_run(repo, "checkout", "-b", "p1-branch", c1)
    files_p1 = dict(files_v1)
    files_p1["src/alpha.c"] = (
        "/* alpha v1 */\n"
        "int alpha_mode(void)\n"
        "{\n"
        "\treturn 2;\n"
        "}\n"
        "int alpha_extra(void)\n"
        "{\n"
        "\treturn 10;\n"
        "}\n"
    )
    c_p1 = git_commit_files(repo, files_p1, "apply p1")
    patch1_diff = git_run(repo, "diff", c1, c_p1, "--", "src/alpha.c")

    # Commit on top of p1 for generating patch 2 (builds on patch 1's output!).
    files_p2 = dict(files_p1)
    files_p2["src/alpha.c"] = (
        "/* alpha v1 */\n"
        "int alpha_mode(void)\n"
        "{\n"
        "\treturn 2 + 3;\n"
        "}\n"
        "int alpha_extra(void)\n"
        "{\n"
        "\treturn 10;\n"
        "}\n"
    )
    c_p2 = git_commit_files(repo, files_p2, "apply p2 on p1")
    patch2_diff = git_run(repo, "diff", c_p1, c_p2, "--", "src/alpha.c")

    # Trailing-whitespace patch for .gitconfig test (item 13).
    git_run(repo, "checkout", "-b", "ws-branch", c1)
    files_ws = dict(files_v1)
    files_ws["src/alpha.c"] = (
        "/* alpha v1 */\n"
        "int alpha_mode(void)\n"
        "{\n"
        "\treturn 2;   \n"
        "}\n"
        "int alpha_extra(void)\n"
        "{\n"
        "\treturn 10;\n"
        "}\n"
    )
    c_ws = git_commit_files(repo, files_ws, "trailing ws patch")
    patch_ws_diff = git_run(repo, "diff", c1, c_ws, "--", "src/alpha.c")

    # Branch for context mismatch (item 4).
    git_run(repo, "checkout", "-b", "conflict-branch", c1)
    files_conflict = dict(files_v1)
    files_conflict["src/alpha.c"] = (
        "/* alpha completely rewritten */\n"
        "int alpha_new_signature(int x)\n"
        "{\n"
        "\treturn x + 99;\n"
        "}\n"
    )
    c_conflict = git_commit_files(repo, files_conflict, "conflict context")

    # Branch where ALL 3 mirrored files change while keeping patch1 context intact (for items 6 & 7).
    git_run(repo, "checkout", "-b", "all-change-branch", c1)
    files_v2 = {
        "src/alpha.c": (
            "/* alpha v1 */\n"
            "int alpha_mode(void)\n"
            "{\n"
            "\treturn 1;\n"
            "}\n"
            "int alpha_extra(void)\n"
            "{\n"
            "\treturn 11;\n"
            "}\n"
        ),
        "src/beta.c": (
            "/* beta v2 */\n"
            "int beta_value(void)\n"
            "{\n"
            "\treturn 22;\n"
            "}\n"
        ),
        "include/gamma.h": (
            "/* gamma v2 */\n"
            "#define GAMMA_CONST 200\n"
        ),
    }
    c_all_change = git_commit_files(repo, files_v2, "v2 change all three")

    # Branch with forbidden patches for item 11.
    git_run(repo, "checkout", "-b", "bad-patches", c1)
    # 11a: untracked file not in FILES
    c_untracked = git_commit_files(
        repo, {"src/untracked.c": "int untracked(void) { return 42; }\n"}, "edit untracked"
    )
    patch_not_in_files = git_run(repo, "diff", c1, c_untracked, "--", "src/untracked.c")

    # 11b: add new file
    git_run(repo, "checkout", "-B", "bad-add", c1)
    c_add = git_commit_files(repo, {"src/added.c": "int added(void) { return 1; }\n"}, "add file")
    patch_add = git_run(repo, "diff", c1, c_add)

    # 11c: delete file
    git_run(repo, "checkout", "-B", "bad-del", c1)
    git_run(repo, "rm", "src/beta.c")
    git_run(
        repo,
        "-c", "user.name=Test Author",
        "-c", "user.email=test@example.invalid",
        "commit", "-m", "delete beta",
    )
    c_del = git_run(repo, "rev-parse", "HEAD").strip()
    patch_del = git_run(repo, "diff", c1, c_del)

    # 11d: rename file
    git_run(repo, "checkout", "-B", "bad-rename", c1)
    git_run(repo, "mv", "src/beta.c", "src/beta-renamed.c")
    git_run(
        repo,
        "-c", "user.name=Test Author",
        "-c", "user.email=test@example.invalid",
        "commit", "-m", "rename beta",
    )
    c_rename = git_run(repo, "rev-parse", "HEAD").strip()
    patch_rename = git_run(repo, "diff", "-M", c1, c_rename)

    # 11e: mode change only, and mode + content change
    git_run(repo, "checkout", "-B", "bad-mode-only", c1)
    os.chmod(repo / "src/beta.c", 0o755)
    git_run(repo, "add", "src/beta.c")
    git_run(
        repo,
        "-c", "user.name=Test Author",
        "-c", "user.email=test@example.invalid",
        "commit", "-m", "mode only",
    )
    c_mode_only = git_run(repo, "rev-parse", "HEAD").strip()
    patch_mode_only = git_run(repo, "diff", c1, c_mode_only)

    git_run(repo, "checkout", "-B", "bad-mode-content", c1)
    c_mode_content = git_commit_files(
        repo,
        {"src/beta.c": "/* beta exec */\nint beta_value(void)\n{\n\treturn 29;\n}\n"},
        "mode and content",
        modes={"src/beta.c": 0o755},
    )
    patch_mode_content = git_run(repo, "diff", c1, c_mode_content)

    # Return main to c1 for initial tests (item 14 advances main later).
    git_run(repo, "checkout", "main")

    header = (
        "SPDX-License-Identifier: Zlib\n"
        "Synthetic patch description line.\n\n"
    )
    return {
        "repo": repo,
        "files": ["include/gamma.h", "src/alpha.c", "src/beta.c"],
        "c1": c1,
        "c_p1": c_p1,
        "c_conflict": c_conflict,
        "c_all_change": c_all_change,
        "files_v1": files_v1,
        "files_p1": files_p1,
        "files_p2": files_p2,
        "files_ws": files_ws,
        "patch1": header + patch1_diff,
        "patch2": header + patch2_diff,
        "patch_ws": header + patch_ws_diff,
        "patch_bad_ctx": header + patch1_diff.replace("return 1;", "return 999;"),
        "patch_not_in_files": header + patch_not_in_files,
        "patch_add": header + patch_add,
        "patch_del": header + patch_del,
        "patch_rename": header + patch_rename,
        "patch_mode_only": header + patch_mode_only,
        "patch_mode_content": header + patch_mode_content,
    }


def main():
    tmp_root = (REPO_TOP / "build" / "tmp").resolve()
    tmp_root.mkdir(parents=True, exist_ok=True)
    work_base = None
    pid = os.getpid()
    for seq in range(0, 10000):
        name = "zed-sync-test-%d" % pid if seq == 0 else "zed-sync-test-%d-%d" % (pid, seq)
        candidate = tmp_root / name
        try:
            candidate.mkdir(parents=False, exist_ok=False)
            work_base = candidate.resolve()
            break
        except FileExistsError:
            continue
    assert work_base is not None, "failed to create unique workdir"
    print("zed-sync test workdir: %s" % work_base)

    up = build_upstream_repo(work_base)
    repo = up["repo"]
    file_list = up["files"]
    passed = 0

    def record(num, label):
        nonlocal passed
        passed += 1
        print("PASS [%02d] %s" % (num, label))

    # --- Item 1: 0, 1, and 2 chained patches inside worktree build/tmp (trap layout) ---
    root_0 = create_synthetic_root(work_base, "case01_0", file_list, patches_map={})
    r = run_zed_sync(root_0, ["--from", str(repo), "--commit", up["c1"], "--skip-tests"])
    assert r.returncode == 0, "case01_0 sync failed: %s %s" % (r.stdout, r.stderr)
    assert "skipped host tests" in r.stdout, "missing skip line: %s" % r.stdout
    assert "temp dir:" in r.stdout, "missing temp dir line: %s" % r.stdout
    assert (root_0 / "zed/src/alpha.c").read_text() == up["files_v1"]["src/alpha.c"]
    assert run_zed_sync(root_0, ["--check"]).returncode == 0
    r = run_zed_sync(root_0, ["--check", "--from", str(repo), "--skip-tests"])
    assert r.returncode == 0, "case01_0 check --from failed: %s %s" % (r.stdout, r.stderr)
    manifest0 = (root_0 / "zed/MANIFEST").read_text()
    assert "\nupstream " not in manifest0 and "\npatch " not in manifest0

    root_1 = create_synthetic_root(
        work_base, "case01_1", file_list,
        patches_map={"0001-alpha-two.patch": up["patch1"]},
    )
    r = run_zed_sync(root_1, ["--from", str(repo), "--commit", up["c1"], "--skip-tests"])
    assert r.returncode == 0, "case01_1 sync failed: %s %s" % (r.stdout, r.stderr)
    assert (root_1 / "zed/src/alpha.c").read_text() == up["files_p1"]["src/alpha.c"]
    assert run_zed_sync(root_1, ["--check"]).returncode == 0
    r = run_zed_sync(root_1, ["--check", "--from", str(repo), "--skip-tests"])
    assert r.returncode == 0, "case01_1 check --from failed: %s %s" % (r.stdout, r.stderr)
    manifest1 = (root_1 / "zed/MANIFEST").read_text()
    assert "upstream %s  src/alpha.c\n" % sha256_bytes(up["files_v1"]["src/alpha.c"].encode()) in manifest1
    assert "patch %s  patches/0001-alpha-two.patch\n" % sha256_bytes(up["patch1"].encode()) in manifest1

    root_2 = create_synthetic_root(
        work_base, "case01_2", file_list,
        patches_map={
            "0001-alpha-two.patch": up["patch1"],
            "0002-alpha-five.patch": up["patch2"],
        },
    )
    r = run_zed_sync(root_2, ["--from", str(repo), "--commit", up["c1"], "--skip-tests"])
    assert r.returncode == 0, "case01_2 sync failed: %s %s" % (r.stdout, r.stderr)
    assert (root_2 / "zed/src/alpha.c").read_text() == up["files_p2"]["src/alpha.c"]
    assert run_zed_sync(root_2, ["--check"]).returncode == 0
    r = run_zed_sync(root_2, ["--check", "--from", str(repo), "--skip-tests"])
    assert r.returncode == 0, "case01_2 check --from failed: %s %s" % (r.stdout, r.stderr)
    manifest2 = (root_2 / "zed/MANIFEST").read_text()
    assert "upstream %s  src/alpha.c\n" % sha256_bytes(up["files_v1"]["src/alpha.c"].encode()) in manifest2
    assert "patches/0001-alpha-two.patch\n" in manifest2
    assert "patches/0002-alpha-five.patch\n" in manifest2
    record(1, "0, 1, and 2 chained patches under build/tmp trap")

    # --- Item 2: Re-sync same commit leaves every file and MANIFEST byte-identical ---
    before_stat = stat_zed(root_2 / "zed")
    r = run_zed_sync(root_2, ["--from", str(repo), "--commit", up["c1"], "--skip-tests"])
    assert r.returncode == 0, "case02 re-sync failed: %s %s" % (r.stdout, r.stderr)
    after_stat = stat_zed(root_2 / "zed")
    assert before_stat == after_stat, "case02 re-sync modified files: %s vs %s" % (before_stat, after_stat)
    record(2, "re-sync same commit leaves zed/ and MANIFEST untouched")

    # --- Item 3: Double-apply (commit already has patch1) fails with rc 1, zed/ unchanged ---
    before_snap = snapshot_zed(root_1 / "zed")
    r = run_zed_sync(root_1, ["--from", str(repo), "--commit", up["c_p1"], "--skip-tests"])
    assert r.returncode == 1, "case03 expected rc 1, got %d" % r.returncode
    assert snapshot_zed(root_1 / "zed") == before_snap
    assert run_zed_sync(root_1, ["--check"]).returncode == 0
    record(3, "double-apply rejected with rc 1 and zed/ unchanged")

    # --- Item 4: Patch context mismatch fails with rc 1, zed/ unchanged ---
    before_snap = snapshot_zed(root_1 / "zed")
    r = run_zed_sync(root_1, ["--from", str(repo), "--commit", up["c_conflict"], "--skip-tests"])
    assert r.returncode == 1, "case04 expected rc 1, got %d" % r.returncode
    assert snapshot_zed(root_1 / "zed") == before_snap
    assert run_zed_sync(root_1, ["--check"]).returncode == 0
    record(4, "upstream context mismatch rejected with rc 1 and zed/ unchanged")

    # --- Item 5: 1st patch applies, 2nd fails -> rc 1, zed/ unchanged ---
    root_5 = work_base / "case05"
    copy_mirror_tree(root_1, root_5)
    (root_5 / "patches/0002-bad-second.patch").write_text(up["patch_bad_ctx"], encoding="utf-8")
    before_snap = snapshot_zed(root_5 / "zed")
    r = run_zed_sync(root_5, ["--from", str(repo), "--commit", up["c_all_change"], "--skip-tests"])
    assert r.returncode == 1, "case05 expected rc 1, got %d" % r.returncode
    assert snapshot_zed(root_5 / "zed") == before_snap
    record(5, "second-patch failure leaves zed/ unchanged")

    # --- Item 6: Mid-replace exception and SIGTERM at 1st, middle, and MANIFEST -> rollback ---
    # Syncing from c1 to c_all_change replaces 4 items: gamma.h (1), alpha.c (2), beta.c (3), MANIFEST (4).
    for idx_label, target_idx in (("first", 1), ("middle", 2), ("manifest", 4)):
        root_6e = work_base / ("case06_exc_%s" % idx_label)
        copy_mirror_tree(root_1, root_6e)
        before_snap = snapshot_zed(root_6e / "zed")
        child = run_fault_child(root_6e, repo, up["c_all_change"], "exc", target_idx)
        out, err = child.communicate(timeout=30)
        assert child.returncode != 0, "case06 exc %s expected non-zero rc: %s %s" % (idx_label, out, err)
        assert snapshot_zed(root_6e / "zed") == before_snap, "case06 exc %s zed/ changed" % idx_label
        assert run_zed_sync(root_6e, ["--check"]).returncode == 0

        root_6s = work_base / ("case06_sigterm_%s" % idx_label)
        copy_mirror_tree(root_1, root_6s)
        before_snap = snapshot_zed(root_6s / "zed")
        ready = work_base / ("ready_sigterm_%s" % idx_label)
        child = run_fault_child(root_6s, repo, up["c_all_change"], "pause_before", target_idx, ready)
        wait_for_file(ready)
        child.send_signal(signal.SIGTERM)
        out, err = child.communicate(timeout=30)
        assert child.returncode != 0, "case06 sigterm %s expected non-zero rc" % idx_label
        assert snapshot_zed(root_6s / "zed") == before_snap, "case06 sigterm %s zed/ changed" % idx_label
        assert run_zed_sync(root_6s, ["--check"]).returncode == 0

    # Also verify rollback of a newly added file (moves it out of zed/).
    root_6n = create_synthetic_root(
        work_base, "case06_newfile_rollback", file_list,
        patches_map={"0001-alpha-two.patch": up["patch1"]},
    )
    before_snap = snapshot_zed(root_6n / "zed")
    child = run_fault_child(root_6n, repo, up["c1"], "exc", 3)
    out, err = child.communicate(timeout=30)
    assert child.returncode != 0
    assert snapshot_zed(root_6n / "zed") == before_snap, "new-file rollback left files in zed/"
    record(6, "exception and SIGTERM at 1st/middle/MANIFEST roll back cleanly")

    # --- Item 7: SIGKILL after 1st, middle, and right before MANIFEST -> --check fails, retry recovers ---
    expected_root_v2 = work_base / "case07_expected"
    copy_mirror_tree(root_1, expected_root_v2)
    r = run_zed_sync(expected_root_v2, ["--from", str(repo), "--commit", up["c_all_change"], "--skip-tests"])
    assert r.returncode == 0
    expected_v2_snap = snapshot_zed(expected_root_v2 / "zed")
    allowed_names = {"FILES", "MANIFEST"} | set(file_list)

    for idx_label, mode, target_idx in (
        ("first", "pause_after", 1),
        ("middle", "pause_after", 2),
        ("before_manifest", "pause_before", 4),
    ):
        root_7 = work_base / ("case07_sigkill_%s" % idx_label)
        copy_mirror_tree(root_1, root_7)
        ready = work_base / ("ready_sigkill_%s" % idx_label)
        child = run_fault_child(root_7, repo, up["c_all_change"], mode, target_idx, ready)
        wait_for_file(ready)
        child.send_signal(signal.SIGKILL)
        child.communicate(timeout=30)
        assert child.returncode == -signal.SIGKILL

        present = set(snapshot_zed(root_7 / "zed").keys())
        assert present == allowed_names, "case07 %s extra/missing files: %s" % (idx_label, present)
        r_chk = run_zed_sync(root_7, ["--check"])
        assert r_chk.returncode == 1, "case07 %s expected --check rc 1 after SIGKILL" % idx_label

        r_retry = run_zed_sync(root_7, ["--from", str(repo), "--commit", up["c_all_change"], "--skip-tests"])
        assert r_retry.returncode == 0, "case07 %s retry sync failed: %s %s" % (idx_label, r_retry.stdout, r_retry.stderr)
        assert snapshot_zed(root_7 / "zed") == expected_v2_snap
        assert run_zed_sync(root_7, ["--check"]).returncode == 0
        assert run_zed_sync(root_7, ["--check", "--from", str(repo), "--skip-tests"]).returncode == 0
    record(7, "SIGKILL at 1st/middle/pre-MANIFEST leaves no stray files and retry recovers")

    # --- Item 8: Tampered file, tampered patch, extra/missing patch, missing upstream/patch MANIFEST lines ---
    # 8a: 1-byte change in patched file
    root_8a = work_base / "case08_a_file"
    copy_mirror_tree(root_1, root_8a)
    data = bytearray((root_8a / "zed/src/alpha.c").read_bytes())
    data[0] ^= 1
    (root_8a / "zed/src/alpha.c").write_bytes(bytes(data))
    r = run_zed_sync(root_8a, ["--check"])
    assert r.returncode == 1 and "src/alpha.c" in r.stderr, "8a failed: rc=%d err=%s" % (r.returncode, r.stderr)

    # 8b: 1-byte change in patch file
    root_8b = work_base / "case08_b_patch"
    copy_mirror_tree(root_1, root_8b)
    pdata = bytearray((root_8b / "patches/0001-alpha-two.patch").read_bytes())
    pdata[0] ^= 1
    (root_8b / "patches/0001-alpha-two.patch").write_bytes(bytes(pdata))
    r = run_zed_sync(root_8b, ["--check"])
    assert r.returncode == 1 and "0001-alpha-two.patch" in r.stderr, "8b failed: rc=%d err=%s" % (r.returncode, r.stderr)

    # 8c: extra patch file in patches/
    root_8c = work_base / "case08_c_extra_patch"
    copy_mirror_tree(root_1, root_8c)
    (root_8c / "patches/0002-alpha-five.patch").write_text(up["patch2"], encoding="utf-8")
    r = run_zed_sync(root_8c, ["--check"])
    assert r.returncode == 1 and "0002-alpha-five.patch" in r.stderr, "8c failed: rc=%d err=%s" % (r.returncode, r.stderr)

    # 8d: missing patch file from patches/
    root_8d = work_base / "case08_d_missing_patch"
    copy_mirror_tree(root_1, root_8d, skip_patches=["0001-alpha-two.patch"])
    (root_8d / "patches").mkdir(parents=True, exist_ok=True)
    r = run_zed_sync(root_8d, ["--check"])
    assert r.returncode == 1 and "0001-alpha-two.patch" in r.stderr, "8d failed: rc=%d err=%s" % (r.returncode, r.stderr)

    # 8e: missing upstream line in MANIFEST
    root_8e = work_base / "case08_e_missing_upstream"
    copy_mirror_tree(root_1, root_8e)
    mlines = [ln for ln in (root_8e / "zed/MANIFEST").read_text().splitlines() if not ln.startswith("upstream ")]
    (root_8e / "zed/MANIFEST").write_text("\n".join(mlines) + "\n", encoding="utf-8")
    r = run_zed_sync(root_8e, ["--check"])
    assert r.returncode == 1 and "src/alpha.c" in r.stderr, "8e failed: rc=%d err=%s" % (r.returncode, r.stderr)

    # 8f: missing patch line in MANIFEST
    root_8f = work_base / "case08_f_missing_patch_line"
    copy_mirror_tree(root_1, root_8f)
    mlines = [ln for ln in (root_8f / "zed/MANIFEST").read_text().splitlines() if not ln.startswith("patch ")]
    (root_8f / "zed/MANIFEST").write_text("\n".join(mlines) + "\n", encoding="utf-8")
    r = run_zed_sync(root_8f, ["--check"])
    assert r.returncode == 1 and "0001-alpha-two.patch" in r.stderr, "8f failed: rc=%d err=%s" % (r.returncode, r.stderr)

    # 8g: old-format MANIFEST (no upstream/patch lines) with patch file present
    root_8g = work_base / "case08_g_old_manifest"
    copy_mirror_tree(root_0, root_8g)
    (root_8g / "patches").mkdir(parents=True, exist_ok=True)
    (root_8g / "patches/0001-alpha-two.patch").write_text(up["patch1"], encoding="utf-8")
    r = run_zed_sync(root_8g, ["--check"])
    assert r.returncode == 1 and "0001-alpha-two.patch" in r.stderr, "8g failed: rc=%d err=%s" % (r.returncode, r.stderr)
    record(8, "--check rejects tampered/extra/missing files, patches, and MANIFEST lines")

    # --- Item 9: Hand-edited zed/ with MANIFEST updated -> --check passes, --check --from fails ---
    root_9 = work_base / "case09_hand_edit"
    copy_mirror_tree(root_1, root_9)
    old_bytes = (root_9 / "zed/src/alpha.c").read_bytes()
    new_bytes = old_bytes + b"/* hand edit */\n"
    (root_9 / "zed/src/alpha.c").write_bytes(new_bytes)
    mtext = (root_9 / "zed/MANIFEST").read_text()
    mtext = mtext.replace(
        "%s  src/alpha.c" % sha256_bytes(old_bytes),
        "%s  src/alpha.c" % sha256_bytes(new_bytes),
        1,
    )
    (root_9 / "zed/MANIFEST").write_text(mtext, encoding="utf-8")
    assert run_zed_sync(root_9, ["--check"]).returncode == 0
    r = run_zed_sync(root_9, ["--check", "--from", str(repo), "--skip-tests"])
    assert r.returncode == 1 and "src/alpha.c" in r.stderr, "case09 failed: rc=%d err=%s" % (r.returncode, r.stderr)
    record(9, "hand-edited zed/ + MANIFEST caught by --check --from")

    # --- Item 10: Copy of zed-sync.py without GIT_CEILING_DIRECTORIES caught by step 4 ---
    broken_script = work_base / "zed-sync-no-ceiling.py"
    src_text = ZED_SYNC_SCRIPT.read_text(encoding="utf-8")
    target_line = '    env["GIT_CEILING_DIRECTORIES"] = os.path.realpath(str(work_dir.parent))'
    assert src_text.count(target_line) == 1, "expected unique GIT_CEILING_DIRECTORIES line"
    broken_text = src_text.replace(
        target_line,
        '    env.pop("GIT_CEILING_DIRECTORIES", None)',
        1,
    )
    broken_script.write_text(broken_text, encoding="utf-8")
    root_10 = work_base / "case10_silent_skip"
    copy_mirror_tree(root_1, root_10)
    before_snap = snapshot_zed(root_10 / "zed")
    r = run_zed_sync(
        root_10,
        ["--from", str(repo), "--commit", up["c_all_change"], "--skip-tests"],
        script=broken_script,
    )
    assert r.returncode == 1, "case10 expected rc 1, got %d (out=%s err=%s)" % (r.returncode, r.stdout, r.stderr)
    assert snapshot_zed(root_10 / "zed") == before_snap
    record(10, "silent git-apply skip without GIT_CEILING_DIRECTORIES caught by step 4")

    # --- Item 11: Forbidden and malformed patches all return rc 1 ---
    bad_patch_cases = [
        ("not_in_files", {"0001-outside.patch": up["patch_not_in_files"]}),
        ("add_file", {"0001-add.patch": up["patch_add"]}),
        ("del_file", {"0001-del.patch": up["patch_del"]}),
        ("rename_file", {"0001-rename.patch": up["patch_rename"]}),
        ("mode_only", {"0001-mode-only.patch": up["patch_mode_only"]}),
        ("mode_content", {"0001-mode-content.patch": up["patch_mode_content"]}),
        ("empty_patch", {"0001-empty.patch": ""}),
        ("comment_only", {"0001-comment.patch": "Just a comment without any diff.\n"}),
        ("bad_name_no_num", {"fix-alpha.patch": up["patch1"]}),
        ("bad_name_short_num", {"001-alpha.patch": up["patch1"]}),
        ("bad_name_upper", {"0001-Alpha.patch": up["patch1"]}),
        ("bad_name_ext", {"0001-alpha.txt": up["patch1"]}),
        ("dup_num", {"0001-first.patch": up["patch1"], "0001-second.patch": up["patch2"]}),
    ]
    for label, pmap in bad_patch_cases:
        root_11 = create_synthetic_root(work_base, "case11_%s" % label, file_list, patches_map=pmap)
        r = run_zed_sync(root_11, ["--from", str(repo), "--commit", up["c1"], "--skip-tests"])
        assert r.returncode == 1, "case11_%s expected rc 1, got %d (out=%s err=%s)" % (
            label, r.returncode, r.stdout, r.stderr
        )
    record(11, "all 13 forbidden/malformed patch cases rejected with rc 1")

    # --- Item 12: MANIFEST with upstream digest == main digest fails --check ---
    root_12 = work_base / "case12_same_upstream"
    copy_mirror_tree(root_1, root_12)
    patched_sha = sha256_bytes((root_12 / "zed/src/alpha.c").read_bytes())
    orig_sha = sha256_bytes(up["files_v1"]["src/alpha.c"].encode())
    mtext = (root_12 / "zed/MANIFEST").read_text()
    mtext = mtext.replace(
        "upstream %s  src/alpha.c" % orig_sha,
        "upstream %s  src/alpha.c" % patched_sha,
        1,
    )
    (root_12 / "zed/MANIFEST").write_text(mtext, encoding="utf-8")
    r = run_zed_sync(root_12, ["--check"])
    assert r.returncode == 1 and "src/alpha.c" in r.stderr, "case12 failed: rc=%d err=%s" % (r.returncode, r.stderr)
    record(12, "MANIFEST with upstream == mirrored digest rejected by --check")

    # --- Item 13: Hostile user .gitconfig overridden by git -c options ---
    fake_home = work_base / "fake_home"
    fake_home.mkdir(parents=True, exist_ok=False)
    (fake_home / ".gitconfig").write_text(
        "[apply]\n"
        "\twhitespace = error\n"
        "\tignoreWhitespace = change\n"
        "[core]\n"
        "\tautocrlf = true\n",
        encoding="utf-8",
    )
    env_13 = dict(os.environ)
    env_13["HOME"] = str(fake_home)
    env_13["XDG_CONFIG_HOME"] = str(fake_home / ".config")
    root_13_ref = create_synthetic_root(
        work_base, "case13_ref", file_list,
        patches_map={"0001-ws.patch": up["patch_ws"]},
    )
    root_13_cfg = create_synthetic_root(
        work_base, "case13_cfg", file_list,
        patches_map={"0001-ws.patch": up["patch_ws"]},
    )
    r_ref = run_zed_sync(root_13_ref, ["--from", str(repo), "--commit", up["c1"], "--skip-tests"])
    assert r_ref.returncode == 0, "case13 ref failed: %s %s" % (r_ref.stdout, r_ref.stderr)
    r_cfg = run_zed_sync(root_13_cfg, ["--from", str(repo), "--commit", up["c1"], "--skip-tests"], env=env_13)
    assert r_cfg.returncode == 0, "case13 cfg failed: %s %s" % (r_cfg.stdout, r_cfg.stderr)
    assert snapshot_zed(root_13_cfg / "zed") == snapshot_zed(root_13_ref / "zed")
    assert (root_13_cfg / "zed/src/alpha.c").read_bytes() == up["files_ws"]["src/alpha.c"].encode()
    # Also verify apply.ignoreWhitespace=change is overridden (whitespace-altered context must fail).
    patch_ws_ctx_mismatch = up["patch1"].replace("\treturn 1;", "        return 1;")
    root_13_strict = create_synthetic_root(
        work_base, "case13_strict_ws", file_list,
        patches_map={"0001-ws-mismatch.patch": patch_ws_ctx_mismatch},
    )
    r_strict = run_zed_sync(root_13_strict, ["--from", str(repo), "--commit", up["c1"], "--skip-tests"], env=env_13)
    assert r_strict.returncode == 1, "case13 expected rc 1 on whitespace context mismatch under ignoreWhitespace=change"
    record(13, "sync unaffected by hostile HOME/.gitconfig settings")

    # --- Item 14: --behind compares against pre-patch upstream SHA-256 ---
    r_same = run_zed_sync(root_1, ["--behind", "--from", str(repo)])
    assert r_same.returncode == 0 and r_same.stdout == "", (
        "case14 same commit expected empty stdout, got rc=%d out=%r" % (r_same.returncode, r_same.stdout)
    )
    # Advance main changing ONLY the patched file (src/alpha.c).
    git_run(repo, "checkout", "main")
    files_main_next = dict(up["files_v1"])
    files_main_next["src/alpha.c"] = files_main_next["src/alpha.c"] + "/* upstream change */\n"
    git_commit_files(repo, files_main_next, "advance alpha on main")
    r_diff = run_zed_sync(root_1, ["--behind", "--from", str(repo)])
    assert r_diff.returncode == 0 and r_diff.stdout.strip().splitlines() == ["src/alpha.c"], (
        "case14 expected ['src/alpha.c'], got rc=%d out=%r" % (r_diff.returncode, r_diff.stdout)
    )
    record(14, "--behind compares pre-patch upstream digests against main")

    print("zed-sync tests: PASS (%d of 14 items)" % passed)
    return 0


if __name__ == "__main__":
    sys.exit(main())
