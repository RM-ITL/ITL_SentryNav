#!/usr/bin/env python3
"""在配置/编译前核验 small_gicp 的真实目录、固定提交及未修改状态。"""

import argparse
import json
import os
from pathlib import Path
import re
import subprocess

REVISION_FILE = Path(__file__).with_name("small_gicp_revision.cmake")


def verify(path, revision_file=REVISION_FILE):
    matches = re.findall(
        r'set\(ITL_SMALL_GICP_REVISION "([0-9a-f]{40})"\)',
        Path(revision_file).read_text(),
    )
    if len(matches) != 1:
        raise ValueError("固定版本声明缺失或有歧义")
    expected = matches[0]
    path = Path(path).expanduser().resolve(strict=True)
    environment = dict(os.environ, GIT_OPTIONAL_LOCKS="0")

    def git(*args):
        return subprocess.check_output(
            ["git", "-C", str(path), *args],
            text=True,
            stderr=subprocess.PIPE,
            env=environment,
        ).strip()

    if Path(git("rev-parse", "--show-toplevel")).resolve() != path:
        raise ValueError("所选目录不是 small_gicp 的独立 Git 工作树")
    actual = git("rev-parse", "HEAD")
    if actual != expected:
        raise ValueError("small_gicp revision 不匹配：实际 " + actual + "，要求 " + expected)
    dirty = git("status", "--porcelain=v1", "--untracked-files=all")
    if dirty:
        raise ValueError("small_gicp 含未核验的修改/文件：\n" + dirty)
    if (
        not (path / "CMakeLists.txt").is_file()
        or not (path / "include/small_gicp").is_dir()
    ):
        raise ValueError("small_gicp 源码不完整")
    return {"path": str(path), "revision": actual, "dirty": False}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--path", required=True, type=Path)
    args = parser.parse_args()
    try:
        print(json.dumps(verify(args.path), ensure_ascii=False, indent=2))
    except (OSError, ValueError, subprocess.CalledProcessError) as error:
        print("small_gicp 核验失败：" + str(error))
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
