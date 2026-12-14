#!/usr/bin/env python3
"""组装中期考核提交包（目录 + zip）。

只保留「效果实现必需」内容：
  * 代码：vision/ 源码、real/（现实相机路径）、tools/、tests/、sim 官方仿真源码（随包附带，离线可复现）
  * 文档：技术文档、考官版使用说明、仓库访问说明、README、参数总表、接口协议、测试报告
  * 素材：视频（01/02/03/04）、标注图、evidence 采集日志与评测输出
  * 排除：任务书/提交清单/开发规范等计划文档、.git、构建产物、raw 采集目录

用法（仓库根目录执行）::

    python3 tools/make_submission.py --name robomini-2027-midterm-20261125
"""

from __future__ import annotations

import argparse
import os
import shutil
import subprocess
import sys
import zipfile

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
SUBMISSION = os.path.join(REPO, "submission")

EXCLUDE_DIRS = {
    ".git", "__pycache__", "build", "install", "log", "devel", "raw",
    "dist", ".pytest_cache", "node_modules",
}
EXCLUDE_SUFFIX = (".pyc", ".log", ".tmp")


def copy_tree(src: str, dst: str, extra_exclude=()) -> int:
    """递归复制，跳过构建产物/缓存；返回复制文件数。"""
    count = 0
    if not os.path.isdir(src):
        return 0
    for root, dirs, files in os.walk(src):
        rel = os.path.relpath(root, src)
        dirs[:] = [d for d in dirs if d not in EXCLUDE_DIRS and d not in extra_exclude]
        target_dir = os.path.join(dst, rel) if rel != "." else dst
        os.makedirs(target_dir, exist_ok=True)
        for name in files:
            if name.endswith(EXCLUDE_SUFFIX):
                continue
            src_file = os.path.join(root, name)
            if not os.path.isfile(src_file):
                continue
            shutil.copy2(src_file, os.path.join(target_dir, name))
            count += 1
    return count


def copy_sim_tracked(dst: str) -> int:
    """复制 robomini_sim submodule 中被 git 跟踪的文件（保证离线可构建）。"""
    src = os.path.join(REPO, "sim", "robomini_sim")
    try:
        out = subprocess.check_output(["git", "-C", src, "ls-files", "-z"])
    except subprocess.CalledProcessError:
        print("[warn] 无法读取 sim submodule 文件列表，跳过仿真源码")
        return 0
    count = 0
    for raw in out.split(b"\0"):
        if not raw:
            continue
        rel = raw.decode("utf-8", errors="ignore")
        src_file = os.path.join(src, rel)
        dst_file = os.path.join(dst, rel)
        if not os.path.isfile(src_file):
            continue
        os.makedirs(os.path.dirname(dst_file), exist_ok=True)
        shutil.copy2(src_file, dst_file)
        count += 1
    return count


def write_version_info(path: str) -> None:
    def git(*args: str) -> str:
        try:
            return subprocess.check_output(["git", *args], cwd=REPO).decode().strip()
        except subprocess.CalledProcessError:
            return "unknown"

    lines = [
        "ROBOMINI 2027 机甲杯 · 算法方向中期考核提交包",
        "",
        f"分支        : {git('rev-parse', '--abbrev-ref', 'HEAD')}",
        f"commit      : {git('rev-parse', 'HEAD')}",
        f"最近提交    : {git('log', '-1', '--format=%s')}",
        f"tag         : {git('describe', '--tags', '--always')}",
        f"生成日期    : {__import__('datetime').datetime.now().strftime('%Y-%m-%d %H:%M:%S')}",
        f"仿真 submodule: sim/robomini_sim @ {git('submodule', 'status').split()[0].lstrip('-') if git('submodule', 'status') else 'unknown'}",
        "",
        "环境基线: Ubuntu 24.04 / ROS 2 Jazzy / Gazebo Harmonic 8.15.0 / Python 3.12 / OpenCV 4.6",
        "",
        "说明: `midterm` 为仿真提交分支；OV9281 视觉、麦轮底盘与 STM32 固件在 `real` 分支；",
        "      `real/stm32f407/` 含可烧录固件与硬件安装/测试说明。",
    ]
    with open(path, "w", encoding="utf-8") as handle:
        handle.write("\n".join(lines) + "\n")


def make_zip(src_dir: str, zip_path: str) -> None:
    with zipfile.ZipFile(zip_path, "w", zipfile.ZIP_DEFLATED, compresslevel=6) as zf:
        for root, dirs, files in os.walk(src_dir):
            dirs[:] = [d for d in dirs if d not in EXCLUDE_DIRS]
            for name in files:
                if name.endswith((".zip",)):
                    continue
                full = os.path.join(root, name)
                zf.write(full, os.path.relpath(full, os.path.dirname(src_dir)))


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--name", default="robomini-2027-midterm-20261125")
    parser.add_argument("--out", default=os.path.join(SUBMISSION, "dist"))
    parser.add_argument("--no-zip", action="store_true")
    args = parser.parse_args()

    out_root = os.path.join(args.out, args.name)
    if os.path.isdir(out_root):
        shutil.rmtree(out_root)
    os.makedirs(out_root, exist_ok=True)
    print(f"[pack] 目标目录: {out_root}")

    # -------- 代码 --------
    n = copy_tree(os.path.join(REPO, "vision", "src"), os.path.join(out_root, "vision", "src"))
    print(f"[pack] vision/src: {n} 文件")
    n = copy_tree(os.path.join(REPO, "real"), os.path.join(out_root, "real"))
    print(f"[pack] real: {n} 文件")
    n = copy_tree(os.path.join(REPO, "tools"), os.path.join(out_root, "tools"))
    print(f"[pack] tools: {n} 文件")
    n = copy_tree(os.path.join(REPO, "tests"), os.path.join(out_root, "tests"))
    print(f"[pack] tests: {n} 文件")
    n = copy_tree(os.path.join(REPO, "datasets"), os.path.join(out_root, "datasets"))
    print(f"[pack] datasets: {n} 文件")
    if os.path.isdir(os.path.join(REPO, "sim", "robomini_sim")):
        n = copy_sim_tracked(os.path.join(out_root, "sim", "robomini_sim"))
        print(f"[pack] sim/robomini_sim: {n} 文件")
    for name in ("部署说明.md",):
        src = os.path.join(REPO, "sim", name)
        if os.path.isfile(src):
            os.makedirs(os.path.join(out_root, "sim"), exist_ok=True)
            shutil.copy2(src, os.path.join(out_root, "sim", name))

    # -------- 文档（排除任务书/提交清单/开发规范等计划文档） --------
    docs_out = os.path.join(out_root, "docs")
    os.makedirs(docs_out, exist_ok=True)
    for rel in ("10-参数总表.md", "20-接口协议.md", "45-下位机算法暂缓说明.md", "46-双路径运行说明.md"):
        shutil.copy2(os.path.join(REPO, "docs", rel), os.path.join(docs_out, rel))
    copy_tree(os.path.join(REPO, "docs", "30-标定与测试报告"), os.path.join(docs_out, "30-标定与测试报告"))

    # -------- 提交材料 --------
    for name in ("技术文档.md", "技术文档.pdf", "使用说明-考官版.md", "使用说明-考官版.pdf", "仓库访问说明.md", "README-提交包说明.md"):
        src = os.path.join(SUBMISSION, name)
        if os.path.isfile(src):
            shutil.copy2(src, os.path.join(out_root, name))
    shutil.copy2(os.path.join(REPO, "LICENSE"), os.path.join(out_root, "LICENSE"))
    write_version_info(os.path.join(out_root, "版本信息.txt"))

    # -------- 视频 / 标注图 / evidence --------
    copy_tree(os.path.join(SUBMISSION, "videos"), os.path.join(out_root, "videos"))
    copy_tree(os.path.join(SUBMISSION, "标注图"), os.path.join(out_root, "标注图"))
    copy_tree(os.path.join(SUBMISSION, "evidence"), os.path.join(out_root, "evidence"))
    # demo.log 是必需证据（copy_tree 默认过滤 .log），单独复制
    demo_log = os.path.join(SUBMISSION, "evidence", "demo.log")
    if os.path.isfile(demo_log):
        shutil.copy2(demo_log, os.path.join(out_root, "evidence", "demo.log"))

    total = sum(len(files) for _, _, files in os.walk(out_root))
    size_mb = sum(
        os.path.getsize(os.path.join(root, name))
        for root, _, files in os.walk(out_root)
        for name in files
    ) / 1e6
    print(f"[pack] 完成: {total} 文件, {size_mb:.1f} MB")

    if not args.no_zip:
        zip_path = os.path.join(args.out, args.name + ".zip")
        os.makedirs(os.path.dirname(zip_path), exist_ok=True)
        make_zip(out_root, zip_path)
        print(f"[pack] 压缩包: {zip_path} ({os.path.getsize(zip_path) / 1e6:.1f} MB)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
