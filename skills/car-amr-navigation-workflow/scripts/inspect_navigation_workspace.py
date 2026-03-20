#!/usr/bin/env python3
"""快速检查导航工作区中的包、launch 和脚本分布。"""

from __future__ import annotations

import os
from pathlib import Path
import xml.etree.ElementTree as ET


def find_repo_root() -> Path:
    """根据脚本位置回推项目根目录。"""
    return Path(__file__).resolve().parents[3]


def read_package_name(package_xml: Path) -> str:
    """从 package.xml 读取真实包名，失败时回退到目录名。"""
    try:
        root = ET.parse(package_xml).getroot()
        name_node = root.find("name")
        if name_node is not None and name_node.text:
            return name_node.text.strip()
    except ET.ParseError:
        pass
    return package_xml.parent.name


def iter_files(package_dir: Path, suffixes: tuple[str, ...]) -> list[Path]:
    """统计源码文件时跳过符号链接和常见生成目录。"""
    collected: list[Path] = []
    skip_dirs = {"build", "devel", ".git", ".vscode", "__pycache__", ".venv", "venv"}

    for root, dirs, files in os.walk(package_dir, followlinks=False):
        dirs[:] = [
            name
            for name in dirs
            if name not in skip_dirs and not name.startswith(".") and not Path(root, name).is_symlink()
        ]
        for filename in files:
            path = Path(root) / filename
            if path.is_symlink():
                continue
            if path.suffix in suffixes:
                collected.append(path)

    return collected


def main() -> int:
    repo_root = find_repo_root()
    workspace_src = repo_root / "navigation_system_ws" / "src"

    if not workspace_src.exists():
        print(f"未找到工作区源码目录：{workspace_src}")
        return 1

    print(f"项目根目录: {repo_root}")
    print(f"工作区源码目录: {workspace_src}")
    print()
    print("包概览:")

    package_dirs = sorted(path for path in workspace_src.iterdir() if path.is_dir())
    for package_dir in package_dirs:
        package_xml = package_dir / "package.xml"
        if not package_xml.exists():
            continue

        package_name = read_package_name(package_xml)
        readme_exists = (package_dir / "README.md").exists()
        launch_count = len(iter_files(package_dir, (".launch",))) + len(
            [path for path in iter_files(package_dir, (".py",)) if path.name.endswith(".launch.py")]
        )
        py_count = len([path for path in iter_files(package_dir, (".py",)) if not path.name.endswith(".launch.py")])
        cpp_count = len(iter_files(package_dir, (".cpp",)))

        print(
            f"- 目录: {package_dir.name}"
            f" | 包名: {package_name}"
            f" | README: {'有' if readme_exists else '无'}"
            f" | launch: {launch_count}"
            f" | py: {py_count}"
            f" | cpp: {cpp_count}"
        )

    print()
    print("重点入口提示:")
    print("- navigation_exp_pkg/launch/navigation_movebase.launch")
    print("- navigation_exp_pkg/launch/navigation_graph.launch")
    print("- navigation_exp_pkg/launch/simulation_movebase.launch")
    print("- navigation_exp_pkg/launch/Car_nav.launch")
    print("- fast_lio_exp/launch/mapping_mid360.launch")
    print("- fast_lio_exp/launch/localization.launch")
    print("- map_trans_toolkit_pkg/launch/pcd_to_pgm.launch")
    print("- map_trans_toolkit_pkg/launch/node_graph_loader.launch")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
