#!/usr/bin/env python3
"""从关键源码文件中提取实车接入相关的话题和 frame 线索。"""

from __future__ import annotations

from pathlib import Path
import re


TOPIC_RE = re.compile(r"(/[A-Za-z0-9_./-]+)")
FRAME_RE = re.compile(r"['\"]([A-Za-z0-9_./-]+)['\"]")
TOPIC_EXCLUDE_PREFIXES = (
    "/dev",
    "/launch",
    "/include",
    "/node",
    "/group",
    "/params",
    "/maps",
    "/config",
    "/rviz_cfg",
    "/urdf",
    "/usr",
)
TOPIC_EXCLUDE_VALUES = {"//", "/--"}
FRAME_EXCLUDE_VALUES = {
    "frame_id",
    "world_frame_id",
    "base_frame_id",
    "gp_map_frame_id",
    "gp_robot_frame_id",
    "lp_map_frame_id",
    "lp_robot_frame_id",
    "odom_frame_id",
    "robot_frame_id",
    "gyro_frame_id",
    "target_frame",
    "tf_from_frame",
    "tf_to_frame",
    "string",
    "screen",
    "pcl_ros",
    "pcd_to_pointcloud",
    "map_publish",
}


def find_repo_root() -> Path:
    """根据脚本路径定位项目根目录。"""
    return Path(__file__).resolve().parents[3]


def target_files(repo_root: Path) -> list[Path]:
    """返回与实车接入最相关的文件集合。"""
    return [
        repo_root / "navigation_system_ws/src/navigation_exp_pkg/launch/Car_nav.launch",
        repo_root / "navigation_system_ws/src/navigation_exp_pkg/launch/navigation_other.launch",
        repo_root / "navigation_system_ws/src/navigation_exp_pkg/launch/navigation_graph.launch",
        repo_root / "navigation_system_ws/src/fast_lio_exp/launch/mapping_mid360.launch",
        repo_root / "navigation_system_ws/src/fast_lio_exp/launch/localization.launch",
        repo_root / "navigation_system_ws/src/fast_lio_exp/config/mid360_down.yaml",
        repo_root / "navigation_system_ws/src/fast_lio_exp/scripts/imu_fixer.py",
        repo_root / "navigation_system_ws/src/fast_lio_exp/scripts/transform_fusion.py",
        repo_root / "navigation_system_ws/src/turn_on_wheeltec_robot/launch/Car_base.launch",
        repo_root / "navigation_system_ws/src/turn_on_wheeltec_robot/launch/include/base_serial.launch",
        repo_root / "navigation_system_ws/src/turn_on_wheeltec_robot/launch/robot_model_visualization.launch",
        repo_root / "navigation_system_ws/src/navigation_exp_pkg/src/local_planner.cpp",
        repo_root / "navigation_system_ws/src/navigation_exp_pkg/src/global_planner.cpp",
    ]


def extract_topics(text: str) -> list[str]:
    """提取文本中的 ROS 话题名。"""
    topics = set()
    topic_lines = (
        "topic",
        "Publisher",
        "Subscriber",
        "advertise",
        "subscribe",
        "remap",
        "from=",
        "to=",
        "value=",
        "default=",
    )

    for line in text.splitlines():
        if not any(keyword in line for keyword in topic_lines):
            continue
        for match in TOPIC_RE.findall(line):
            if not match.startswith("/"):
                continue
            if match in TOPIC_EXCLUDE_VALUES:
                continue
            if any(match.startswith(prefix) for prefix in TOPIC_EXCLUDE_PREFIXES):
                continue
            if any(match.endswith(ext) for ext in (".launch", ".yaml", ".rviz", ".urdf", ".json", ".py", ".cpp")):
                continue
            if "." in match.split("/")[-1]:
                continue
            topics.add(match)
    topics = sorted(topics)
    return topics


def extract_frames(text: str) -> list[str]:
    """提取文本中的常见 frame 名。"""
    frames: set[str] = set()
    for line in text.splitlines():
        if any(keyword in line for keyword in ("frame", "Transform", "lookupTransform", "sendTransform")):
            for value in FRAME_RE.findall(line):
                if (
                    value
                    and not value.startswith("/")
                    and "." not in value
                    and re.fullmatch(r"[A-Za-z][A-Za-z0-9_]*", value)
                    and value not in FRAME_EXCLUDE_VALUES
                ):
                    frames.add(value)
    return sorted(frames)


def main() -> int:
    repo_root = find_repo_root()
    files = target_files(repo_root)

    print(f"项目根目录: {repo_root}")
    print("实车接入关键接口线索:")
    print()

    for path in files:
        if not path.exists():
            print(f"[缺失] {path.relative_to(repo_root)}")
            continue

        text = path.read_text(encoding="utf-8", errors="ignore")
        topics = extract_topics(text)
        frames = extract_frames(text)

        print(f"[文件] {path.relative_to(repo_root)}")
        if topics:
            print("  话题:")
            for topic in topics:
                print(f"  - {topic}")
        if frames:
            print("  Frame:")
            for frame in frames:
                print(f"  - {frame}")
        if not topics and not frames:
            print("  未提取到明显的话题或 frame")
        print()

    print("建议:")
    print("- 先对照 references/interface-contract.md 再改 launch 或桥接节点。")
    print("- 如果 body、base_link、base_footprint 同时出现，先统一主导航 frame。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
