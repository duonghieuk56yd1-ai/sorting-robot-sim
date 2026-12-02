"""Chạy mô phỏng MuJoCo + cầu nối ROS 2 + RViz.

  ros2 launch sorting_bridge view.launch.py                 # RViz
  ros2 launch sorting_bridge view.launch.py viewer:=true    # thêm cửa sổ MuJoCo
  ros2 launch sorting_bridge view.launch.py parcels:=false  # không đặt kiện trên băng
"""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution


def default_root():
    # build bằng --symlink-install thì file này trỏ về mã nguồn: đi ngược lên tìm thư mục gốc dự án
    for p in Path(__file__).resolve().parents:
        if (p / "maps/grid_map.json").exists():
            return str(p)
    return ""


def generate_launch_description():
    root = LaunchConfiguration("root")
    return LaunchDescription([
        DeclareLaunchArgument("root", default_value=default_root(), description="thư mục sorting-robot-sim"),
        DeclareLaunchArgument("viewer", default_value="false", description="mở thêm cửa sổ MuJoCo"),
        DeclareLaunchArgument("parcels", default_value="true", description="đặt kiện trên các băng tải"),
        Node(package="sorting_bridge", executable="sim_bridge", name="sim_bridge", output="screen",
             parameters=[{"root": root,
                          "viewer": LaunchConfiguration("viewer"),
                          "parcels": LaunchConfiguration("parcels")}]),
        Node(package="rviz2", executable="rviz2", name="rviz2",
             arguments=["-d", PathJoinSubstitution([FindPackageShare("sorting_bridge"), "rviz", "warehouse.rviz"])]),
    ])
