#!/usr/bin/env python3
"""All three H1-2 RealSense cameras: the head camera and both hand cameras, with their static TFs.

Camera settings live in h12_headcamera.launch.py and h12_hand_cameras.launch.py.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def _include(launch_file: str) -> IncludeLaunchDescription:
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(
        os.path.join(get_package_share_directory('cl_realsense'), 'launch', launch_file)))


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        _include('h12_headcamera.launch.py'),
        _include('h12_hand_cameras.launch.py'),
    ])
