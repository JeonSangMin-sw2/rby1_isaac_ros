"""Where the image's ROS distro installed a Python package.

The patches run on Humble (python3.10) and Jazzy (python3.12) base images alike, so
the path comes from $ROS_DISTRO, which every isaac_ros_common ROS layer sets. Zero or
several matches fail the build rather than patching the wrong copy.
"""

import os
import pathlib
import sys


def package_dir(name):
    distro = os.environ.get('ROS_DISTRO', '')
    if not distro:
        sys.exit('ROS_DISTRO is not set: this patch must run on an isaac_ros_common ROS image.')
    found = sorted(pathlib.Path('/opt/ros', distro).glob(f'lib/python3*/*-packages/{name}'))
    if len(found) != 1:
        sys.exit(f'{name}: expected one install under /opt/ros/{distro}, found {len(found)} '
                 f'({", ".join(map(str, found)) or "none"}).')
    return found[0]
